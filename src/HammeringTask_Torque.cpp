#include "HammeringTask_Torque.h"
#include <RBDyn/MultiBodyConfig.h>
#include <RBDyn/FK.h>
#include <mc_solver/DynamicsConstraint.h>
#include <mc_solver/ContactConstraint.h>
#include <mc_solver/CompoundJointConstraint.h>
#include <Eigen/Eigenvalues>
#include <chrono>
#include <cmath>
#include <algorithm>
#include <limits>
#ifdef __linux__
#include <sched.h>
#endif

namespace
{
// Free roll (rx), pitch (ry), and vertical (tz) DOFs so LIPM Stabilizer CoPTask admittance
// and foot force-difference control can actively regulate ZMP and catch impacts/pushes.
const Eigen::Vector6d kStabilizerFootDof = (Eigen::Vector6d() << 0.0, 0.0, 1.0, 1.0, 1.0, 0.0).finished();
} // namespace

HammeringTask_Torque::HammeringTask_Torque(mc_rbdyn::RobotModulePtr rm, double dt, const mc_rtc::Configuration & config)
: mc_control::fsm::Controller(rm, dt, config, Backend::TVM)
{
  config_.load(config);
  load_parameters();

  if(robot().hasBodySensor("FloatingBase"))
  {
    floatingBaseSensor_ = &robot().bodySensor("FloatingBase");
  }

  datastore().make<std::string>("ControlMode", params_.control_mode);
  datastore().make<std::string>("Coriolis", "Yes");

  datastore().make_call(
      "KinematicAnchorFrame::" + robot().name(),
      [](const mc_rbdyn::Robot & r) -> std::pair<sva::PTransformd, Eigen::Vector3d> {
        sva::PTransformd anchorPose =
            sva::interpolate(r.surfacePose("RightFootCenter"), r.surfacePose("LeftFootCenter"), 0.5);

        const std::string & rightFootBody = r.surface("RightFootCenter").bodyName();
        const std::string & leftFootBody = r.surface("LeftFootCenter").bodyName();
        const sva::MotionVecd & v_rf = r.mbc().bodyVelW[r.bodyIndexByName(rightFootBody)];
        const sva::MotionVecd & v_lf = r.mbc().bodyVelW[r.bodyIndexByName(leftFootBody)];
        Eigen::Vector3d p_rf = r.surfacePose("RightFootCenter").translation();
        Eigen::Vector3d p_lf = r.surfacePose("LeftFootCenter").translation();
        Eigen::Vector3d p_rBody = r.bodyPosW(rightFootBody).translation();
        Eigen::Vector3d p_lBody = r.bodyPosW(leftFootBody).translation();
        Eigen::Vector3d v_rf_point = v_rf.linear() + v_rf.angular().cross(p_rf - p_rBody);
        Eigen::Vector3d v_lf_point = v_lf.linear() + v_lf.angular().cross(p_lf - p_lBody);
        Eigen::Vector3d anchorVel = 0.5 * (v_rf_point + v_lf_point);

        return {anchorPose, anchorVel};
      });

  if(robots().hasRobot(params_.nail_robot_name) && robot(params_.nail_robot_name).hasFrame(params_.nail_frame))
  {
    nail_rot = robot(params_.nail_robot_name).frame(params_.nail_frame).position().rotation();
    retract_impact_point = robot(params_.nail_robot_name).frame(params_.nail_frame).position().translation();
  }
  else
  {
    nail_rot = Eigen::Matrix3d::Identity();
    retract_impact_point = params_.trajectory.nail_target_position;
  }
  nail_normal_vector_world_frame = (nail_rot.transpose() * normal_vector_nail_frame).normalized();

  // Register 6-DOF NailForceSensor on simulated nail object if present (WS-3 / WS-5)
  if(robots().hasRobot(params_.nail_robot_name))
  {
    const auto & sname = params_.alignment.sim_nail_sensor_name;
    if(!robot(params_.nail_robot_name).hasForceSensor(sname))
    {
      robot(params_.nail_robot_name).addForceSensor(
          mc_rbdyn::ForceSensor(sname, params_.nail_frame, sva::PTransformd::Identity()));
    }
    if(!realRobot(params_.nail_robot_name).hasForceSensor(sname))
    {
      realRobot(params_.nail_robot_name).addForceSensor(
          mc_rbdyn::ForceSensor(sname, params_.nail_frame, sva::PTransformd::Identity()));
    }
    sva::PTransformd true_pose;
    if(sim_nail_bridge_.getTrueNailTipPose(realRobots(), params_.nail_robot_name, params_.nail_frame, true_pose))
    {
      sim_true_nail_pos_ = true_pose.translation();
      if(params_.alignment.sim_target_offset.norm() > 1e-6)
      {
        params_.trajectory.nail_target_position =
            sim_nail_bridge_.computeOffsetTarget(sim_true_nail_pos_, params_.alignment.sim_target_offset);
        mc_rtc::log::info(
            "[HammeringTask_Torque] Injected sim_target_offset [{:.4f}, {:.4f}, {:.4f}] -> target=[{:.4f}, {:.4f}, {:.4f}]",
            params_.alignment.sim_target_offset.x(), params_.alignment.sim_target_offset.y(),
            params_.alignment.sim_target_offset.z(), params_.trajectory.nail_target_position.x(),
            params_.trajectory.nail_target_position.y(), params_.trajectory.nail_target_position.z());
      }
    }
  }
  reset_alignment_state();
  init_lh_downstream_bodies();

  // Contact constraint for feet on ground with Roll, Pitch, and Z free for LIPM admittance
  contactConstraintSet =
      std::make_unique<mc_solver::ContactConstraint>(timeStep, mc_solver::ContactConstraint::ContactType::Acceleration);
  solver().addConstraintSet(contactConstraintSet);
  addContact({robot().name(), "ground", "LeftFoot", "AllGround", mc_rbdyn::Contact::defaultFriction, kStabilizerFootDof});
  addContact({robot().name(), "ground", "RightFoot", "AllGround", mc_rbdyn::Contact::defaultFriction, kStabilizerFootDof});

  // Dynamics constraint (enforces URDF torque, torque-derivative, velocity, and damped position limits)
  dynamicsConstraint = std::make_unique<mc_solver::DynamicsConstraint>(
      robots(), robot().robotIndex(), solver().dt(),
      params_.impulse.damping, params_.impulse.velocity_percentage, params_.impulse.infTorque, true);
  solver().addConstraintSet(dynamicsConstraint);

  // Compound joint constraint (protects HRP-5P coupled leg joint limit lines)
  compoundJointConstraint =
      std::make_unique<mc_solver::CompoundJointConstraint>(robots(), robot().robotIndex(), solver().dt());
  solver().addConstraintSet(compoundJointConstraint);

  mc_rtc::log::info("[HammeringTask_Torque] Nail normal vector in world frame: {}", nail_normal_vector_world_frame.transpose());

  // LIPM Stabilizer Task
  stabiConf = robot().module().defaultLIPMStabilizerConfiguration();
  stabiConf.copMaxVel = {{0.3, 0.3, 0.3}, {0.1, 0.1, 0.1}};

  stabilizerTask = std::make_shared<mc_tasks::lipm_stabilizer::StabilizerTask>(
      solver().robots(),
      solver().realRobots(),
      robot().robotIndex(),
      stabiConf.leftFootSurface,
      stabiConf.rightFootSurface,
      stabiConf.torsoBodyName,
      solver().dt());

  stabilizerTask->configure(stabiConf);
  stabilizerTask->setContacts({mc_tasks::lipm_stabilizer::ContactState::Left,
                               mc_tasks::lipm_stabilizer::ContactState::Right});
  stabilizerTask->reset();
  solver().addTask(stabilizerTask);

  nominal_com_ = robot().com();
  apply_parameters();
  stabilizerTask->staticTarget(nominal_com_);
  stabilizerTask->enable();

  double fc = params_.impulse.filter_cutoff_frequency > 0.0 ? params_.impulse.filter_cutoff_frequency : 5.0;
  filter_cutoff_period_ = 1.0 / (2.0 * M_PI * fc);
  qd_filter_ = mc_filter::LowPass<Eigen::VectorXd>(solver().dt(), filter_cutoff_period_);
  qdm_filter_ = mc_filter::LowPass<Eigen::VectorXd>(solver().dt(), filter_cutoff_period_);
  tau_imp_derivate_filter_ = mc_filter::LowPass<Eigen::VectorXd>(solver().dt(), filter_cutoff_period_);
  tau_imp_derivate_qp_filter_ = mc_filter::LowPass<Eigen::VectorXd>(solver().dt(), filter_cutoff_period_);
  tau_imp_derivate_act_filter_ = mc_filter::LowPass<Eigen::VectorXd>(solver().dt(), filter_cutoff_period_);
  tau_imp_derivate_num_filter_ = mc_filter::LowPass<Eigen::VectorXd>(solver().dt(), filter_cutoff_period_);

  qd_filter_.reset(Eigen::VectorXd::Zero(robot().mb().nrDof()));
  qdm_filter_.reset(Eigen::VectorXd::Zero(robot().mb().nrDof()));
  tau_imp_derivate_filter_.reset(Eigen::VectorXd::Zero(robot().mb().nrDof()));
  tau_imp_derivate_qp_filter_.reset(Eigen::VectorXd::Zero(robot().mb().nrDof()));
  tau_imp_derivate_act_filter_.reset(Eigen::VectorXd::Zero(robot().mb().nrDof()));
  tau_imp_derivate_num_filter_.reset(Eigen::VectorXd::Zero(robot().mb().nrDof()));
  mc_rtc::log::info("[HammeringTask_Torque] mc_filter::LowPass initialized: fc = {} Hz, cutoffPeriod = {} s, dt = {} s",
                    fc, filter_cutoff_period_, solver().dt());

  qd_previous = Eigen::VectorXd::Zero(robot().mb().nrDof());
  tau_imp = Eigen::VectorXd::Zero(robot().mb().nrDof());
  tau_imp_act = Eigen::VectorXd::Zero(robot().mb().nrDof());
  tau_imp_previous = Eigen::VectorXd::Zero(robot().mb().nrDof());
  tau_imp_derivate = Eigen::VectorXd::Zero(robot().mb().nrDof());
  tau_imp_derivate_qp = Eigen::VectorXd::Zero(robot().mb().nrDof());
  tau_imp_derivate_act = Eigen::VectorXd::Zero(robot().mb().nrDof());
  tau_imp_derivate_num = Eigen::VectorXd::Zero(robot().mb().nrDof());
  tau_imp_derivate_low_limit = Eigen::VectorXd::Constant(robot().mb().nrDof(), std::numeric_limits<double>::quiet_NaN());
  tau_imp_derivate_high_limit = Eigen::VectorXd::Constant(robot().mb().nrDof(), std::numeric_limits<double>::quiet_NaN());
  tau_imp_true_speed = Eigen::VectorXd::Zero(robot().mb().nrDof());
  tau_imp_true_force = Eigen::VectorXd::Zero(robot().mb().nrDof());

  // Cache RBDyn helpers
  hammer_jac_ = std::make_unique<rbd::Jacobian>(robot().mb(), params_.hammer_head_frame);
  if(robot().hasBody("Larm_Link6"))
  {
    sensor_jac_ = std::make_unique<rbd::Jacobian>(robot().mb(), "Larm_Link6");
  }
  if(robot().hasSurface("LeftFoot"))
  {
    left_foot_jac_ = std::make_unique<rbd::Jacobian>(robot().mb(), robot().surface("LeftFoot").bodyName());
  }
  if(robot().hasSurface("RightFoot"))
  {
    right_foot_jac_ = std::make_unique<rbd::Jacobian>(robot().mb(), robot().surface("RightFoot").bodyName());
  }
  fd_ = std::make_unique<rbd::ForwardDynamics>(robot().mb());
  coriolis_ = std::make_unique<rbd::Coriolis>(robot().mb());

  mobility_worker_ = std::make_unique<MobilityOptimizerWorker>(
      robot(),
      params_.hammer_head_frame,
      normal_vector_to_align_in_hammerhead_frame,
      left_arm_joints_,
      params_.mobility,
      true);
  mobility_metrics_ = mobility_worker_->latestOutput().current_metrics;
  mobility_star_metrics_ = mobility_worker_->latestOutput().star_metrics;
  q_star_impact_ = robot().mbc().q;
  cached_mobility_grad_ = Eigen::VectorXd::Zero(robot().mb().nrDof());

  comparisonRobots_ = mc_rbdyn::loadRobot(robot().module());
  saved_initial_posture_ = robot().mbc().q;
  hold_posture_ = saved_initial_posture_;

  sim_friction_torques_.assign(robot().refJointOrder().size(), 0.0);
  joint_friction_torques_.assign(robot().refJointOrder().size(), 0.0);

  if(params_.hammer_imu.enable)
  {
    hammer_imu_sub_ = std::make_unique<HammerImuSubscriber>();
    hammer_imu_sub_->start(params_.hammer_imu.topic);
  }

  if(params_.peak_torque.enable)
  {
    init_peak_torque_constraint();
  }

  add_logs();
  addToGUI();
  mc_rtc::log::success("HammeringTask_Torque initialized in {} mode with active LIPM stabilizer (foot dof=[0,0,1,1,1,0]).",
                       params_.control_mode);
}

bool HammeringTask_Torque::run()
{
  const auto loop_t0 = std::chrono::steady_clock::now();
  struct LoopTimerGuard
  {
    std::chrono::steady_clock::time_point t0;
    double & last_ms;
    double & max_ms;
    ~LoopTimerGuard()
    {
      last_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
      if(last_ms > max_ms) max_ms = last_ms;
    }
  } loop_timer_guard{loop_t0, loop_dt_ms_, loop_dt_max_ms_};

#ifdef __linux__
  // Capture the real-time CPU core on the first run() tick (hrpEC pins the RT thread
  // after controller construction) and exclude it + its HyperThreading siblings on workers.
  if(rt_cpu_ < 0)
  {
    const int cpu = ::sched_getcpu();
    if(cpu >= 0)
    {
      rt_cpu_ = cpu;
      if(mobility_worker_) mobility_worker_->excludeRtCpu(rt_cpu_);
      if(hammer_imu_sub_) hammer_imu_sub_->excludeRtCpu(rt_cpu_);
      if(peakTorqueConstraint) peakTorqueConstraint->excludeRtCpu(rt_cpu_);
    }
  }
#endif

  // Only true in simulation (MuJoCo provides live FloatingBase ground truth; real hardware is 0)
  const bool has_live_ground_truth =
      comparisonRobots_ && floatingBaseSensor_ && (floatingBaseSensor_->position().norm() > 1e-6);

  // Poll Bertec force plate from global plugin datastore
  bertec_connected_ =
      datastore().has("BertecForceSensor::connected") && datastore().get<bool>("BertecForceSensor::connected");
  if(!bertec_verified_)
  {
    if(!bertec_connected_)
    {
      mc_rtc::log::warning(
          "[HammeringTask_Torque] BertecForceSensor is not connected (USB unavailable). Continuing with "
          "LeftHandForceSensor (and simulation NailForceSensor if in MuJoCo).");
    }
    bertec_verified_ = true;
  }

  // Poll hammer-mounted ROS2 IMU (non-blocking; logging only, not used for swing exit)
  if(hammer_imu_sub_)
  {
    hammer_imu_sub_->poll(hammer_imu_sample_);
    hammer_imu_age_ms_ = HammerImuSubscriber::age_ms(hammer_imu_sample_);
    hammer_imu_stale_ = !hammer_imu_sample_.received || (hammer_imu_age_ms_ > params_.hammer_imu.stale_timeout_ms);
    if(!hammer_imu_verified_)
    {
      if(!hammer_imu_sample_.received)
      {
        mc_rtc::log::warning(
            "[HammeringTask_Torque] Hammer IMU '{}' has not published yet. Continuing normally (logging will populate "
            "automatically when the sensor appears on the ROS2 network).",
            params_.hammer_imu.topic);
      }
      hammer_imu_verified_ = true;
    }
  }
  sim_nail_sensor_connected_ = false;
  sim_nail_wrench_ = sva::ForceVecd::Zero();
  if(has_live_ground_truth
     && sim_nail_bridge_.readWrench(realRobots(), params_.nail_robot_name, params_.alignment.sim_nail_sensor_name,
                                    sim_nail_wrench_))
  {
    sim_nail_sensor_connected_ = true;
  }

  if(bertec_connected_ && datastore().has("BertecForceSensor::peak_wrench"))
  {
    bertec_wrench_ = datastore().get<sva::ForceVecd>("BertecForceSensor::peak_wrench");
  }
  else if(bertec_connected_ && datastore().has("BertecForceSensor::wrench"))
  {
    bertec_wrench_ = datastore().get<sva::ForceVecd>("BertecForceSensor::wrench");
  }
  else if(sim_nail_sensor_connected_)
  {
    // Strictly simulation-only: NailForceSensor directly replaces Bertec in MuJoCo
    bertec_wrench_ = sim_nail_wrench_;
  }
  else if(sim_bertec_from_hand_ && realRobot().hasForceSensor("LeftHandForceSensor"))
  {
    bertec_wrench_ = realRobot().forceSensor("LeftHandForceSensor").wrench();
  }
  else
  {
    bertec_wrench_ = sva::ForceVecd::Zero();
  }

  robot().forwardKinematics();
  robot().forwardVelocity();
  robot().forwardAcceleration();
  update_lh_compensated_wrench();

  // Only update comparisonRobots_ when live ground-truth FloatingBase is present (simulation);
  // in real experiments (FloatingBase == 0), read realRobot() directly to save RT budget.
  if(has_live_ground_truth)
  {
    auto & cmp = comparisonRobots_->robot();
    cmp.mbc().q = realRobot().mbc().q;
    cmp.posW(sva::PTransformd(floatingBaseSensor_->orientation(), floatingBaseSensor_->position()));
    cmp.forwardKinematics();
    hammer_tip_actual_position_vector_realrobot = cmp.frame(params_.hammer_head_frame).position().translation();
    floating_base_position_observer_error = cmp.posW().translation() - robot().posW().translation();
  }
  else
  {
    hammer_tip_actual_position_vector_realrobot = realRobot().frame(params_.hammer_head_frame).position().translation();
    floating_base_position_observer_error = realRobot().posW().translation() - robot().posW().translation();
  }

  hammer_tip_actual_position_vector = robot().frame(params_.hammer_head_frame).position().translation();
  hammer_tip_actual_velocity_vector = robot().frame(params_.hammer_head_frame).velocity().linear();
  hammer_tip_position_observer_error = hammer_tip_actual_position_vector - hammer_tip_actual_position_vector_realrobot;

  // Safety telemetry: left-arm tracking error and motor current
  double max_err = 0.0;
  double max_curr = 0.0;
  for(const auto & jname : left_arm_joints_)
  {
    if(robot().hasJoint(jname))
    {
      auto jIdx = robot().jointIndexByName(jname);
      if(jIdx < robot().mbc().q.size() && jIdx < realRobot().mbc().q.size()
         && !robot().mbc().q[jIdx].empty() && !realRobot().mbc().q[jIdx].empty())
      {
        max_err = std::max(max_err, std::abs(robot().mbc().q[jIdx][0] - realRobot().mbc().q[jIdx][0]));
      }
      if(realRobot().jointHasJointSensor(jname))
      {
        double cur = realRobot().jointJointSensor(jname).motorCurrent();
        if(std::isfinite(cur))
        {
          max_curr = std::max(max_curr, std::abs(cur));
        }
      }
    }
  }
  max_arm_tracking_error_ = max_err;
  max_arm_motor_current_ = max_curr;

  if(stabilizerTask)
  {
    stabilizing_speed_norm = stabilizerTask->speed().norm();
    stabilizing_eval_norm = stabilizerTask->eval().norm();
    stabilizer_dcm_error_norm_ = (stabilizerTask->targetCoM() - stabilizerTask->measuredDCM()).head<2>().norm();
    stabilizer_zmp_error_norm_ = (stabilizerTask->distribZMP() - stabilizerTask->measuredZMP()).head<2>().norm();
  }

  // IMU health guard: a valid torso Accelerometer always measures ~9.81 m/s^2 gravity.
  // If a plugin (e.g. unpatched RosImuSensor without ROS messages) zeroes it, Tilt observer becomes blind.
  if(robot().hasBodySensor("Accelerometer"))
  {
    double accel_norm = robot().bodySensor("Accelerometer").linearAcceleration().norm();
    if(accel_norm < 1.0)
    {
      if(++zero_imu_ticks_ == 10 && !zero_imu_warned_)
      {
        zero_imu_warned_ = true;
        mc_rtc::log::error(
            "[HammeringTask_Torque] CRITICAL: Accelerometer IMU reads near-zero (|a|={:.3f} m/s^2)! "
            "Tilt observer cannot estimate base pitch/roll. Check if RosImuSensor or another plugin is "
            "overwriting the Accelerometer body sensor.",
            accel_norm);
      }
    }
    else
    {
      zero_imu_ticks_ = 0;
    }
  }

  // Legacy heuristic ImpulseConstraint telemetry (59x59 Coriolis + computeH + matrix products):
  // compute when explicitly enabled, when PeakTorqueCBF is off (fallback to old constraint), or when ImpulseConstraint is active.
  if(params_.impulse.enable_calculation || !params_.peak_torque.enable || impulseConstraint || impulsive_constraint_flag)
  {
    // Jacobians for hammer head (using cached rbd::Jacobian)
    const auto & world_frame_jacobian = hammer_jac_->jacobian(robot().mb(), robot().mbc());
    Eigen::MatrixXd J_(6, robot().mb().nrDof());
    hammer_jac_->fullJacobian(robot().mb(), world_frame_jacobian, J_);

    const auto & world_frame_jacobian_dot = hammer_jac_->jacobianDot(robot().mb(), robot().mbc());
    Eigen::MatrixXd J_d(6, robot().mb().nrDof());
    hammer_jac_->fullJacobian(robot().mb(), world_frame_jacobian_dot, J_d);

    // Sensor frame jacobian
    Eigen::MatrixXd J_Larm_sensor_ = Eigen::MatrixXd::Zero(6, robot().mb().nrDof());
    if(sensor_jac_)
    {
      const auto & world_frame_jacobian_Larm_sensor = sensor_jac_->jacobian(robot().mb(), robot().mbc());
      sensor_jac_->fullJacobian(robot().mb(), world_frame_jacobian_Larm_sensor, J_Larm_sensor_);
    }

    Eigen::Matrix3d P_n_sub = (nail_normal_vector_world_frame * nail_normal_vector_world_frame.transpose()).normalized();
    Eigen::MatrixXd linear_jacobian = J_.bottomRows(3);

    P_n = Eigen::Matrix<double, 6, 6>::Zero();
    P_n.block<3, 3>(3, 3) = P_n_sub;
    qd_filter_.update(tvm::dot(robot().tvmRobot().q(), 1)->value());
    const Eigen::VectorXd & q_d = qd_filter_.eval();
    Eigen::VectorXd q_dd = tvm::dot(robot().tvmRobot().q(), 2)->value();

    const auto & current_vel = robot().encoderVelocities();
    qdm = Eigen::VectorXd::Zero(robot().mb().nrDof());
    if(current_vel.size() >= 44 && qdm.size() >= 41)
    {
      qdm(6) = current_vel.at(6);   // LCY
      qdm(7) = current_vel.at(7);   // LCR
      qdm(8) = current_vel.at(8);   // LCP
      qdm(9) = current_vel.at(9);   // LKP
      qdm(10) = current_vel.at(10); // LAP
      qdm(11) = current_vel.at(11); // LAR
      qdm(12) = current_vel.at(0);  // RCY
      qdm(13) = current_vel.at(1);  // RCR
      qdm(14) = current_vel.at(2);  // RCP
      qdm(15) = current_vel.at(3);  // RKP
      qdm(16) = current_vel.at(4);  // RAP
      qdm(17) = current_vel.at(5);  // RAR
      qdm(18) = current_vel.at(12); // WP
      qdm(19) = current_vel.at(13); // WR
      qdm(20) = current_vel.at(14); // WY
      qdm(21) = current_vel.at(15); // HY
      qdm(22) = current_vel.at(16); // HP
      qdm(23) = current_vel.at(35); // LSC
      qdm(24) = current_vel.at(36); // LSP
      qdm(25) = current_vel.at(37); // LSR
      qdm(26) = current_vel.at(38); // LSY
      qdm(27) = current_vel.at(39); // LEP
      qdm(28) = current_vel.at(40); // LWRY
      qdm(29) = current_vel.at(41); // LWRR
      qdm(30) = current_vel.at(42); // LWRP
      qdm(31) = current_vel.at(43); // LHDY
      qdm(32) = current_vel.at(17); // RSC
      qdm(33) = current_vel.at(18); // RSP
      qdm(34) = current_vel.at(19); // RSR
      qdm(35) = current_vel.at(20); // RSY
      qdm(36) = current_vel.at(21); // REP
      qdm(37) = current_vel.at(22); // RWRY
      qdm(38) = current_vel.at(23); // RWRR
      qdm(39) = current_vel.at(24); // RWRP
      qdm(40) = current_vel.at(25); // RHDY
    }

    qdm_filter_.update(qdm);
    const Eigen::VectorXd & qdm_filtered = qdm_filter_.eval();

    effective_mass = compute_effective_mass_with_mbc(robot().mbc(), *this, nail_normal_vector_world_frame);
    effective_mass_d = compute_effective_mass_d_with_mbc(robot().mbc(), *this, nail_normal_vector_world_frame, effective_mass);
    double dt_param = params_.impulse.delta_t > 0.0 ? params_.impulse.delta_t : 0.001;
    double c_res_param = params_.impulse.c_res;

    tau_imp_true_speed = (-1.0 * (c_res_param + 1.0) / dt_param) * J_.transpose() * effective_mass * P_n * J_ * qdm_filtered;

    if(realRobot().hasForceSensor("LeftHandForceSensor"))
    {
      Eigen::Matrix3d R = Eigen::AngleAxisd(-M_PI / 4.0, Eigen::Vector3d::UnitX()).toRotationMatrix();
      tau_imp_true_force = J_Larm_sensor_.bottomRows(3).transpose() * P_n_sub * (R * realRobot().forceSensor("LeftHandForceSensor").force());
    }

    // Floating base DOFs (0..5) are unactuated and do not contribute to joint impulsive torques
    Eigen::VectorXd q_d_arm = q_d;
    q_d_arm.head<6>().setZero();
    Eigen::VectorXd q_dd_arm = q_dd;
    q_dd_arm.head<6>().setZero();

    tau_imp = (-1.0 * (c_res_param + 1.0) / dt_param) * J_.transpose() * effective_mass * P_n * J_ * q_d_arm;
    tau_imp_act = (-1.0 * (c_res_param + 1.0) / dt_param) * J_.transpose() * effective_mass * P_n * J_ * qdm_filtered;

    Eigen::VectorXd raw_tau_imp_derivate_qp = -(c_res_param + 1.0) / dt_param * ((J_d.transpose() * effective_mass * P_n * J_
        + J_.transpose() * effective_mass_d * P_n * J_
        + J_.transpose() * effective_mass * P_n * J_d) * q_d_arm
        + (J_.transpose() * effective_mass * P_n * J_) * q_dd_arm);
    tau_imp_derivate_qp_filter_.update(raw_tau_imp_derivate_qp);
    tau_imp_derivate_qp = tau_imp_derivate_qp_filter_.eval();
    tau_imp_derivate = tau_imp_derivate_qp;

    Eigen::VectorXd qdm_d = (qdm_filtered - qd_previous) / solver().dt();
    Eigen::VectorXd raw_tau_imp_derivate_act = -(c_res_param + 1.0) / dt_param * ((J_d.transpose() * effective_mass * P_n * J_
        + J_.transpose() * effective_mass_d * P_n * J_
        + J_.transpose() * effective_mass * P_n * J_d) * qdm_filtered
        + (J_.transpose() * effective_mass * P_n * J_) * qdm_d);
    tau_imp_derivate_act_filter_.update(raw_tau_imp_derivate_act);
    tau_imp_derivate_act = tau_imp_derivate_act_filter_.eval();

    Eigen::VectorXd raw_tau_imp_derivate_num = (tau_imp_act - tau_imp_previous) / solver().dt();
    tau_imp_derivate_num_filter_.update(raw_tau_imp_derivate_num);
    tau_imp_derivate_num = tau_imp_derivate_num_filter_.eval();
    tau_imp_previous = tau_imp_act;

    end_effector_velocity = linear_jacobian * q_d;

    if(impulseConstraint && impulsive_constraint_flag && impulseConstraint->EffectiveLambda().size() == robot().mb().nrDof())
    {
      tau_imp = impulseConstraint->TorquePrediction();
      tau_imp_derivate_low_limit = impulseConstraint->RightSideLower();
      tau_imp_derivate_high_limit = impulseConstraint->RightSideUpper();
      tau_imp_derivate_qp = impulseConstraint->DerivativeQP();
    }
    else
    {
      tau_imp_derivate_low_limit.setConstant(std::numeric_limits<double>::quiet_NaN());
      tau_imp_derivate_high_limit.setConstant(std::numeric_limits<double>::quiet_NaN());
    }
    tau_imp_derivate = tau_imp_derivate_qp;
    qd_previous = qdm_filtered;
  }
  else
  {
    end_effector_velocity = hammer_tip_actual_velocity_vector;
  }

  update_ee_jog_joystick(solver().dt());
  if(ee_jog_enabled_)
  {
    update_ee_jog_interpolation(solver().dt());
  }

  total_time_elapsed += solver().dt();
  update_mobility_telemetry(solver().dt());
  plot_timer_ += solver().dt();
  if(plot_timer_ >= params_.plot_dt)
  {
    should_plot_tick_ = true;
    plot_timer_ = 0.0;
  }
  else
  {
    should_plot_tick_ = false;
  }

  // Keep stabilizer base static target pinned to nominal_com_ (ZMPCC applies dynamic offset inside StabilizerTask::run)
  if(stabilizerTask)
  {
    stabilizerTask->staticTarget(nominal_com_);
  }

  auto fType = (params_.control_mode == "Position")
                   ? mc_solver::FeedbackType::OpenLoop
                   : mc_solver::FeedbackType::ClosedLoopIntegrateReal;
  bool ret = mc_control::fsm::Controller::run(fType);
  if(!ret) return false;

  // 1. Retrieve simulation friction torque added to each joint
  if(datastore().has(robot().name() + "::GetSimFrictionTorques"))
  {
    const auto & sim_fric = datastore().call<const std::vector<double> &>(robot().name() + "::GetSimFrictionTorques");
    if(sim_fric.size() == sim_friction_torques_.size())
    {
      sim_friction_torques_ = sim_fric;
    }
  }

  // 2. Smooth feedforward friction compensation (Torque mode only)
  if(params_.control_mode == "Torque")
  {
    for(size_t i = 0; i < robot().refJointOrder().size(); ++i)
    {
      const auto & jname = robot().refJointOrder()[i];
      if(!robot().hasJoint(jname)) continue;
      auto jIndex = robot().jointIndexByName(jname);
      if(robot().mbc().jointTorque.size() <= jIndex || robot().mbc().jointTorque[jIndex].empty()) continue;

      if(!params_.friction.joints.empty())
      {
        if(std::find(params_.friction.joints.begin(), params_.friction.joints.end(), jname) == params_.friction.joints.end())
        {
          if(i < joint_friction_torques_.size()) joint_friction_torques_[i] = 0.0;
          continue;
        }
      }

      double vel = 0.0;
      if(params_.friction.use_ref_vel)
      {
        if(robot().mbc().alpha.size() > jIndex && !robot().mbc().alpha[jIndex].empty())
        {
          vel = robot().mbc().alpha[jIndex][0];
        }
      }
      else
      {
        if(realRobot().mbc().alpha.size() > jIndex && !realRobot().mbc().alpha[jIndex].empty())
        {
          vel = realRobot().mbc().alpha[jIndex][0];
        }
      }

      double v_th = params_.friction.v_th > 1e-6 ? params_.friction.v_th : 1e-6;
      double Tf = params_.friction.tau_c * std::tanh(vel / v_th) + params_.friction.f_v * vel;

      if(i < joint_friction_torques_.size())
      {
        joint_friction_torques_[i] = Tf;
      }

      if(enable_friction_compensation_)
      {
        double tau_cmd = robot().mbc().jointTorque[jIndex][0] + Tf;
        auto dof = robot().mb().jointPosInDof(jIndex);
        if(robot().tvmRobot().limits().tl.size() > dof && robot().tvmRobot().limits().tu.size() > dof)
        {
          double tl = robot().tvmRobot().limits().tl(dof);
          double tu = robot().tvmRobot().limits().tu(dof);
          tau_cmd = std::clamp(tau_cmd, tl, tu);
        }
        robot().mbc().jointTorque[jIndex][0] = tau_cmd;
      }
    }
  }

  return true;
}

void HammeringTask_Torque::reset(const mc_control::ControllerResetData & reset_data)
{
  total_time_elapsed = 0.0;
  plot_timer_ = 0.0;
  should_plot_tick_ = false;
  number_of_hits = 0;
  trajectories_executed = 0;
  impulsive_constraint_flag = false;
  impact_detected = false;
  bspline_active_ = false;
  sequence_stop_requested_ = false;
  bertec_verified_ = false;
  bertec_triggered_last_hit_ = false;
  last_bertec_impact_z_ = 0.0;
  swing_exit_reason_ = "idle";
  last_impact_lh_force_vec_.setZero();
  last_impact_lh_force_norm_ = 0.0;
  last_impact_bertec_force_vec_.setZero();
  last_impact_bertec_force_norm_ = 0.0;
  params_.impulse.activation_height = 0.0;

  if(ee_jog_enabled_)
  {
    enable_ee_jog(false);
  }
  ee_jog_hold_current_pose_ = false;
  return_to_initial_requested_ = false;
  start_hammering_requested_ = false;
  joystick_idle_time_ = 0.0;
  joystick_snap_back_pending_ = false;
  joystick_dpad_up_prev_ = false;
  joystick_dpad_down_prev_ = false;

  qd_filter_.reset(Eigen::VectorXd::Zero(robot().mb().nrDof()));
  qdm_filter_.reset(Eigen::VectorXd::Zero(robot().mb().nrDof()));
  tau_imp_derivate_filter_.reset(Eigen::VectorXd::Zero(robot().mb().nrDof()));
  tau_imp_derivate_qp_filter_.reset(Eigen::VectorXd::Zero(robot().mb().nrDof()));
  tau_imp_derivate_act_filter_.reset(Eigen::VectorXd::Zero(robot().mb().nrDof()));
  tau_imp_derivate_num_filter_.reset(Eigen::VectorXd::Zero(robot().mb().nrDof()));
  if(tau_imp_previous.size() == robot().mb().nrDof())
  {
    tau_imp.setZero();
    tau_imp_act.setZero();
    tau_imp_previous.setZero();
    tau_imp_derivate.setZero();
    tau_imp_derivate_qp.setZero();
    tau_imp_derivate_act.setZero();
    tau_imp_derivate_num.setZero();
    tau_imp_derivate_low_limit.setConstant(std::numeric_limits<double>::quiet_NaN());
    tau_imp_derivate_high_limit.setConstant(std::numeric_limits<double>::quiet_NaN());
    tau_imp_true_speed.setZero();
    tau_imp_true_force.setZero();
  }

  if(impulseConstraint)
  {
    solver().removeConstraintSet(*impulseConstraint);
    impulseConstraint.reset();
  }
  if(peakTorqueConstraint)
  {
    // Keep resident PeakTorqueConstraint in TVM solver across reset (just disable worker & bound)
    peakTorqueConstraint->setEnabled(false);
  }
  peak_torque_cbf_active = false;

  mc_control::fsm::Controller::reset(reset_data);

  saved_initial_posture_ = robot().mbc().q;
  hold_posture_ = saved_initial_posture_;
  ee_jog_target_pose_ = robot().frame(params_.hammer_head_frame).position();
  ee_jog_active_pose_ = ee_jog_target_pose_;

  nominal_com_ = robot().com();
  stabilizerTask->setContacts({mc_tasks::lipm_stabilizer::ContactState::Left,
                               mc_tasks::lipm_stabilizer::ContactState::Right});
  stabilizerTask->reset();
  apply_parameters();
  stabilizerTask->staticTarget(nominal_com_);
  stabilizerTask->enable();

  joint_friction_torques_.assign(robot().refJointOrder().size(), 0.0);
  sim_friction_torques_.assign(robot().refJointOrder().size(), 0.0);

  addContact({robot().name(), "ground", "LeftFoot", "AllGround", mc_rbdyn::Contact::defaultFriction, kStabilizerFootDof});
  addContact({robot().name(), "ground", "RightFoot", "AllGround", mc_rbdyn::Contact::defaultFriction, kStabilizerFootDof});

  mc_rtc::log::info("[HammeringTask_Torque] Controller reset complete ({} mode, LIPM active).", params_.control_mode);
}

Eigen::Matrix3d HammeringTask_Torque::strike_orientation() const
{
  Eigen::Matrix3d n_rot = nail_rot;
  if(robots().hasRobot(params_.nail_robot_name) && robot(params_.nail_robot_name).hasFrame(params_.nail_frame))
  {
    n_rot = robot(params_.nail_robot_name).frame(params_.nail_frame).position().rotation();
  }
  // Roll = +90 deg, Pitch = +90 deg: hammer striking face (+X_body) points down (-Z_world)
  // and hammer pointing axis (+Y_body) points forward (+X_world, away from the robot).
  return sva::RotX(M_PI / 2.0) * sva::RotY(M_PI / 2.0) * n_rot;
}

void HammeringTask_Torque::enable_ee_jog(bool enable)
{
  if(enable == ee_jog_enabled_) return;

  if(enable && !in_initial_state_)
  {
    mc_rtc::log::warning("[HammeringTask_Torque] Cannot enable EE Tracker while swinging/retracting.");
    return;
  }

  auto posture = getPostureTask(robot().name());
  if(enable)
  {
    ee_jog_target_pose_ = robot().frame(params_.hammer_head_frame).position();
    ee_jog_active_pose_ = ee_jog_target_pose_;

    ee_jog_task_ = std::make_shared<mc_tasks::TransformTask>(
        robot().frame(params_.hammer_head_frame), ee_jog_stiffness_, ee_jog_weight_);
    ee_jog_task_->name("ee_jog_transform");
    ee_jog_task_->damping(ee_jog_damping_);
    // Prioritize crisp translation tracking while keeping smooth 6-DOF orientation control
    Eigen::Vector6d ee_dimW;
    ee_dimW << 0.3, 0.3, 0.3, 1.0, 1.0, 1.0;
    ee_jog_task_->dimWeight(ee_dimW);
    ee_jog_task_->target(ee_jog_active_pose_);
    ee_jog_task_->refVelB(sva::MotionVecd::Zero());
    ee_jog_task_->refAccel(sva::MotionVecd::Zero());
    solver().addTask(ee_jog_task_);

    // Keep legs/waist/torso fully authoritative for LIPM balance, and guide the redundant 9-DOF left arm
    // in the nullspace toward a well-conditioned, mid-range posture away from elbow/wrist/clavicle singularities.
    if(posture)
    {
      static const std::map<std::string, double> kSingularityFreeLeftArm = {
          {"LSC", -0.15},  // Off +0.35 rad clavicle stop
          {"LSP", -0.65},  // Forward shoulder pitch over hammering workspace
          {"LSR",  0.35},  // Abducted cleanly away from Chest_Link2 self-collision
          {"LSY", -0.20},  // Mid-range shoulder yaw
          {"LEP", -1.70},  // Center of [-3.14, -0.28] elbow range (far from straight & folded stops)
          {"LWRY", -0.25}, // Mid-range forearm yaw
          {"LWRR", -0.20}, // Off wrist gimbal lock
          {"LWRP",  0.00}, // Center of tight [-0.73, +0.73] wrist pitch range
          {"LHDY",  0.00}  // Center of hand yaw range
      };

      auto target_q = robot().mbc().q;
      Eigen::VectorXd dimW = posture->dimWeight();
      dimW.setOnes();
      auto dofOffset = robot().mb().joint(0).dof();
      std::vector<tasks::qp::JointGains> arm_jgs;
      for(const auto & jname : left_arm_joints_)
      {
        if(robot().hasJoint(jname))
        {
          auto jIdx = static_cast<int>(robot().jointIndexByName(jname));
          const auto & joint = robot().mb().joint(jIdx);
          if(!pre_swing_posture_align_enabled_
             && kSingularityFreeLeftArm.count(jname) && jIdx < static_cast<int>(target_q.size())
             && !target_q[static_cast<size_t>(jIdx)].empty())
          {
            target_q[static_cast<size_t>(jIdx)][0] = kSingularityFreeLeftArm.at(jname);
          }
          if(joint.dof() > 0 && joint.dof() != 6)
          {
            auto dofIdx = robot().mb().jointPosInDof(jIdx) - dofOffset;
            if(dofIdx >= 0 && dofIdx + joint.dof() <= dimW.size())
            {
              // WS-1: keep the posture nullspace weak (dimW = 0.05) so it does not fight
              // ee_jog_task_ and create a steady-state QP offset against the EE target.
              dimW.segment(dofIdx, joint.dof()).setConstant(0.05);
            }
          }
          // WS-1: gentle singularity-free guidance (K = 4, D = 4) instead of stiff (6.0, 4.9)
          arm_jgs.emplace_back(jname, 4.0, 4.0);
        }
      }
      posture->posture(target_q);
      posture->dimWeight(dimW);
      posture->jointGains(solver(), arm_jgs);
    }

    ee_jog_enabled_ = true;
    ee_jog_hold_current_pose_ = true;
    return_to_initial_requested_ = false;
    joystick_idle_time_ = 0.0;
    joystick_snap_back_pending_ = false;
    joystick_active_command_ = false;
    mc_rtc::log::info("[HammeringTask_Torque] 6-DOF End-Effector Tracker ENABLED at pos=[{:.4f}, {:.4f}, {:.4f}]",
                      ee_jog_target_pose_.translation().x(),
                      ee_jog_target_pose_.translation().y(),
                      ee_jog_target_pose_.translation().z());
  }
  else
  {
    if(ee_jog_task_)
    {
      solver().removeTask(ee_jog_task_);
      ee_jog_task_.reset();
    }
    hold_posture_ = robot().mbc().q;
    if(posture)
    {
      Eigen::VectorXd dimW = posture->dimWeight();
      dimW.setOnes();
      posture->dimWeight(dimW);
      posture->stiffness(params_.posture.base_stiffness);
      posture->damping(params_.posture.base_damping);
      posture->weight(params_.posture.base_weight);
      posture->posture(hold_posture_);
    }
    ee_jog_enabled_ = false;
    joystick_idle_time_ = 0.0;
    joystick_snap_back_pending_ = false;
    joystick_active_command_ = false;
    mc_rtc::log::info("[HammeringTask_Torque] 6-DOF End-Effector Tracker DISABLED. Holding current pose smoothly.");
  }
}

void HammeringTask_Torque::update_ee_jog_interpolation(double dt)
{
  if(!ee_jog_enabled_ || !ee_jog_task_) return;

  // Clamp target within safe humanoid workspace box
  ee_jog_target_pose_.translation() =
      ee_jog_target_pose_.translation().cwiseMax(ee_jog_min_bounds_).cwiseMin(ee_jog_max_bounds_);

  // 1. Velocity-clamped linear interpolation + exact velocity feedforward
  Eigen::Vector3d p_tgt = ee_jog_target_pose_.translation();
  Eigen::Vector3d p_old = ee_jog_active_pose_.translation();
  Eigen::Vector3d p_act = p_old;
  Eigen::Vector3d dp = p_tgt - p_old;
  double dist = dp.norm();
  double max_dp = ee_jog_max_linear_vel_ * dt;
  if(dist > max_dp && dist > 1e-6)
  {
    p_act = p_old + (max_dp / dist) * dp;
  }
  else
  {
    p_act = p_tgt;
  }
  Eigen::Vector3d v_world = Eigen::Vector3d::Zero();
  if(dt > 1e-9)
  {
    v_world = (p_act - p_old) / dt;
  }

  // 2. Angular-velocity-clamped SLERP interpolation + exact angular velocity feedforward
  Eigen::Quaterniond q_tgt(ee_jog_target_pose_.rotation());
  Eigen::Quaterniond q_old(ee_jog_active_pose_.rotation());
  q_tgt.normalize();
  q_old.normalize();
  if(q_old.dot(q_tgt) < 0.0)
  {
    q_tgt.coeffs() = -q_tgt.coeffs();
  }
  double cos_theta = std::clamp(q_old.dot(q_tgt), -1.0, 1.0);
  double angle = 2.0 * std::acos(cos_theta);
  double max_angle = ee_jog_max_angular_vel_ * dt;
  Eigen::Quaterniond q_act = q_tgt;
  if(angle > max_angle && angle > 1e-5)
  {
    q_act = q_old.slerp(max_angle / angle, q_tgt);
  }
  Eigen::Matrix3d R_new = q_act.toRotationMatrix();
  // In sva, PTransformd::rotation() = E_ee_0 (world -> body), so R_step_body = E_new * E_old^T
  Eigen::AngleAxisd aa_body(R_new * q_old.toRotationMatrix().transpose());
  Eigen::Vector3d w_body = Eigen::Vector3d::Zero();
  if(dt > 1e-9 && std::abs(aa_body.angle()) > 1e-7)
  {
    w_body = -(aa_body.angle() / dt) * aa_body.axis();
  }
  Eigen::Vector3d v_body = R_new * v_world;

  ee_jog_active_pose_ = sva::PTransformd(R_new, p_act);
  ee_jog_task_->target(ee_jog_active_pose_);
  ee_jog_task_->refVelB(sva::MotionVecd(w_body, v_body));
  ee_jog_task_->refAccel(sva::MotionVecd::Zero());
}

void HammeringTask_Torque::update_ee_jog_joystick(double dt)
{
  if(!joystick_stick_func_)
  {
    if(!datastore().has("Joystick::connected") || !datastore().has("Joystick::Stick")
       || !datastore().has("Joystick::Button") || !datastore().has("Joystick::ButtonEvent")
       || !datastore().has("Joystick::Trigger"))
    {
      return;
    }
    joystick_stick_func_ =
        datastore().get<std::function<Eigen::Vector2d(joystickAnalogicInputs)>>("Joystick::Stick");
    joystick_button_func_ = datastore().get<std::function<bool(joystickButtonInputs)>>("Joystick::Button");
    joystick_button_event_func_ =
        datastore().get<std::function<bool(joystickButtonInputs)>>("Joystick::ButtonEvent");
    joystick_trigger_func_ = datastore().get<std::function<double(joystickAnalogicInputs)>>("Joystick::Trigger");
    mc_rtc::log::info("[HammeringTask_Torque] Joystick EE jogging enabled.");
  }

  if(!datastore().has("Joystick::connected") || !datastore().get<bool>("Joystick::connected"))
  {
    if(ee_jog_enabled_ && ee_jog_task_
       && (ee_jog_target_pose_.translation() - ee_jog_active_pose_.translation()).norm() > 1e-6)
    {
      ee_jog_target_pose_ = ee_jog_active_pose_;
      ee_jog_task_->target(ee_jog_active_pose_);
      ee_jog_task_->refVelB(sva::MotionVecd::Zero());
      mc_rtc::log::warning("[HammeringTask_Torque] Joystick disconnected mid-jog: target frozen.");
    }
    joystick_idle_time_ = 0.0;
    joystick_snap_back_pending_ = false;
    joystick_dpad_up_prev_ = false;
    joystick_dpad_down_prev_ = false;
    return;
  }

  // B button (Circle on DualShock, press edge): stop hammering immediately in any state (including mid-swing/retract).
  if(joystick_button_event_func_(joystickButtonInputs::B) && joystick_button_func_(joystickButtonInputs::B))
  {
    sequence_stop_requested_ = true;
    start_hammering_requested_ = false;
    start_align_requested_ = false;
    mc_rtc::log::warning("[Joystick] B/Circle pressed: stop hammering requested!");
    return;
  }

  if(!in_initial_state_) return;

  // D-pad Down (rising edge): set hitting target XYZ only from current real hammer pose.
  const bool dpad_down = datastore().has("Joystick::DownPad") && datastore().get<bool>("Joystick::DownPad");
  if(dpad_down && !joystick_dpad_down_prev_)
  {
    params_.trajectory.nail_target_position = realRobot().frame(params_.hammer_head_frame).position().translation();
    mc_rtc::log::success("[Joystick] Hitting target XYZ set: [{:.4f}, {:.4f}, {:.4f}]",
                         params_.trajectory.nail_target_position.x(),
                         params_.trajectory.nail_target_position.y(),
                         params_.trajectory.nail_target_position.z());
  }
  joystick_dpad_down_prev_ = dpad_down;

  // D-pad Up (rising edge): save current full posture as return/initial posture.
  const bool dpad_up = datastore().has("Joystick::UpPad") && datastore().get<bool>("Joystick::UpPad");
  if(dpad_up && !joystick_dpad_up_prev_)
  {
    saved_initial_posture_ = robot().mbc().q;
    mc_rtc::log::info("[Joystick] Return posture saved from current pose.");
  }
  joystick_dpad_up_prev_ = dpad_up;

  // A button (press edge): start hammering.
  if(joystick_button_event_func_(joystickButtonInputs::A) && joystick_button_func_(joystickButtonInputs::A))
  {
    start_hammering_requested_ = true;
    joystick_idle_time_ = 0.0;
    joystick_snap_back_pending_ = false;
    mc_rtc::log::info("[Joystick] A pressed: start hammering requested.");
    return;
  }

  // Jog-toggle (press edge). PS4: Share = js button 8 (enum CENTER). R2 (js 7) is
  // reserved for the +Z "up" trigger command; on Xbox index 8 is the Guide button.
  if(joystick_button_event_func_(joystickButtonInputs::CENTER) && joystick_button_func_(joystickButtonInputs::CENTER))
  {
    enable_ee_jog(!ee_jog_enabled_);
    return;
  }

  if(!ee_jog_enabled_ || !ee_jog_task_)
  {
    joystick_active_command_ = false;
    return;
  }

  // Y button (press edge): align target orientation with hammer normal.
  if(joystick_button_event_func_(joystickButtonInputs::Y) && joystick_button_func_(joystickButtonInputs::Y))
  {
    Eigen::Vector3d y_out_world;
    ee_jog_target_pose_.rotation() = compute_swing_strike_orientation(nail_normal_vector_world_frame, y_out_world);
    ee_jog_task_->target(ee_jog_target_pose_);
    ee_jog_task_->refVelB(sva::MotionVecd::Zero());
    joystick_idle_time_ = 0.0;
    joystick_snap_back_pending_ = false;
    joystick_active_command_ = true;
    mc_rtc::log::info("[Joystick] Y: EE target orientation aligned with hammer normal.");
    return;
  }

  constexpr double kDeadzone = 0.15;
  constexpr double kSnapBackDelay = 0.30;
  constexpr double kMaxAngVel = 0.35;

  const Eigen::Vector2d stick = joystick_stick_func_(joystickAnalogicInputs::L_STICK);
  double sx = (stick(0) - 0.5) * 2.0;
  double sy = (stick(1) - 0.5) * 2.0;
  if(std::abs(sx) < kDeadzone) sx = 0.0;
  if(std::abs(sy) < kDeadzone) sy = 0.0;

  const double rt = joystick_trigger_func_(joystickAnalogicInputs::RT);
  const double lt = joystick_trigger_func_(joystickAnalogicInputs::LT);
  double rz = (rt < 1.0 - kDeadzone ? (1.0 - rt) : 0.0) - (lt < 1.0 - kDeadzone ? (1.0 - lt) : 0.0);

  const Eigen::Vector2d rstick = joystick_stick_func_(joystickAnalogicInputs::R_STICK);
  double rx = (rstick(0) - 0.5) * 2.0;
  double ry = (rstick(1) - 0.5) * 2.0;
  if(std::abs(rx) < kDeadzone) rx = 0.0;
  if(std::abs(ry) < kDeadzone) ry = 0.0;

  const double yaw = (joystick_button_func_(joystickButtonInputs::RB) ? 1.0 : 0.0)
                     - (joystick_button_func_(joystickButtonInputs::LB) ? 1.0 : 0.0);

  if(sx != 0.0 || sy != 0.0 || rz != 0.0 || rx != 0.0 || ry != 0.0 || yaw != 0.0)
  {
    joystick_idle_time_ = 0.0;
    joystick_snap_back_pending_ = true;
    joystick_active_command_ = true;
    ee_jog_target_pose_.translation() += Eigen::Vector3d(sx, sy, rz) * (ee_jog_max_linear_vel_ * dt);
    ee_jog_target_pose_.translation() =
        ee_jog_target_pose_.translation().cwiseMax(ee_jog_min_bounds_).cwiseMin(ee_jog_max_bounds_);
    const Eigen::Matrix3d R_delta =
        (Eigen::AngleAxisd(ry * kMaxAngVel * dt, Eigen::Vector3d::UnitX())
         * Eigen::AngleAxisd(rx * kMaxAngVel * dt, Eigen::Vector3d::UnitY())
         * Eigen::AngleAxisd(yaw * kMaxAngVel * dt, Eigen::Vector3d::UnitZ()))
            .toRotationMatrix();
    ee_jog_target_pose_.rotation() = ee_jog_target_pose_.rotation() * R_delta;
  }
  else if(joystick_snap_back_pending_)
  {
    joystick_active_command_ = true;
    joystick_idle_time_ += dt;
    if(joystick_idle_time_ >= kSnapBackDelay)
    {
      ee_jog_target_pose_ = robot().frame(params_.hammer_head_frame).position();
      ee_jog_active_pose_ = ee_jog_target_pose_;
      ee_jog_task_->target(ee_jog_active_pose_);
      ee_jog_task_->refVelB(sva::MotionVecd::Zero());
      joystick_idle_time_ = 0.0;
      joystick_snap_back_pending_ = false;
      joystick_active_command_ = false;
    }
  }
  else
  {
    // Also yield alignment while a GUI / Move-to-Retract target is still interpolating
    const double pos_diff = (ee_jog_target_pose_.translation() - ee_jog_active_pose_.translation()).norm();
    const Eigen::Matrix3d R_diff = ee_jog_target_pose_.rotation() * ee_jog_active_pose_.rotation().transpose();
    const double ang_diff = std::acos(std::clamp(0.5 * (R_diff.trace() - 1.0), -1.0, 1.0));
    joystick_active_command_ = (pos_diff > 1e-3 || ang_diff > 5e-3);
  }
}

void HammeringTask_Torque::move_ee_to_retract_spot()
{
  if(!in_initial_state_)
  {
    mc_rtc::log::warning("[HammeringTask_Torque] Move to Retract Spot is only available in idle state.");
    return;
  }
  if(!ee_jog_enabled_)
  {
    enable_ee_jog(true);
  }
  Eigen::Vector3d ready_pos = params_.trajectory.nail_target_position + params_.retract.retract_offset;
  ee_jog_target_pose_ = sva::PTransformd(strike_orientation(), ready_pos);
  mc_rtc::log::info("[HammeringTask_Torque] Smoothly moving EE to retract/ready spot: [{:.4f}, {:.4f}, {:.4f}]",
                    ready_pos.x(), ready_pos.y(), ready_pos.z());
}

void HammeringTask_Torque::request_smooth_return_to_initial()
{
  if(ee_jog_enabled_)
  {
    enable_ee_jog(false);
  }
  ee_jog_hold_current_pose_ = false;
  return_to_initial_requested_ = true;
  mc_rtc::log::info("[HammeringTask_Torque] Requested smooth C1 return to initial posture ({:.2f}s).",
                    params_.posture.return_ramp_duration);
}

int HammeringTask_Torque::get_dof(const std::string & jname) const
{
  if(robot().hasJoint(jname))
  {
    auto jIndex = robot().jointIndexByName(jname);
    return robot().mb().jointPosInDof(jIndex);
  }
  return 29; // default to LWRR
}

Eigen::Matrix3d HammeringTask_Torque::compute_hammer_mobility(const rbd::MultiBodyConfig & mbc)
{
  const auto & rob = robot();
  const auto & mb = rob.mb();
  const Eigen::Index N = mb.nrDof();

  const auto & world_frame_jacobian = hammer_jac_->jacobian(mb, mbc);
  Eigen::MatrixXd full_world_frame_jacobian(6, N);
  hammer_jac_->fullJacobian(mb, world_frame_jacobian, full_world_frame_jacobian);
  const Eigen::MatrixXd Jv = full_world_frame_jacobian.bottomRows(3);

  fd_->computeH(mb, mbc);
  Eigen::MatrixXd M_eff = fd_->H();

  // Add fallback reflected rotor inertia (0.05) only where RBDyn::computeH() does not embed Ir * kr^2
  const int startParam = mb.joint(0).dof();
  for(int jIdx = 0; jIdx < mb.nrJoints(); ++jIdx)
  {
    const auto & j = mb.joint(jIdx);
    const int dofPos = mb.jointPosInDof(jIdx);
    if(dofPos >= startParam && j.dof() > 0)
    {
      const double Ir = j.rotorInertia();
      const double kr = j.gearRatio();
      const double J_embedded = (j.dof() == 1 && kr != 0.0 && Ir > 0.0) ? (Ir * kr * kr) : 0.0;
      if(J_embedded <= 0.0)
      {
        const double diag_val = (Ir > 0.0) ? Ir : 0.05;
        for(int d = 0; d < j.dof(); ++d)
        {
          M_eff(dofPos + d, dofPos + d) += diag_val;
        }
      }
    }
  }

  auto M_ldlt = M_eff.ldlt();
  const Eigen::MatrixXd Minv_JvT = M_ldlt.solve(Jv.transpose());
  Eigen::Matrix3d G = Jv * Minv_JvT;

  // Project into bilateral LeftFoot / RightFoot 6D contact nullspace:
  //   G = J_v Z (Z^T M_0 Z)^{-1} Z^T J_v^T = J_v M_0^{-1} J_v^T - B^T A^{-1} B
  const int n_feet = (left_foot_jac_ ? 1 : 0) + (right_foot_jac_ ? 1 : 0);
  if(n_feet > 0)
  {
    Eigen::MatrixXd J_c = Eigen::MatrixXd::Zero(6 * n_feet, N);
    Eigen::MatrixXd J_full(6, N);
    int row = 0;
    if(left_foot_jac_)
    {
      left_foot_jac_->fullJacobian(mb, left_foot_jac_->jacobian(mb, mbc), J_full);
      J_c.middleRows(row, 6) = J_full;
      row += 6;
    }
    if(right_foot_jac_)
    {
      right_foot_jac_->fullJacobian(mb, right_foot_jac_->jacobian(mb, mbc), J_full);
      J_c.middleRows(row, 6) = J_full;
    }
    const Eigen::MatrixXd Minv_JcT = M_ldlt.solve(J_c.transpose());
    Eigen::MatrixXd A = J_c * Minv_JcT;
    A.diagonal().array() += 1e-9;
    const Eigen::MatrixXd B = J_c * Minv_JvT;
    G -= B.transpose() * A.ldlt().solve(B);
  }

  // Symmetrize for numerical stability in eigendecomposition
  return 0.5 * (G + G.transpose());
}

Eigen::Matrix3d HammeringTask_Torque::compute_hammer_lambda_eff(const rbd::MultiBodyConfig & mbc)
{
  const Eigen::Matrix3d G = compute_hammer_mobility(mbc);
  if(std::abs(G.determinant()) <= 1e-12)
  {
    return Eigen::Matrix3d::Zero();
  }
  return G.inverse();
}

std::vector<std::string> HammeringTask_Torque::mobility_active_joints() const
{
  std::vector<std::string> joints = left_arm_joints_;
  if(params_.mobility.include_torso_joints)
  {
    joints.emplace_back("WP");
    joints.emplace_back("WY");
  }
  return joints;
}

void HammeringTask_Torque::update_mobility_telemetry(double /*dt*/)
{
  if(!mobility_worker_)
  {
    return;
  }

  // O(1) lock-free read of latest worker output (zero heavy math on RT thread)
  const auto & out = mobility_worker_->latestOutput();
  mobility_metrics_ = out.current_metrics;
  mobility_star_metrics_ = out.star_metrics;
  has_q_star_impact_ = out.has_q_star;
  if(out.has_q_star && out.q_star_impact.size() == robot().mbc().q.size())
  {
    q_star_impact_ = out.q_star_impact;
    q_star_active_ = out.q_star_active;
  }
  mobility_star_pos_err_ = out.impact_pos_err;
  mobility_star_ori_err_deg_ = out.impact_ori_err_deg;
  mobility_worker_solve_ms_ = out.solve_time_ms;
  mobility_worker_seq_ = out.seq;
  if(out.projected_grad_current.size() == robot().mb().nrDof())
  {
    cached_mobility_grad_ = out.projected_grad_current;
  }

  // Non-blocking snapshot submission to dedicated worker core.
  // Freeze impact-pose optimization during HammeringSwing (bspline_active_ == true).
  mobility_worker_->submitInput(robot().mbc().q,
                                params_.trajectory.nail_target_position,
                                nail_normal_vector_world_frame,
                                params_.mobility,
                                !bspline_active_,
                                pre_swing_posture_align_enabled_);
}

void HammeringTask_Torque::apply_mobility_posture_step(double dt, double step_gain_override)
{
  // Frozen during HammeringSwing (only used for idle pre-swing alignment in HammeringInitial)
  if(bspline_active_)
  {
    return;
  }

  const double alpha = (step_gain_override >= 0.0)
                           ? step_gain_override
                           : std::max(params_.mobility.step_gain, params_.trajectory.effective_mass_maximization_weight);
  auto posture = getPostureTask(robot().name());
  if(!posture || alpha <= 1e-9 || cached_mobility_grad_.size() != robot().mb().nrDof())
  {
    return;
  }

  // Anchor updates to the current feasible robot configuration q (never accumulate onto q_target)
  // and step along the worker's nullspace-projected gradient N_task * grad(J_v2) to prevent wind-up.
  auto q_target = posture->posture();
  const auto & q_actual = robot().mbc().q;
  const auto active_joints = mobility_active_joints();
  const double max_offset = std::clamp(params_.mobility.max_joint_vel * 0.25, 0.01, 0.15);
  const double max_step = std::max(0.01, params_.mobility.max_joint_vel) * dt;
  const double wrist_margin_rad = std::max(0.0, params_.mobility.wrist_margin_deg) * M_PI / 180.0;
  const double torso_margin_rad = std::max(0.0, params_.mobility.torso_margin_deg) * M_PI / 180.0;

  auto is_wrist = [](const std::string & jn) {
    return jn == "LWRP" || jn == "LWRR" || jn == "LWRY" || jn == "LHDY";
  };
  auto is_torso = [](const std::string & jn) {
    return jn == "WP" || jn == "WY";
  };

  for(const auto & jname : active_joints)
  {
    if(!robot().hasJoint(jname)) continue;
    const unsigned int jIdx = robot().jointIndexByName(jname);
    if(q_target[jIdx].size() != 1 || q_actual[jIdx].size() != 1) continue;
    const int dof_idx = robot().mb().jointPosInDof(static_cast<int>(jIdx));

    const double q_cur = q_actual[jIdx][0];
    const double dq = std::clamp(-alpha * cached_mobility_grad_(dof_idx), -max_offset, max_offset);
    double q_new = q_cur + dq;

    const double ql = robot().ql()[jIdx][0];
    const double qu = robot().qu()[jIdx][0];
    double margin = 0.0;
    if(is_wrist(jname))
    {
      margin = std::min(wrist_margin_rad, 0.4 * (qu - ql));
    }
    else if(is_torso(jname))
    {
      margin = std::min(torso_margin_rad, 0.4 * (qu - ql));
    }

    const double lo = ql + margin;
    const double hi = qu - margin;

    if(q_cur > hi)
    {
      q_new = (q_new > q_cur) ? std::max(hi, q_cur - max_step) : std::max(hi, q_new);
    }
    else if(q_cur < lo)
    {
      q_new = (q_new < q_cur) ? std::min(lo, q_cur + max_step) : std::min(lo, q_new);
    }
    else
    {
      q_new = std::clamp(q_new, lo, hi);
    }

    q_target[jIdx][0] = std::clamp(q_new, ql, qu);
  }
  posture->posture(q_target);
}

Eigen::VectorXd HammeringTask_Torque::active_joints_q_actual() const
{
  const auto active = mobility_active_joints();
  Eigen::VectorXd q_act = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(active.size()));
  for(size_t k = 0; k < active.size(); ++k)
  {
    if(!robot().hasJoint(active[k])) continue;
    const unsigned int jIdx = robot().jointIndexByName(active[k]);
    if(robot().mbc().q[jIdx].size() == 1)
    {
      q_act(static_cast<Eigen::Index>(k)) = robot().mbc().q[jIdx][0];
    }
  }
  return q_act;
}

double HammeringTask_Torque::compute_q_star_tracking_err_inf() const
{
  if(!has_q_star_impact_ || q_star_impact_.size() != robot().mbc().q.size())
  {
    return 0.0;
  }
  double max_err = 0.0;
  for(const auto & jname : mobility_active_joints())
  {
    if(!robot().hasJoint(jname)) continue;
    const unsigned int jIdx = robot().jointIndexByName(jname);
    if(robot().mbc().q[jIdx].size() == 1 && q_star_impact_[jIdx].size() == 1)
    {
      max_err = std::max(max_err, std::abs(robot().mbc().q[jIdx][0] - q_star_impact_[jIdx][0]));
    }
  }
  return max_err;
}

double HammeringTask_Torque::compute_effective_mass_with_mbc(
  rbd::MultiBodyConfig mbc,
  mc_control::fsm::Controller & ctl_,
  const Eigen::Vector3d & normal_vector)
{
  HammeringTask_Torque & ctl = static_cast<HammeringTask_Torque &>(ctl_);
  const auto & world_frame_jacobian = ctl.hammer_jac_->jacobian(ctl.robot().mb(), mbc);
  Eigen::MatrixXd full_world_frame_jacobian(6, ctl.robot().mb().nrDof());
  ctl.hammer_jac_->fullJacobian(ctl.robot().mb(), world_frame_jacobian, full_world_frame_jacobian);
  Eigen::MatrixXd linear_jacobian = full_world_frame_jacobian.bottomRows(3);

  ctl.fd_->computeH(ctl.robot().mb(), mbc);
  const Eigen::MatrixXd & M = ctl.fd_->H();
  Eigen::VectorXd Jt_n = linear_jacobian.transpose() * normal_vector;
  double inv_m = Jt_n.dot(M.ldlt().solve(Jt_n));
  return (std::abs(inv_m) > 1e-12) ? (1.0 / inv_m) : 0.0;
}

double HammeringTask_Torque::compute_effective_mass_d_with_mbc(
  rbd::MultiBodyConfig mbc,
  mc_control::fsm::Controller & ctl_,
  const Eigen::Vector3d & normal_vector,
  double eff_mass)
{
  HammeringTask_Torque & ctl = static_cast<HammeringTask_Torque &>(ctl_);
  const auto & world_frame_jacobian = ctl.hammer_jac_->jacobian(ctl.robot().mb(), mbc);
  Eigen::MatrixXd full_world_frame_jacobian(6, ctl.robot().mb().nrDof());
  ctl.hammer_jac_->fullJacobian(ctl.robot().mb(), world_frame_jacobian, full_world_frame_jacobian);
  Eigen::MatrixXd linear_jacobian = full_world_frame_jacobian.bottomRows(3);

  const auto & world_frame_jacobian_dot = ctl.hammer_jac_->jacobianDot(ctl.robot().mb(), mbc);
  Eigen::MatrixXd full_world_frame_jacobian_dot(6, ctl.robot().mb().nrDof());
  ctl.hammer_jac_->fullJacobian(ctl.robot().mb(), world_frame_jacobian_dot, full_world_frame_jacobian_dot);
  Eigen::MatrixXd linear_jacobiand = full_world_frame_jacobian_dot.bottomRows(3);

  ctl.fd_->computeH(ctl.robot().mb(), mbc);
  const Eigen::MatrixXd & M = ctl.fd_->H();
  auto M_ldlt = M.ldlt();

  const Eigen::MatrixXd & C = ctl.coriolis_->coriolis(ctl.robot().mb(), mbc);
  Eigen::MatrixXd M_d = C + C.transpose();

  Eigen::VectorXd Jt_n = linear_jacobian.transpose() * normal_vector;
  Eigen::VectorXd Jdt_n = linear_jacobiand.transpose() * normal_vector;
  Eigen::VectorXd Minv_Jt_n = M_ldlt.solve(Jt_n);

  double d_inv_m = 2.0 * Jdt_n.dot(Minv_Jt_n) - Minv_Jt_n.dot(M_d * Minv_Jt_n);
  return -d_inv_m * eff_mass * eff_mass;
}

void HammeringTask_Torque::export_impact_prediction_data(const std::string & custom_path)
{
  std::string file_path = custom_path.empty() ? "/tmp/impact_prediction_data.json" : custom_path;
  mc_rtc::log::info("[HammeringTask_Torque] Exporting impact data for offline Task 1 model to: {}", file_path);

  const auto & rob = robot();
  const auto & mbc = rob.mbc();
  const auto & mb = rob.mb();
  const Eigen::Index N = mb.nrDof();
  const Eigen::Index n = N - 6;

  // 1. Robot rigid-body mass matrix M_robot (N x N)
  rbd::ForwardDynamics fd(mb);
  fd.computeH(mb, mbc);
  Eigen::MatrixXd M_robot = fd.H();

  // 2. Supporting floor contact Jacobian J_c for feet
  std::vector<std::string> contact_surfaces = {"LeftFoot", "RightFoot"};
  Eigen::MatrixXd J_c = Eigen::MatrixXd::Zero(6 * contact_surfaces.size(), N);
  for(size_t i = 0; i < contact_surfaces.size(); ++i)
  {
    if(rob.hasSurface(contact_surfaces[i]))
    {
      const auto & surf = rob.surface(contact_surfaces[i]);
      rbd::Jacobian c_jac(mb, surf.bodyName());
      Eigen::MatrixXd J_full(6, N);
      c_jac.fullJacobian(mb, c_jac.jacobian(mb, mbc), J_full);
      J_c.middleRows(i * 6, 6) = J_full;
    }
  }

  // 3. Extract actuated joint state, reflected rotor inertias J_m, q0, and v_pre
  std::vector<std::string> actuated_joint_names(n);
  Eigen::VectorXd J_m = Eigen::VectorXd::Zero(n);
  Eigen::VectorXd q0 = Eigen::VectorXd::Zero(n);
  Eigen::VectorXd v_pre = Eigen::VectorXd::Zero(N);

  const auto & b_vel = mbc.bodyVelW[0];
  v_pre.segment<3>(0) = b_vel.angular();
  v_pre.segment<3>(3) = b_vel.linear();

  for(int jIdx = 1; jIdx < mb.nrJoints(); ++jIdx)
  {
    const auto & j = mb.joint(jIdx);
    for(int d = 0; d < j.dof(); ++d)
    {
      int fullDof = mb.jointPosInDof(jIdx) + d;
      int dofIdx = fullDof - 6;
      if(dofIdx >= 0 && dofIdx < n)
      {
        actuated_joint_names[dofIdx] = (j.dof() == 1) ? j.name() : (j.name() + "_" + std::to_string(d));

        double Ir = j.rotorInertia();
        double kr = j.gearRatio();
        double J_refl = (kr > 0.0) ? (Ir * kr * kr) : Ir;
        J_m(dofIdx) = (J_refl > 0.0) ? J_refl : 0.05;

        if(mbc.alpha[jIdx].size() > static_cast<size_t>(d))
        {
          v_pre(fullDof) = mbc.alpha[jIdx][d];
        }

        if(mbc.q[jIdx].size() > static_cast<size_t>(d))
        {
          q0(dofIdx) = mbc.q[jIdx][d];
        }
      }
    }
  }

  // 4. Impact normal Jacobian and post-impact velocity v_post
  rbd::Jacobian hammer_jac(mb, params_.hammer_head_frame);
  Eigen::MatrixXd J_hammer_full(6, N);
  hammer_jac.fullJacobian(mb, hammer_jac.jacobian(mb, mbc), J_hammer_full);
  Eigen::MatrixXd J_lin = J_hammer_full.bottomRows(3);
  Eigen::VectorXd J_n = nail_normal_vector_world_frame.transpose() * J_lin;

  double c_res = params_.impulse.c_res;
  double v_normal_pre = J_n.dot(v_pre);

  Eigen::MatrixXd M0 = M_robot;
  M0.bottomRightCorner(n, n) += J_m.asDiagonal();

  Eigen::MatrixXd A_imp = Eigen::MatrixXd::Zero(N + J_c.rows() + 1, N + J_c.rows() + 1);
  A_imp.block(0, 0, N, N) = M0;
  A_imp.block(0, N, N, J_c.rows()) = J_c.transpose();
  A_imp.block(0, N + J_c.rows(), N, 1) = J_n;
  A_imp.block(N, 0, J_c.rows(), N) = J_c;
  A_imp.block(N + J_c.rows(), 0, 1, N) = J_n.transpose();

  Eigen::VectorXd b_imp = Eigen::VectorXd::Zero(N + J_c.rows() + 1);
  b_imp(N + J_c.rows()) = -(1.0 + c_res) * v_normal_pre;

  Eigen::VectorXd sol = A_imp.colPivHouseholderQr().solve(b_imp);
  Eigen::VectorXd Delta_v = sol.head(N);
  Eigen::VectorXd v_post = v_pre + Delta_v;

  // 5. Save to JSON using mc_rtc::Configuration
  mc_rtc::Configuration data;
  data.add("robot_name", rob.name());
  data.add("time", total_time_elapsed);
  data.add("number_of_hits", number_of_hits);
  data.add("total_dofs", N);
  data.add("actuated_dofs", n);
  data.add("joint_names", actuated_joint_names);
  data.add("ref_joint_order", rob.module().ref_joint_order());

  data.add("M_robot", M_robot);
  data.add("J_c", J_c);
  data.add("J_m", J_m);
  data.add("v_pre", v_pre);
  data.add("v_post", v_post);
  data.add("J_imp", J_n);
  data.add("q0", q0);
  data.add("nail_normal", nail_normal_vector_world_frame);
  data.add("c_res", c_res);
  data.add("v_normal_pre", v_normal_pre);

  double hand_force = realRobot().hasForceSensor("LeftHandForceSensor") ?
      realRobot().forceSensor("LeftHandForceSensor").force().norm() : 0.0;
  data.add("hand_force", hand_force);
  data.add("bertec_force", bertec_wrench_.force().norm());
  data.add("hammer_head_pos", rob.frame(params_.hammer_head_frame).position().translation());
  data.add("floating_base_pos", rob.posW().translation());
  Eigen::Quaterniond q_base(rob.posW().rotation().transpose());
  data.add("floating_base_quat", std::vector<double>{q_base.w(), q_base.x(), q_base.y(), q_base.z()});

  data.save(file_path);
  mc_rtc::log::success("[HammeringTask_Torque] Successfully saved impact prediction inputs to {}", file_path);
}

hammer_alignment::AlignmentConfig HammeringTask_Torque::build_alignment_config() const
{
  hammer_alignment::AlignmentConfig cfg;
  cfg.lh_contact_threshold = params_.alignment.lh_contact_threshold;
  cfg.bertec_contact_threshold = params_.alignment.bertec_contact_threshold;
  cfg.baseline_window_ms = {params_.alignment.baseline_window_ms.x(), params_.alignment.baseline_window_ms.y()};
  cfg.impulse_window_ms = params_.alignment.impulse_window_ms;
  cfg.learning_rate_xy = params_.alignment.learning_rate_xy;
  cfg.max_step_xy = params_.alignment.max_step_xy;
  cfg.max_total_correction_xy = params_.alignment.max_total_correction_xy;
  cfg.convergence_tol_xy = params_.alignment.convergence_tol_xy;
  cfg.convergence_moment_tol = params_.alignment.convergence_moment_tol;
  cfg.max_probe_taps = params_.alignment.max_probe_taps;
  cfg.sensor_mode = params_.alignment.sensor_mode;
  cfg.tangential_ratio_threshold = params_.alignment.tangential_ratio_threshold;
  cfg.min_target_z = params_.impact.min_target_z;
  cfg.z_offset = params_.impact.bertec_z_offset;
  return cfg;
}

void HammeringTask_Torque::reset_alignment_state()
{
  wrench_analyzer_.reset();
  alignment_updater_.reset();
  alignment_updater_.initialize(params_.trajectory.nail_target_position.head<2>(),
                                params_.trajectory.nail_target_position.z());
  alignment_tap_index_ = 0;
  last_alignment_est_ = hammer_alignment::AlignmentEstimate{};
  last_alignment_update_ = hammer_alignment::AlignmentUpdateResult{};
}

void HammeringTask_Torque::push_alignment_wrench_sample(double t)
{
  hammer_alignment::WrenchSample s;
  s.t = t;

  s.lh_wrench = lh_wrench_comp_;

  s.nail_wrench = bertec_wrench_;
  bool bertec_stale = datastore().has("BertecForceSensor::stale") && datastore().get<bool>("BertecForceSensor::stale");
  s.nail_sensor_valid = ((bertec_connected_ && !bertec_stale) || sim_nail_sensor_connected_);

  // Use realRobot() physical poses for lever-arm projection so open-loop cmd-real lag does not bias alignment.
  // On HRP-5P, Lhand_Link0_Plan2 already carries fs.X_p_f() rel. Larm_Link6 (and rotates with LHDY).
  s.X_W_head = realRobot().frame(params_.hammer_head_frame).position();
  if(realRobot().hasForceSensor("LeftHandForceSensor"))
  {
    const auto & fs = realRobot().forceSensor("LeftHandForceSensor");
    if(fs.parentBody() == "Larm_Link6" && realRobot().hasBody("Lhand_Link0_Plan2"))
    {
      s.X_W_lh_sensor = realRobot().bodyPosW("Lhand_Link0_Plan2");
    }
    else
    {
      s.X_W_lh_sensor = fs.X_p_f() * realRobot().bodyPosW(fs.parentBody());
    }
  }

  if(robots().hasRobot(params_.nail_robot_name) && robot(params_.nail_robot_name).hasFrame(params_.nail_frame))
  {
    s.X_W_nail_sensor = robot(params_.nail_robot_name).frame(params_.nail_frame).position();
  }
  else
  {
    s.X_W_nail_sensor = sva::PTransformd(params_.trajectory.nail_target_position);
  }

  wrench_analyzer_.push(s);
}

void HammeringTask_Torque::init_lh_downstream_bodies()
{
  lh_downstream_bodies_.clear();
  if(!robot().hasForceSensor("LeftHandForceSensor"))
  {
    return;
  }
  const auto & mb = robot().mb();
  std::string root_body = robot().forceSensor("LeftHandForceSensor").parentBody();
  // On HRP-5P, LeftHandForceSensor parentBody is Larm_Link6, while the actual sensor & downstream
  // mass sit on Lhand_Link0_Plan2 (child of Larm_Link6 across LHDY).
  if(root_body == "Larm_Link6" && robot().hasBody("Lhand_Link0_Plan2"))
  {
    root_body = "Lhand_Link0_Plan2";
  }
  if(!robot().hasBody(root_body))
  {
    return;
  }
  const int root_idx = static_cast<int>(robot().bodyIndexByName(root_body));
  for(int b = 0; b < mb.nrBodies(); ++b)
  {
    int cur = b;
    while(cur != -1)
    {
      if(cur == root_idx)
      {
        lh_downstream_bodies_.push_back(b);
        break;
      }
      cur = mb.predecessor(cur);
    }
  }
  mc_rtc::log::info("[HammeringTask_Torque] LH inertia compensation tracking {} downstream bodies from '{}'.",
                    lh_downstream_bodies_.size(), root_body);
}

void HammeringTask_Torque::update_lh_compensated_wrench()
{
  if(!realRobot().hasForceSensor("LeftHandForceSensor"))
  {
    lh_wrench_raw_ = sva::ForceVecd::Zero();
    lh_wrench_no_grav_ = sva::ForceVecd::Zero();
    lh_inertial_wrench_ = sva::ForceVecd::Zero();
    lh_wrench_comp_ = sva::ForceVecd::Zero();
    lh_wrench_world_on_nail_ = sva::ForceVecd::Zero();
    return;
  }

  const auto & fs = realRobot().forceSensor("LeftHandForceSensor");
  lh_wrench_raw_ = fs.wrench();
  lh_wrench_no_grav_ = lh_wrench_raw_;

  // Unified O(1) Newton-Euler dynamic wrench (gravity + inertia) over all bodies downstream
  // of LeftHandForceSensor:
  //   a_eff_b = a_b - R_bW * g_W  (g_W = [0, 0, -9.81])
  //   w_dyn_b = I_b * a_eff_b + v_b x* (I_b * v_b)
  // In mc_rtc / mc_mujoco convention: w_sensor = w_ext - w_dyn  =>  w_ext = w_sensor + w_dyn.
  static const Eigen::Vector3d g_W(0.0, 0.0, -9.81);
  sva::ForceVecd w_grav_S = sva::ForceVecd::Zero();
  sva::ForceVecd w_iner_S = sva::ForceVecd::Zero();
  if(!lh_downstream_bodies_.empty())
  {
    const auto & rob = robot();
    const auto & real_rob = realRobot();
    const auto & mb = rob.mb();
    const auto & mbc = rob.mbc();
    const auto & real_mbc = real_rob.mbc();
    const sva::PTransformd X_W_S =
        (fs.parentBody() == "Larm_Link6" && real_rob.hasBody("Lhand_Link0_Plan2"))
            ? real_rob.bodyPosW("Lhand_Link0_Plan2")
            : (fs.X_p_f() * real_rob.bodyPosW(fs.parentBody()));

    for(int bIdx : lh_downstream_bodies_)
    {
      const auto & inertia = mb.body(bIdx).inertia();
      if(inertia.mass() <= 1e-6) continue;
      const sva::PTransformd & X_W_b = real_mbc.bodyPosW[static_cast<size_t>(bIdx)];
      const sva::PTransformd X_b_S = X_W_S * X_W_b.inv();

      // Gravity term: a_grav_b = -R_bW * g_W
      const sva::MotionVecd a_grav_b(Eigen::Vector3d::Zero(), -(X_W_b.rotation() * g_W));
      w_grav_S += X_b_S.dualMul(inertia * a_grav_b);

      // Inertial term: I_b * a_b + v_b x* (I_b * v_b)
      if(lh_inertia_comp_enabled_)
      {
        const sva::MotionVecd & v_b = mbc.bodyVelB[static_cast<size_t>(bIdx)];
        const sva::MotionVecd & a_b = mbc.bodyAccB[static_cast<size_t>(bIdx)];
        const sva::ForceVecd w_iner_b = inertia * a_b + v_b.crossDual(inertia * v_b);
        w_iner_S += X_b_S.dualMul(w_iner_b);
      }
    }
  }
  lh_wrench_no_grav_ = lh_wrench_raw_ + w_grav_S;
  lh_inertial_wrench_ = w_iner_S;
  lh_wrench_comp_ = lh_wrench_raw_ + w_grav_S + lh_inertial_wrench_ - lh_tare_offset_;

  const auto & real_rob = realRobot();
  const sva::PTransformd X_W_S =
      (fs.parentBody() == "Larm_Link6" && real_rob.hasBody("Lhand_Link0_Plan2"))
          ? real_rob.bodyPosW("Lhand_Link0_Plan2")
          : (fs.X_p_f() * real_rob.bodyPosW(fs.parentBody()));
  // Rotate from sensor frame to world frame and negate so sign matches force ON the nail/Bertec
  // (fx < 0 in -X_world, fy < 0 in -Y_world, fz < 0 in -Z_world).
  const Eigen::Matrix3d R_WS = X_W_S.rotation().transpose();
  lh_wrench_world_on_nail_ =
      sva::ForceVecd(-(R_WS * lh_wrench_comp_.couple()), -(R_WS * lh_wrench_comp_.force()));
}

void HammeringTask_Torque::tare_lh_force_sensor()
{
  lh_tare_offset_ = lh_wrench_no_grav_ + lh_inertial_wrench_;
  lh_wrench_comp_ = sva::ForceVecd::Zero();
  mc_rtc::log::success("[HammeringTask_Torque] Tared LeftHandForceSensor (offset force=[{:.2f}, {:.2f}, {:.2f}] N).",
                       lh_tare_offset_.force().x(), lh_tare_offset_.force().y(), lh_tare_offset_.force().z());
}

Eigen::Matrix3d HammeringTask_Torque::compute_swing_strike_orientation(const Eigen::Vector3d & n_world,
                                                                       Eigen::Vector3d & y_out_world) const
{
  const Eigen::Matrix3d R_curr = robot().frame(params_.hammer_head_frame).position().rotation();
  y_out_world = R_curr.transpose() * secondary_axis_in_hammerhead_frame;
  y_out_world -= y_out_world.dot(n_world) * n_world;
  if(y_out_world.norm() > 1e-3)
  {
    y_out_world.normalize();
  }
  else
  {
    y_out_world = (strike_orientation().transpose() * secondary_axis_in_hammerhead_frame).normalized();
  }
  const Eigen::Vector3d x_down_world = -n_world;
  const Eigen::Vector3d z_side_world = x_down_world.cross(y_out_world).normalized();
  Eigen::Matrix3d rot;
  rot.row(0) = x_down_world.transpose();
  rot.row(1) = y_out_world.transpose();
  rot.row(2) = z_side_world.transpose();
  return rot;
}

double HammeringTask_Torque::compute_orientation_weight(double t_elapsed, double duration) const
{
  const double w_max = std::max(0.0, params_.vector_orientation.weight);
  const double min_ratio = std::clamp(params_.vector_orientation.min_weight_ratio, 0.0, 1.0);
  const double end_frac = std::clamp(params_.vector_orientation.weight_ramp_end_fraction, 1e-3, 1.0);
  const double start_frac = std::min(0.14, 0.5 * end_frac);
  const double frac = t_elapsed / std::max(1e-3, duration);
  const double u = std::clamp((frac - start_frac) / std::max(1e-3, end_frac - start_frac), 0.0, 1.0);
  // Cubic smoothstep: holds min_ratio during early swing, reaches full weight before descent
  const double s = u * u * (3.0 - 2.0 * u);
  return w_max * (min_ratio + (1.0 - min_ratio) * s);
}

double HammeringTask_Torque::compute_vector_orientation_error() const
{
  const Eigen::Matrix3d R = robot().frame(params_.hammer_head_frame).position().rotation();
  const Eigen::Vector3d target_dir = (-nail_normal_vector_world_frame).normalized();
  const Eigen::Vector3d actual_dir = (R.transpose() * normal_vector_to_align_in_hammerhead_frame).normalized();
  return std::acos(std::clamp(target_dir.dot(actual_dir), -1.0, 1.0));
}

void HammeringTask_Torque::init_peak_torque_constraint()
{
  if(peakTorqueConstraint)
  {
    return;
  }

  mc_solver::PeakTorqueConfig pt_config;
  pt_config.gamma = params_.peak_torque.gamma;
  pt_config.limit_multiplier = params_.peak_torque.torque_limit_multiplier;
  pt_config.worker_rate_hz = params_.peak_torque.update_frequency;
  pt_config.c_res = params_.impulse.c_res;
  pt_config.delta_t = params_.impulse.delta_t;

  pt_config.K = params_.peak_torque.K;
  pt_config.B = params_.peak_torque.B;
  pt_config.F_S = params_.peak_torque.F_S;
  pt_config.F_C = params_.peak_torque.F_C;
  pt_config.v_S = params_.peak_torque.v_S;
  pt_config.D = params_.peak_torque.D;

  for(const auto & [jname, jf] : params_.peak_torque.joint_friction)
  {
    mc_solver::JointFrictionConfig jfc;
    jfc.K = jf.K;
    jfc.B = jf.B;
    jfc.F_S = jf.F_S;
    jfc.F_C = jf.F_C;
    jfc.v_S = jf.v_S;
    jfc.D = jf.D;
    pt_config.joint_friction[jname] = jfc;
  }

  const auto & mb = robot().mb();
  int startParam = robot().tvmRobot().qFloatingBase() ? robot().tvmRobot().qFloatingBase()->space().tSize() : 0;
  int actDofs = mb.nrDof() - startParam;
  pt_config.rotor_inertias = Eigen::VectorXd::Constant(actDofs, 0.05);

  int matched_friction_joints = 0;
  int total_actuated_joints = 0;
  std::vector<std::string> missing_friction_joints;

  for(size_t jIdx = 0; jIdx < mb.joints().size(); ++jIdx)
  {
    int dofPos = mb.jointPosInDof(static_cast<int>(jIdx));
    int actDof = dofPos - startParam;
    const auto & j = mb.joint(static_cast<int>(jIdx));
    if(actDof >= 0 && j.dof() > 0)
    {
      total_actuated_joints++;
      if(pt_config.joint_friction.count(j.name()))
      {
        matched_friction_joints++;
      }
      else
      {
        missing_friction_joints.push_back(j.name());
      }

      double Ir = j.rotorInertia();
      double kr = j.gearRatio();
      double J_refl = (kr > 0.0) ? (Ir * kr * kr) : Ir;
      for(int d = 0; d < j.dof(); ++d)
      {
        if(actDof + d < actDofs)
        {
          pt_config.rotor_inertias(actDof + d) = (J_refl > 0.0) ? J_refl : 0.05;
        }
      }
    }
  }

  if(missing_friction_joints.empty() && total_actuated_joints > 0)
  {
    auto fmt_jf = [&](const std::string & jn) -> std::string {
      if(!pt_config.joint_friction.count(jn)) return jn + "=N/A";
      const auto & p = pt_config.joint_friction.at(jn);
      return fmt::format("{}(K={:.0f},F_S={:.1f},D={:.1f})", jn, p.K, p.F_S, p.D);
    };
    mc_rtc::log::success(
        "[HammeringTask_Torque] Verified HRP-5P per-joint CBF friction model: {}/{} actuated joints matched "
        "[{}, {}, {}, {}].",
        matched_friction_joints, total_actuated_joints,
        fmt_jf("LSP"), fmt_jf("LEP"), fmt_jf("LWRP"), fmt_jf("LHDY"));
  }
  else
  {
    mc_rtc::log::error(
        "[HammeringTask_Torque] Per-joint CBF friction coverage INCOMPLETE: {}/{} joints matched ({} fell back to defaults).",
        matched_friction_joints, total_actuated_joints, missing_friction_joints.size());
  }

  const auto & impact_limits = params_.peak_torque.impact_limits;
  if(!impact_limits.empty())
  {
    pt_config.custom_torque_limits = Eigen::VectorXd::Zero(actDofs);
    for(size_t jIdx = 0; jIdx < mb.joints().size(); ++jIdx)
    {
      int dofPos = mb.jointPosInDof(static_cast<int>(jIdx));
      int actDof = dofPos - startParam;
      const auto & j = mb.joint(static_cast<int>(jIdx));
      if(actDof >= 0 && j.dof() > 0)
      {
        double limit_val = impact_limits.count(j.name()) ? impact_limits.at(j.name()) : 100.0;
        for(int d = 0; d < j.dof(); ++d)
        {
          if(actDof + d < actDofs)
          {
            pt_config.custom_torque_limits(actDof + d) = limit_val;
          }
        }
      }
    }
    mc_rtc::log::info(
        "[HammeringTask_Torque] Loaded {} impact torque limits (LHDY: {} Nm, LWRP: {} Nm, LWRR: {} Nm, LEP: {} Nm).",
        impact_limits.size(),
        impact_limits.count("LHDY") ? impact_limits.at("LHDY") : 0.0,
        impact_limits.count("LWRP") ? impact_limits.at("LWRP") : 0.0,
        impact_limits.count("LWRR") ? impact_limits.at("LWRR") : 0.0,
        impact_limits.count("LEP") ? impact_limits.at("LEP") : 0.0);
  }

  peakTorqueConstraint = std::make_unique<mc_solver::PeakTorqueConstraint>(
      robot(),
      params_.hammer_head_frame,
      nail_normal_vector_world_frame,
      pt_config);
  // Keep resident in TVM solver from startup with worker sleeping (0% CPU) until downswing enables it
  peakTorqueConstraint->setEnabled(false);
  if(rt_cpu_ >= 0)
  {
    peakTorqueConstraint->excludeRtCpu(rt_cpu_);
  }
  solver().addConstraintSet(peakTorqueConstraint);
  peak_torque_cbf_active = false;
  mc_rtc::log::info(
      "[HammeringTask_Torque] Resident PeakTorqueConstraint added to TVM solver (disabled until downswing, "
      "gamma={}, limit_mult={}, delta_t={:.3f}s, freq={} Hz).",
      params_.peak_torque.gamma,
      params_.peak_torque.torque_limit_multiplier,
      params_.impulse.delta_t,
      params_.peak_torque.update_frequency);
}

Eigen::Vector3d HammeringTask_Torque::clamp_offset_xyz(const Eigen::Vector3d & v, double max_xy, double max_z)
{
  Eigen::Vector3d out = v;
  const double xy_norm = std::hypot(out.x(), out.y());
  if(xy_norm > max_xy && xy_norm > 1e-9)
  {
    const double scale = max_xy / xy_norm;
    out.x() *= scale;
    out.y() *= scale;
  }
  out.z() = std::clamp(out.z(), -max_z, max_z);
  return out;
}

void HammeringTask_Torque::reset_outer_loop_offset(bool active)
{
  outer_offset_active_ = active && params_.outer_offset.enable;
  outer_offset_.setZero();
  outer_offset_integral_.setZero();
  outer_offset_e_filt_.setZero();
}

void HammeringTask_Torque::freeze_outer_loop_offset()
{
  if(outer_offset_active_)
  {
    outer_offset_active_ = false;
    mc_rtc::log::info("[OuterOffset] Frozen pre-impact at [{:+.1f}, {:+.1f}, {:+.1f}] mm",
                      outer_offset_.x() * 1e3, outer_offset_.y() * 1e3, outer_offset_.z() * 1e3);
  }
}

const Eigen::Vector3d & HammeringTask_Torque::update_outer_loop_offset(const Eigen::Vector3d & x_nom, double dt)
{
  const auto & p = params_.outer_offset;
  if(!p.enable)
  {
    outer_offset_active_ = false;
    outer_offset_.setZero();
    outer_offset_integral_.setZero();
    outer_offset_e_filt_.setZero();
    return outer_offset_;
  }
  if(!outer_offset_active_)
  {
    // Frozen pre-impact: hold last offset constant (zero windup, zero step)
    return outer_offset_;
  }

  // 1. True nominal tracking error e_raw = x_nom - x_real (NOT positive-feedback x_cmd - x_real)
  Eigen::Vector3d e_raw = x_nom - hammer_tip_actual_position_vector_realrobot;
  if(p.xy_only)
  {
    e_raw.z() = 0.0;
  }

  // 2. Low-pass filter error BEFORE PI feedback so encoder/observer noise (> ~1-2 Hz) is attenuated
  const double tau = std::max(1e-3, p.filter_tau);
  const double alpha = dt / (tau + dt);
  outer_offset_e_filt_ += alpha * (e_raw - outer_offset_e_filt_);
  if(p.xy_only)
  {
    outer_offset_e_filt_.z() = 0.0;
  }

  // 3. Slow anti-windup integral on filtered error
  const double max_z = p.xy_only ? 0.0 : p.max_offset_z;
  const double int_ratio = std::clamp(p.max_integral_ratio, 0.0, 1.0);
  if(p.ki > 0.0)
  {
    outer_offset_integral_ = clamp_offset_xyz(
        outer_offset_integral_ + p.ki * outer_offset_e_filt_ * dt,
        int_ratio * p.max_offset_xy,
        int_ratio * max_z);
  }
  else
  {
    outer_offset_integral_.setZero();
  }

  // 4. Desired clamped PI offset + slew-rate limiter for smooth, jerk-free target evolution
  const Eigen::Vector3d target_off = clamp_offset_xyz(
      p.kp * outer_offset_e_filt_ + outer_offset_integral_,
      p.max_offset_xy,
      max_z);
  const double max_step = std::max(1e-4, p.max_rate) * dt;
  const Eigen::Vector3d delta = target_off - outer_offset_;
  const double delta_norm = delta.norm();
  if(delta_norm > max_step && delta_norm > 1e-12)
  {
    outer_offset_ += delta * (max_step / delta_norm);
  }
  else
  {
    outer_offset_ = target_off;
  }
  if(p.xy_only)
  {
    outer_offset_.z() = 0.0;
  }
  return outer_offset_;
}

#include "HammeringTask_Torque.h"
#include <RBDyn/MultiBodyConfig.h>
#include <RBDyn/Jacobian.h>
#include <mc_solver/DynamicsConstraint.h>
#include <mc_rtc/ConfigurationHelpers.h>
#include <fmt/format.h>
#include <cmath>
#include <algorithm>
#include <filesystem>
#include <ctime>

HammeringTask_Torque::HammeringTask_Torque(mc_rbdyn::RobotModulePtr rm, double dt, const mc_rtc::Configuration & config)
: mc_control::fsm::Controller(rm, dt, config, Backend::TVM)
{
  config_.load(config);
  load_parameters();

  datastore().make<std::string>("ControlMode", params_.control_mode);
  if(!datastore().has("TorqueMode"))
  {
    datastore().make<std::string>("TorqueMode", "Custom");
  }
  if(!datastore().has("getPostureTask"))
  {
    datastore().make_call(
        "getPostureTask",
        [this]() -> mc_tasks::PostureTaskPtr { return getPostureTask(robot().name()); });
  }
  datastore().make<std::string>("Coriolis", "Yes"); 

  datastore().make_call(
      "KinematicAnchorFrame::" + robot().name(),
      [](const mc_rbdyn::Robot & r) -> std::pair<sva::PTransformd, Eigen::Vector3d> {
        return {r.posW(), Eigen::Vector3d::Zero()};
      });

  nail_rot = robot(params_.nail_robot_name).frame(params_.nail_frame).position().rotation();
  nail_normal_vector_world_frame = (nail_rot.transpose() * normal_vector_nail_frame).normalized();
  retract_impact_point = robot(params_.nail_robot_name).frame(params_.nail_frame).position().translation();

  // Dynamics constraint - ensure QP natively enforces physical robot torque limits [tl <= tau <= tu]
  dynamicsConstraint = std::make_unique<mc_solver::DynamicsConstraint>(
      robots(), robot().robotIndex(), solver().dt(),
      params_.impulse.damping, params_.impulse.velocity_percentage, false, true);
  solver().addConstraintSet(dynamicsConstraint);

  mc_rtc::log::info("[HammeringTask_Torque] Nail normal vector in world frame: {}", nail_normal_vector_world_frame.transpose());

  apply_parameters();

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

  comparisonRobots_ = mc_rbdyn::loadRobot(robot().module());

  sim_friction_torques_.assign(robot().refJointOrder().size(), 0.0);
  joint_friction_torques_.assign(robot().refJointOrder().size(), 0.0);

  if(robot().hasJoint(params_.plot_joint))
  {
    selected_plot_joint_ = params_.plot_joint;
  }
  else if(!robot().refJointOrder().empty())
  {
    selected_plot_joint_ = robot().refJointOrder().front();
  }

  mass_maximization_active_joints = robot().refJointOrder();

  add_logs();
  addToGUI();
  mc_rtc::log::success("HammeringTask_Torque initialized for Kinova arm in torque control.");
}

HammeringTask_Torque::~HammeringTask_Torque()
{
  executor_.teardown(*this);
}

bool HammeringTask_Torque::run()
{
  comparisonRobots_->robot().mbc().q = realRobot().mbc().q;

  comparisonRobots_->robot().posW(robot().posW());
  if(robot().mb().joint(0).type() == rbd::Joint::Type::Free)
  {
    comparisonRobots_->robot().velW(robot().velW());
    comparisonRobots_->robot().accW(robot().accW());
  }

  comparisonRobots_->robot().forwardKinematics();
  comparisonRobots_->robot().forwardVelocity();
  comparisonRobots_->robot().forwardAcceleration();
  robot().forwardKinematics();
  robot().forwardVelocity();
  robot().forwardAcceleration();

  hammer_tip_actual_position_vector_realrobot = comparisonRobots_->robot().frame(params_.hammer_head_frame).position().translation();
  hammer_tip_actual_position_vector = robot().frame(params_.hammer_head_frame).position().translation();
  hammer_tip_actual_velocity_vector = robot().frame(params_.hammer_head_frame).velocity().linear();

  hammer_tip_position_observer_error = hammer_tip_actual_position_vector - hammer_tip_actual_position_vector_realrobot;

  // Jacobians for hammer head
  rbd::Jacobian jac(robot().mb(), params_.hammer_head_frame);
  Eigen::MatrixXd world_frame_jacobian = jac.jacobian(robot().mb(), robot().mbc());

  Eigen::MatrixXd full_world_frame_jacobian(6, robot().mb().nrDof());
  Eigen::MatrixXd & J_ = full_world_frame_jacobian;
  jac.fullJacobian(robot().mb(), world_frame_jacobian, J_);

  const auto & world_frame_jacobian_dot = jac.jacobianDot(robot().mb(), robot().mbc());
  Eigen::MatrixXd full_world_frame_jacobian_dot(6, robot().mb().nrDof());
  jac.fullJacobian(robot().mb(), world_frame_jacobian_dot, full_world_frame_jacobian_dot);
  Eigen::MatrixXd & J_d = full_world_frame_jacobian_dot;

  // Sensor frame jacobian (only if force sensor is present)
  Eigen::MatrixXd J_Larm_sensor_ = Eigen::MatrixXd::Zero(6, robot().mb().nrDof());
  std::string sensor_body = "";
  if(robot().hasForceSensor("LeftHandForceSensor"))
  {
    sensor_body = robot().forceSensor("LeftHandForceSensor").parent();
  }
  else if(robot().hasForceSensor("EEForceSensor"))
  {
    sensor_body = robot().forceSensor("EEForceSensor").parent();
  }

  if(!sensor_body.empty() && robot().hasBody(sensor_body))
  {
    rbd::Jacobian jac_sensor(robot().mb(), sensor_body);
    Eigen::MatrixXd world_frame_jacobian_Larm_sensor = jac_sensor.jacobian(robot().mb(), robot().mbc());
    jac_sensor.fullJacobian(robot().mb(), world_frame_jacobian_Larm_sensor, J_Larm_sensor_);
  }

  Eigen::Matrix3d P_n_sub = (nail_normal_vector_world_frame * nail_normal_vector_world_frame.transpose()).normalized();
  Eigen::MatrixXd linear_jacobian = J_.bottomRows(3);

  P_n = Eigen::Matrix<double, 6, 6>::Zero();
  P_n.block<3, 3>(3, 3) = P_n_sub;
  qd_filter_.update(tvm::dot(robot().tvmRobot().q(), 1)->value());
  const Eigen::VectorXd & q_d = qd_filter_.eval();
  Eigen::VectorXd q_dd = tvm::dot(robot().tvmRobot().q(), 2)->value();

  auto current_vel = robot().encoderVelocities();
  qdm = Eigen::VectorXd::Zero(robot().mb().nrDof());
  for(size_t i = 0; i < robot().refJointOrder().size() && i < current_vel.size(); ++i)
  {
    const auto & jname = robot().refJointOrder()[i];
    if(robot().hasJoint(jname))
    {
      auto jIndex = robot().jointIndexByName(jname);
      int dofIndex = robot().mb().jointPosInDof(jIndex);
      if(dofIndex >= 0 && dofIndex < robot().mb().nrDof())
      {
        qdm(dofIndex) = current_vel[i];
      }
    }
  }

  qdm_filter_.update(qdm);
  const Eigen::VectorXd & qdm_filtered = qdm_filter_.eval();

  effective_mass = compute_effective_mass_with_mbc(robot().mbc(), *this, nail_normal_vector_world_frame);
  effective_mass_d = compute_effective_mass_d_with_mbc(robot().mbc(), *this, nail_normal_vector_world_frame, effective_mass);
  double dt_param = params_.impulse.delta_t > 0.0 ? params_.impulse.delta_t : 0.001;
  double c_res_param = params_.impulse.c_res;

  tau_imp_true_speed = (-1.0f * (c_res_param + 1.0) / dt_param) * J_.transpose() * effective_mass * P_n * J_ * qdm_filtered;

  if(robot().hasForceSensor("LeftHandForceSensor"))
  {
    Eigen::Matrix3d R = Eigen::AngleAxisd(-M_PI / 4.0, Eigen::Vector3d::UnitX()).toRotationMatrix();
    tau_imp_true_force = J_Larm_sensor_.transpose() * P_n_sub * (R * robot().forceSensor("LeftHandForceSensor").force());
  }
  else if(robot().hasForceSensor("EEForceSensor"))
  {
    tau_imp_true_force = J_Larm_sensor_.transpose() * P_n_sub * robot().forceSensor("EEForceSensor").force();
  }
  else
  {
    tau_imp_true_force.setZero();
  }

  const Eigen::VectorXd & q_d_arm = q_d;
  const Eigen::VectorXd & q_dd_arm = q_dd;

  tau_imp = (-1.0f * (c_res_param + 1.0) / dt_param) * J_.transpose() * effective_mass * P_n * J_ * q_d_arm;
  tau_imp_act = (-1.0f * (c_res_param + 1.0) / dt_param) * J_.transpose() * effective_mass * P_n * J_ * qdm_filtered;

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

  if(ee_jog_enabled_ && ee_jog_task_)
  {
    ee_jog_task_->target(ee_jog_target_pose_);
  }

  qd_previous = qdm_filtered;
  total_time_elapsed += solver().dt();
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

  bool ret = mc_control::fsm::Controller::run(mc_solver::FeedbackType::ClosedLoopIntegrateReal);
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

  // 2. Smooth feedforward friction model & compensation:
  // tau_fric = tau_c * tanh(vel / v_th) + f_v * vel
  for(size_t i = 0; i < robot().refJointOrder().size(); ++i)
  {
    const auto & jname = robot().refJointOrder()[i];
    if(!robot().hasJoint(jname)) continue;
    auto jIndex = robot().jointIndexByName(jname);
    if(robot().mbc().jointTorque.size() <= jIndex || robot().mbc().jointTorque[jIndex].empty()) continue;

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

    double tau_c = (i < params_.friction.coulomb.size()) ? params_.friction.coulomb[i] : 2.8;
    double f_v = (i < params_.friction.viscous.size()) ? params_.friction.viscous[i] : 2.416;
    double v_th = (i < params_.friction.velocity_threshold.size()) ? params_.friction.velocity_threshold[i] : 0.0349;
    v_th = std::max(1e-4, v_th);

    double tau_coulomb = tau_c * std::tanh(vel / v_th);
    double tau_viscous = f_v * vel;
    double Tf = tau_coulomb + tau_viscous;

    if(i < joint_friction_torques_.size())
    {
      joint_friction_torques_[i] = Tf;
    }

    // During bounce phase, friction compensation is forced OFF so it doesn't pollute the impulse response
    if(enable_friction_compensation_ && !in_bounce_phase_)
    {
      double tau_cmd = robot().mbc().jointTorque[jIndex][0] + Tf;
      // Clamp to robot joint torque limits so feedforward friction cannot push beyond bounds
      auto dof = robot().mb().jointPosInDof(static_cast<int>(jIndex));
      if(robot().tvmRobot().limits().tl.size() > dof && robot().tvmRobot().limits().tu.size() > dof)
      {
        tau_cmd = std::clamp(tau_cmd, robot().tvmRobot().limits().tl(dof), robot().tvmRobot().limits().tu(dof));
      }
      robot().mbc().jointTorque[jIndex][0] = tau_cmd;
    }

    // Toggle gravity compensation during bounce: if disabled, zero out motor torques completely
    if(in_bounce_phase_ && !enable_gravity_comp_bounce_)
    {
      robot().mbc().jointTorque[jIndex][0] = 0.0;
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
  force_felt = false;
  impact_detected = false;
  bspline_active_ = false;
  params_.impulse.activation_height = 0.0;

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

  if(ee_jog_enabled_)
  {
    enable_ee_jog(false);
  }
  ee_jog_target_pose_ = robot().frame(params_.hammer_head_frame).position();

  comparisonRobots_ = mc_rbdyn::loadRobot(robot().module());
  mc_control::fsm::Controller::reset(reset_data);
  apply_parameters();

  auto postureTask = getPostureTask(robot().name());
  if(postureTask)
  {
    postureTask->target(robot().module().stance());
    stance_posture_ = postureTask->posture();
  }

  joint_friction_torques_.assign(robot().refJointOrder().size(), 0.0);
  sim_friction_torques_.assign(robot().refJointOrder().size(), 0.0);

  mc_rtc::log::info("[HammeringTask_Torque] Controller reset complete.");
}

void HammeringTask_Torque::enable_ee_jog(bool enable)
{
  if(enable == ee_jog_enabled_) return;

  if(enable)
  {
    ee_jog_target_pose_ = robot().frame(params_.hammer_head_frame).position();
    ee_jog_task_ = std::make_shared<mc_tasks::TransformTask>(
        robot().frame(params_.hammer_head_frame), ee_jog_stiffness_, ee_jog_weight_);
    ee_jog_task_->damping(ee_jog_damping_);
    ee_jog_task_->target(ee_jog_target_pose_);
    solver().addTask(ee_jog_task_);

    auto posture = getPostureTask(robot().name());
    if(posture)
    {
      posture->posture(robot().mbc().q);
      posture->stiffness(1.0);
      posture->weight(1.0);
      posture->damping(2.0);
    }
    ee_jog_enabled_ = true;
    mc_rtc::log::info("[HammeringTask_Torque] 6-DOF End-Effector Jogging ENABLED at pos=[{:.4f}, {:.4f}, {:.4f}]",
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
    auto posture = getPostureTask(robot().name());
    if(posture)
    {
      posture->posture(robot().mbc().q);
      posture->weight(params_.posture.base_weight);
      posture->stiffness(params_.posture.base_stiffness);
      posture->damping(params_.posture.base_damping);
    }
    ee_jog_enabled_ = false;
    mc_rtc::log::info("[HammeringTask_Torque] 6-DOF End-Effector Jogging DISABLED. Posture held at current pose.");
  }
}

int HammeringTask_Torque::get_dof(const std::string & jname) const
{
  if(robot().hasJoint(jname))
  {
    auto jIndex = robot().jointIndexByName(jname);
    return robot().mb().jointPosInDof(jIndex);
  }
  return 0;
}

double HammeringTask_Torque::compute_effective_mass_with_mbc(
  rbd::MultiBodyConfig mbc, 
  mc_control::fsm::Controller & ctl_, 
  const Eigen::Vector3d & normal_vector)
{
  HammeringTask_Torque & ctl = static_cast<HammeringTask_Torque &>(ctl_);
  rbd::Jacobian jac(ctl.robot().mb(), ctl.params_.hammer_head_frame);
  const auto & world_frame_jacobian = jac.jacobian(ctl.robot().mb(), mbc);
  Eigen::MatrixXd full_world_frame_jacobian(6, ctl.robot().mb().nrDof());
  jac.fullJacobian(ctl.robot().mb(), world_frame_jacobian, full_world_frame_jacobian);
  Eigen::MatrixXd linear_jacobian = full_world_frame_jacobian.bottomRows(3);

  rbd::ForwardDynamics fd(ctl.robot().mb());
  fd.computeH(ctl.robot().mb(), mbc);
  Eigen::MatrixXd M = fd.H();
  Eigen::MatrixXd Mi = M.inverse();

  return 1.0 / (normal_vector.transpose() * linear_jacobian * Mi * linear_jacobian.transpose() * normal_vector);
}

double HammeringTask_Torque::compute_effective_mass_d_with_mbc(
  rbd::MultiBodyConfig mbc, 
  mc_control::fsm::Controller & ctl_, 
  const Eigen::Vector3d & normal_vector,
  double eff_mass)
{
  HammeringTask_Torque & ctl = static_cast<HammeringTask_Torque &>(ctl_);
  rbd::Jacobian jac(ctl.robot().mb(), ctl.params_.hammer_head_frame);
  const auto & world_frame_jacobian = jac.jacobian(ctl.robot().mb(), mbc);
  Eigen::MatrixXd full_world_frame_jacobian(6, ctl.robot().mb().nrDof());
  jac.fullJacobian(ctl.robot().mb(), world_frame_jacobian, full_world_frame_jacobian);
  Eigen::MatrixXd linear_jacobian = full_world_frame_jacobian.bottomRows(3);

  const auto & world_frame_jacobian_dot = jac.jacobianDot(ctl.robot().mb(), mbc);
  Eigen::MatrixXd full_world_frame_jacobian_dot(6, ctl.robot().mb().nrDof());
  jac.fullJacobian(ctl.robot().mb(), world_frame_jacobian_dot, full_world_frame_jacobian_dot);
  Eigen::MatrixXd linear_jacobiand = full_world_frame_jacobian_dot.bottomRows(3);

  rbd::ForwardDynamics fd(ctl.robot().mb());
  fd.computeH(ctl.robot().mb(), mbc);
  Eigen::MatrixXd M = fd.H();
  Eigen::MatrixXd Mi = M.inverse();

  rbd::Coriolis coriolis(ctl.robot().mb());
  Eigen::MatrixXd C = coriolis.coriolis(ctl.robot().mb(), mbc);
  Eigen::MatrixXd M_d = C + C.transpose();

  return -1.0 * static_cast<double>(normal_vector.transpose() * (
      linear_jacobiand * Mi * linear_jacobian.transpose() -
      linear_jacobian * Mi * M_d * Mi * linear_jacobian.transpose() +
      linear_jacobian * Mi * linear_jacobiand.transpose()) * normal_vector) * eff_mass * eff_mass;
}

void HammeringTask_Torque::export_impact_prediction_data(const std::string & custom_path)
{
  std::string file_path = custom_path;
  if(file_path.empty())
  {
    std::string log_bin_path = logger().path();
    if(!log_bin_path.empty())
    {
      std::filesystem::path bin_p(log_bin_path);
      file_path = (bin_p.parent_path() / fmt::format("{}_hit_{}.json", bin_p.stem().string(), number_of_hits)).string();
    }
    else
    {
      std::string ctl_name = name_.empty() ? "HammeringTask_Torque" : name_;
      std::string latest_symlink = fmt::format("/tmp/mc-control-{}-latest.bin", ctl_name);
      std::error_code ec;
      if(std::filesystem::is_symlink(latest_symlink))
      {
        std::filesystem::path target = std::filesystem::read_symlink(latest_symlink, ec);
        if(!ec)
        {
          file_path = fmt::format("/tmp/{}_hit_{}.json", target.stem().string(), number_of_hits);
        }
      }
      if(file_path.empty())
      {
        auto t = std::time(nullptr);
        auto tm = std::localtime(&t);
        char time_buf[64];
        std::strftime(time_buf, sizeof(time_buf), "%Y-%m-%d-%H-%M-%S", tm);
        file_path = fmt::format("/tmp/mc-control-{}-{}_hit_{}.json", ctl_name, time_buf, number_of_hits);
      }
    }
  }

  mc_rtc::log::info("[HammeringTask_Torque] Exporting impact data for offline Task 1 model to: {}", file_path);

  const auto & rob = robot();
  const auto & mbc = rob.mbc();
  const auto & mb = rob.mb();
  const Eigen::Index N = mb.nrDof();
  const int fbDofs = mb.joint(0).dof();
  const Eigen::Index n = N - fbDofs;

  // 1. Robot rigid-body mass matrix M_robot (N x N)
  rbd::ForwardDynamics fd(mb);
  fd.computeH(mb, mbc);
  Eigen::MatrixXd M_robot = fd.H();

  // 2. Supporting floor contact Jacobian J_c for feet
  std::vector<std::string> contact_surfaces;
  if(fbDofs > 0)
  {
    contact_surfaces = {"LeftFoot", "RightFoot"};
  }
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

  if(fbDofs == 6)
  {
    const auto & b_vel = mbc.bodyVelW[0];
    v_pre.segment<3>(0) = b_vel.angular();
    v_pre.segment<3>(3) = b_vel.linear();
  }

  for(int jIdx = (fbDofs > 0 ? 1 : 0); jIdx < mb.nrJoints(); ++jIdx)
  {
    const auto & j = mb.joint(jIdx);
    for(int d = 0; d < j.dof(); ++d)
    {
      int fullDof = mb.jointPosInDof(jIdx) + d;
      int dofIdx = fullDof - fbDofs;
      if(dofIdx >= 0 && dofIdx < n)
      {
        actuated_joint_names[dofIdx] = (j.dof() == 1) ? j.name() : (j.name() + "_" + std::to_string(d));

        // Reflected rotor inertia J_m = Ir * kr^2 (armature)
        double Ir = j.rotorInertia();
        double kr = j.gearRatio();
        double J_refl = (kr > 0.0) ? (Ir * kr * kr) : Ir;
        J_m(dofIdx) = (J_refl > 0.0) ? J_refl : 0.05; // default fallback if unpopulated in URDF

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

  // Bilateral constrained collision impulse with reflected rotor inertia M0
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

  double hand_force = rob.hasForceSensor("LeftHandForceSensor") ?
      rob.forceSensor("LeftHandForceSensor").force().norm() : (
      rob.hasForceSensor("EEForceSensor") ? rob.forceSensor("EEForceSensor").force().norm() : 0.0);
  data.add("hand_force", hand_force);
  data.add("hammer_head_pos", rob.frame(params_.hammer_head_frame).position().translation());
  data.add("floating_base_pos", rob.posW().translation());
  Eigen::Quaterniond q_base(rob.posW().rotation().transpose());
  data.add("floating_base_quat", std::vector<double>{q_base.w(), q_base.x(), q_base.y(), q_base.z()});

  data.save(file_path);
  mc_rtc::log::success("[HammeringTask_Torque] Successfully saved impact prediction inputs to {}", file_path);

  // Maintain /tmp/impact_prediction_data.json convenience symlink/copy for scripts
  std::error_code ec;
  std::string latest_json = "/tmp/impact_prediction_data.json";
  if(std::filesystem::is_symlink(latest_json) || std::filesystem::exists(latest_json))
  {
    std::filesystem::remove(latest_json, ec);
  }
  std::filesystem::create_symlink(file_path, latest_json, ec);
  if(ec)
  {
    data.save(latest_json);
  }
}

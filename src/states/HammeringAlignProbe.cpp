#include "HammeringAlignProbe.h"
#include "../HammeringTask_Torque.h"
#include <mc_rtc/logging.h>
#include <mc_rtc/gui/Trajectory.h>
#include <algorithm>
#include <cmath>

void HammeringAlignProbe::configure(const mc_rtc::Configuration &)
{
}

void HammeringAlignProbe::start(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HammeringTask_Torque &>(ctl_);
  stop_ = false;
  downswing_detected_ = false;
  lh_ema_initialized_ = false;
  lh_ema_force_.setZero();
  total_time_elapsed_ = 0.0;
  ctl.impact_detected = false;
  ctl.swing_exit_reason_ = "probing";
  ctl.set_sag_compensation_active(true);
  ctl.wrench_analyzer_.reset();

  if(ctl.ee_jog_enabled_)
  {
    ctl.enable_ee_jog(false);
  }

  ctl.gui()->addElement({}, mc_rtc::gui::Button(ctl.params_.stop_hammering_button_name, [this, &ctl]() {
    stop_ = true;
    ctl.sequence_stop_requested_ = true;
  }));

  const Eigen::Vector3d probe_vel_nail(0.0, 0.0, ctl.params_.alignment.probe_final_velocity_z);
  curve_constraints_.init_vel = Eigen::Vector3d::Zero();
  curve_constraints_.end_vel = ctl.nail_rot.transpose() * probe_vel_nail;

  nail_point_ = ctl.params_.trajectory.nail_target_position;
  Eigen::Vector3d current_pos = ctl.robot().frame(ctl.params_.hammer_head_frame).position().translation();
  const Eigen::Vector3d n_world = ctl.nail_normal_vector_world_frame.normalized();

  // Always use 2-waypoint vertical approach for probe taps so v_xy ~ 0 before contact
  const double h_app = std::max(0.03, ctl.params_.trajectory.approach_waypoint_height);
  approach_waypoint_ = nail_point_ + n_world * h_app;
  Eigen::Vector3d p_apex = (current_pos + approach_waypoint_) / 2.0 + n_world * ctl.params_.trajectory.waypoint_height;
  const double h_ref = std::max(current_pos.dot(n_world), approach_waypoint_.dot(n_world));
  if(p_apex.dot(n_world) < h_ref + 1e-3)
  {
    p_apex += n_world * (h_ref + 1e-3 - p_apex.dot(n_world));
  }
  mc_trajectory::BSpline::waypoints_t posWp = {p_apex, approach_waypoint_};

  // Consistent vertical strike orientation
  Eigen::Vector3d y_out_world;
  strike_rot_ = ctl.compute_swing_strike_orientation(n_world, y_out_world);
  ctl.last_swing_strike_orientation_ = strike_rot_;
  ctl.has_last_swing_orientation_ = true;

  // Pure open-loop B-spline plan (never modified by feedback)
  bspline_ = std::make_unique<mc_trajectory::BSpline>(
      ctl.params_.alignment.probe_duration,
      current_pos,
      nail_point_,
      curve_constraints_,
      posWp);
  bspline_->update();
  sampled_trajectory_ = bspline_->sampleTrajectory();
  ctl.gui()->addElement({"Hammering task", "Debug"},
    mc_rtc::gui::Trajectory("BSpline Nominal Trajectory",
      [this]() -> const std::vector<Eigen::Vector3d> & { return sampled_trajectory_; }));

  ctl.reset_dynamic_dob(true);
  ctl.nominal_bspline_pos_ = current_pos;
  ctl.control_target_pos_ = current_pos + ctl.dynamic_comp_offset_;

  // Separate TransformTask QP control input: tracks x_ctrl = x_nom(t) + comp_offset_
  transform_task_ = std::make_shared<mc_tasks::TransformTask>(
      ctl.robot().frame(ctl.params_.hammer_head_frame),
      ctl.params_.trajectory.stiffness,
      ctl.params_.trajectory.weight,
      false,
      false);
  transform_task_->name("HammerProbeTransform");
  transform_task_->setGains(ctl.params_.trajectory.stiffness, ctl.params_.trajectory.damping);
  transform_task_->dimWeight(ctl.params_.trajectory.dimweights);
  transform_task_->target(sva::PTransformd(strike_rot_, ctl.control_target_pos_));
  ctl.solver().addTask(transform_task_);
  ctl.bspline_active_ = true;

  // Relax left-arm posture in nullspace while keeping legs/torso authoritative
  auto posture = ctl.getPostureTask(ctl.robot().name());
  if(posture)
  {
    Eigen::VectorXd dimW = posture->dimWeight();
    dimW.setOnes();
    const auto & robot = ctl.robot();
    auto dofOffset = robot.mb().joint(0).dof();
    double arm_dim_weight = std::max(1e-4, ctl.params_.posture.arm_nullspace_weight);
    std::vector<tasks::qp::JointGains> jgs;
    for(const auto & jname : ctl.left_arm_joints_)
    {
      if(robot.hasJoint(jname))
      {
        auto jIdx = static_cast<int>(robot.jointIndexByName(jname));
        const auto & joint = robot.mb().joint(jIdx);
        if(joint.dof() != 6)
        {
          auto dofIndex = robot.mb().jointPosInDof(jIdx) - dofOffset;
          dimW.segment(dofIndex, joint.dof()).setConstant(arm_dim_weight);
        }
        jgs.emplace_back(jname, ctl.params_.posture.arm_nullspace_stiffness, ctl.params_.posture.arm_nullspace_damping);
      }
    }
    posture->dimWeight(dimW);
    posture->jointGains(ctl.solver(), jgs);
  }

  // Primary & secondary vector orientation tasks (ramp smoothly from low initial weight to full weight)
  const double init_ori_weight = ctl.compute_orientation_weight(0.0, ctl.params_.alignment.probe_duration);
  ctl.vector_orientation_active_weight_ = init_ori_weight;
  vector_orientation_task_ = std::make_shared<mc_tasks::VectorOrientationTask>(
      ctl.robot().frame(ctl.params_.hammer_head_frame),
      ctl.normal_vector_to_align_in_hammerhead_frame);
  vector_orientation_task_->targetVector(-ctl.nail_normal_vector_world_frame);
  vector_orientation_task_->weight(init_ori_weight);
  vector_orientation_task_->stiffness(ctl.params_.vector_orientation.stiffness);
  vector_orientation_task_->damping(ctl.params_.vector_orientation.damping);
  ctl.solver().addTask(vector_orientation_task_);

  secondary_orientation_task_ = std::make_shared<mc_tasks::VectorOrientationTask>(
      ctl.robot().frame(ctl.params_.hammer_head_frame),
      ctl.secondary_axis_in_hammerhead_frame);
  secondary_orientation_task_->name("HammerSecondaryAxisOrientation");
  secondary_orientation_task_->targetVector(y_out_world);
  secondary_orientation_task_->weight(0.5 * init_ori_weight);
  secondary_orientation_task_->stiffness(ctl.params_.vector_orientation.stiffness);
  secondary_orientation_task_->damping(ctl.params_.vector_orientation.damping);
  ctl.solver().addTask(secondary_orientation_task_);

  // Reuse PeakTorqueConstraint if already created
  if(ctl.params_.peak_torque.enable && ctl.peakTorqueConstraint)
  {
    ctl.peakTorqueConstraint->gamma(ctl.params_.peak_torque.gamma);
    ctl.peakTorqueConstraint->limitMultiplier(ctl.params_.peak_torque.torque_limit_multiplier);
    ctl.peakTorqueConstraint->impactNormal(ctl.nail_normal_vector_world_frame);
  }

  mc_rtc::log::info(
      "[HammeringAlignProbe] Tap {}/{}: target=[{:.4f}, {:.4f}, {:.4f}], vz={:.2f} m/s, dur={:.2f} s",
      ctl.alignment_tap_index_ + 1, ctl.params_.alignment.max_probe_taps,
      nail_point_.x(), nail_point_.y(), nail_point_.z(),
      ctl.params_.alignment.probe_final_velocity_z, ctl.params_.alignment.probe_duration);

  // Log the approach waypoint for consistency with HammeringSwing
  ctl.logger().addLogEntry("bspline_approach_waypoint", this, [this]() { return approach_waypoint_; });
}

bool HammeringAlignProbe::run(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HammeringTask_Torque &>(ctl_);
  const double dt = ctl.solver().dt();
  total_time_elapsed_ += dt;

  // Stream wrench sample every tick with monotonic controller time
  ctl.push_alignment_wrench_sample(ctl.total_time_elapsed);

  if(bspline_ && transform_task_)
  {
    const double t_eval = std::clamp(total_time_elapsed_, 0.0, ctl.params_.alignment.probe_duration);
    const double t_remaining = ctl.params_.alignment.probe_duration - total_time_elapsed_;
    if(t_remaining <= ctl.params_.sag_comp.pre_impact_freeze_duration)
    {
      ctl.set_sag_compensation_active(false);
    }

    const auto res = bspline_->splev(t_eval, 2);
    const Eigen::Vector3d & x_nom = res[0];
    const Eigen::Vector3d & v_nom = res[1];
    const Eigen::Vector3d & a_nom = res[2];

    const auto & frame = ctl.robot().frame(ctl.params_.hammer_head_frame);
    const Eigen::Vector3d & dob_offset = ctl.update_dynamic_dob(x_nom, frame.position().translation(), v_nom, dt);

    const Eigen::Vector3d x_ctrl = x_nom + dob_offset;
    transform_task_->target(sva::PTransformd(strike_rot_, x_ctrl));
    // Feedforward DOB velocity (world frame) so the QP target tracks x_nom + dco_dot, not just v_nom
    transform_task_->targetVel(
        sva::MotionVecd(Eigen::Vector3d::Zero(), v_nom + ctl.dynamic_comp_vel()));
    Eigen::Vector6d refAcc = Eigen::Vector6d::Zero();
    refAcc.tail<3>() = frame.position().rotation() * a_nom;
    transform_task_->refAccel(refAcc);

    ctl.nominal_bspline_pos_ = x_nom;
    ctl.control_target_pos_ = x_ctrl;
    ctl.hammer_tip_reference_velocity_vector = v_nom;
    ctl.hammer_tip_reference_position_vector = nail_point_;
  }

  // Smoothly ramp vector orientation weights from low initial weight to full weight before descent
  const double ori_w = ctl.compute_orientation_weight(total_time_elapsed_, ctl.params_.alignment.probe_duration);
  ctl.vector_orientation_active_weight_ = ori_w;
  if(vector_orientation_task_) vector_orientation_task_->weight(ori_w);
  if(secondary_orientation_task_) secondary_orientation_task_->weight(0.5 * ori_w);
  ctl.vector_orientation_error = ctl.compute_vector_orientation_error();

  if(total_time_elapsed_ > 0.1 * ctl.params_.alignment.probe_duration
     && ctl.hammer_tip_reference_velocity_vector.dot(ctl.nail_normal_vector_world_frame) <= 0.0)
  {
    downswing_detected_ = true;
    if(ctl.params_.peak_torque.enable && !ctl.peak_torque_cbf_active && ctl.peakTorqueConstraint)
    {
      ctl.peak_torque_cbf_active = true;
      ctl.solver().addConstraintSet(ctl.peakTorqueConstraint);
    }
  }

  // Low-threshold dual-sensor contact detection using gravity + inertia + tare compensated LH wrench
  // plus a 40 ms EMA baseline to reject any residual calibration/standby offset or smooth swing-arc drift
  const Eigen::Vector3d lh_comp_f = ctl.lh_wrench_comp_.force();
  if(!lh_ema_initialized_)
  {
    lh_ema_force_ = lh_comp_f;
    lh_ema_initialized_ = true;
  }
  const double lh_force = (lh_comp_f - lh_ema_force_).norm();
  const double alpha_ema = dt / (0.040 + dt);
  lh_ema_force_ = (1.0 - alpha_ema) * lh_ema_force_ + alpha_ema * lh_comp_f;

  bool nail_sensor_available = (ctl.bertec_connected_ || ctl.sim_nail_sensor_connected_);
  double nail_force = nail_sensor_available ? ctl.bertec_wrench_.force().norm() : 0.0;

  double dist_to_target = (ctl.hammer_tip_actual_position_vector - nail_point_).norm();
  bool within_zone = (dist_to_target <= ctl.params_.impact.early_exit_max_distance);

  bool lh_contact = downswing_detected_ && within_zone && (lh_force >= ctl.params_.alignment.lh_contact_threshold);
  bool nail_contact = downswing_detected_ && within_zone && nail_sensor_available
                      && (nail_force >= ctl.params_.alignment.bertec_contact_threshold);
  // Position fail-safe on PHYSICAL realRobot() tip so servo lag does not trigger premature exit above the nail
  bool pos_contact = downswing_detected_ && within_zone
                     && (ctl.hammer_tip_actual_position_vector_realrobot.z() <= nail_point_.z() - 0.005);
  bool timeout = (total_time_elapsed_ >= ctl.params_.alignment.probe_duration + 0.5);

  bool user_stop = stop_ || ctl.sequence_stop_requested_;

  if(user_stop)
  {
    ctl.impact_detected = false;
    ctl.swing_exit_reason_ = "UserStopButton";
    mc_rtc::log::info("[HammeringAlignProbe] User stop requested, exiting immediately");
    output("STOP");
    return true;
  }

  if(lh_contact || nail_contact || pos_contact || timeout)
  {
    ctl.pre_impact_tip_vel_xy_ = ctl.hammer_tip_actual_velocity_vector.head<2>();
    ctl.pre_impact_lambda_eff_ = ctl.compute_hammer_lambda_eff(ctl.realRobot().mbc());
    ctl.impact_detected = (lh_contact || nail_contact || pos_contact);
    ctl.swing_exit_reason_ = nail_contact ? "ProbeNailSensor"
                                   : (lh_contact ? "ProbeLeftHandSensor"
                                                 : (pos_contact ? "ProbePositionContact" : "ProbeTimeout"));
    mc_rtc::log::info("[HammeringAlignProbe] Exited via [{}] (LH={:.1f} N, Nail={:.1f} N, t={:.3f} s)",
                      ctl.swing_exit_reason_, lh_force, nail_force, total_time_elapsed_);
    output(timeout ? "TIMEOUT" : "CONTACT");
    return true;
  }

  return false;
}

void HammeringAlignProbe::teardown(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HammeringTask_Torque &>(ctl_);
  ctl.gui()->removeElement({}, ctl.params_.stop_hammering_button_name);
  ctl.gui()->removeElement({"Hammering task", "Debug"}, "BSpline Nominal Trajectory");
  ctl.logger().removeLogEntry("bspline_approach_waypoint");

  ctl.reset_dynamic_dob(false);
  bspline_.reset();
  sampled_trajectory_.clear();

  if(transform_task_)
  {
    ctl.solver().removeTask(transform_task_);
    transform_task_.reset();
  }
  if(vector_orientation_task_)
  {
    ctl.solver().removeTask(vector_orientation_task_);
    vector_orientation_task_.reset();
  }
  if(secondary_orientation_task_)
  {
    ctl.solver().removeTask(secondary_orientation_task_);
    secondary_orientation_task_.reset();
  }
  ctl.bspline_active_ = false;
  ctl.vector_orientation_active_weight_ = 0.0;
  ctl.vector_orientation_error = 0.0;
  ctl.set_sag_compensation_active(false);

  if(ctl.peakTorqueConstraint && ctl.peak_torque_cbf_active)
  {
    ctl.solver().removeConstraintSet(*ctl.peakTorqueConstraint);
  }
  ctl.peak_torque_cbf_active = false;

  auto posture = ctl.getPostureTask(ctl.robot().name());
  if(posture)
  {
    posture->refAccel(Eigen::VectorXd::Zero(ctl.robot().tvmRobot().qJoints()->size()));
    posture->posture(ctl.robot().mbc().q);
    Eigen::VectorXd dimW = posture->dimWeight();
    dimW.setOnes();
    posture->dimWeight(dimW);
  }
}

EXPORT_SINGLE_STATE("HammeringAlignProbe", HammeringAlignProbe)

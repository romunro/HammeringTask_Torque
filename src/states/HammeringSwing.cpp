#include "HammeringSwing.h"
#include "../HammeringTask_Torque.h"
#include <mc_rtc/logging.h>
#include <mc_rtc/gui/Trajectory.h>
#include <mc_rbdyn/PlanarSurface.h>
#include <cmath>
#include <algorithm>

void HammeringSwing::configure(const mc_rtc::Configuration &)
{
}

void HammeringSwing::start(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HammeringTask_Torque &>(ctl_);
  stop_ = false;
  downswing_detected_ = false;
  total_time_elapsed_ = 0.0;
  ctl.impulsive_constraint_flag = false;
  ctl.impact_detected = false;
  ctl.bertec_triggered_last_hit_ = false;
  ctl.swing_exit_reason_ = "running";
  ctl.params_.impulse.activation_height = 0.0;

  peak_lh_force_vec_.setZero();
  peak_lh_force_norm_ = 0.0;
  peak_bertec_force_vec_.setZero();
  peak_bertec_force_norm_ = 0.0;

  if(ctl.ee_jog_enabled_)
  {
    ctl.enable_ee_jog(false);
  }

  // Add stop button (stops both this swing and any remaining hits in the multi-hit sequence)
  ctl.gui()->addElement({}, mc_rtc::gui::Button(ctl.params_.stop_hammering_button_name, [this, &ctl]() {
    stop_ = true;
    ctl.sequence_stop_requested_ = true;
  }));

  // 1. BSpline curve constraints
  curve_constraints_.init_vel = ctl.params_.trajectory.init_velocity;
  curve_constraints_.end_vel = ctl.nail_rot.transpose() * ctl.params_.trajectory.final_velocity;

  nail_point_ = ctl.params_.trajectory.nail_target_position;
  // B-spline target stays 100% pinned to the nail head; dynamic lag compensation is applied
  // to the separate TransformTask control target (never to the pure B-spline curve itself).
  end_point_ = nail_point_;

  Eigen::Vector3d current_pos = ctl.robot().frame(ctl.params_.hammer_head_frame).position().translation();
  const Eigen::Vector3d n_world = ctl.nail_normal_vector_world_frame.normalized();

  // WS-2: vertical approach waypoint. When enabled, the B-spline gets a second waypoint
  // p_approach = nail_point_ + n_world * approach_waypoint_height directly above the target.
  // The final segment (p_apex -> p_approach -> end_point_) descends vertically along -n_world,
  // guaranteeing v_x, v_y ~ 0 over the last approach_waypoint_height of Z descent even when
  // current_pos starts offset in XY or contact happens early.
  mc_trajectory::BSpline::waypoints_t posWp;
  if(ctl.params_.trajectory.enable_vertical_approach && ctl.params_.trajectory.approach_waypoint_height > 1e-4)
  {
    const double h_app = ctl.params_.trajectory.approach_waypoint_height;
    approach_waypoint_ = nail_point_ + n_world * h_app;

    // Horizontal offset of current_pos from the nail axis (component perpendicular to n_world)
    const Eigen::Vector3d d = current_pos - nail_point_;
    const double xy_dist = (d - d.dot(n_world) * n_world).norm();

    // Apex: midpoint of start/approach lifted by waypoint_height along n_world.
    // Ensure it is strictly above BOTH endpoints along n_world so the curve never dips below them.
    Eigen::Vector3d p_apex = (current_pos + approach_waypoint_) / 2.0 + n_world * ctl.params_.trajectory.waypoint_height;
    const double h_ref = std::max(current_pos.dot(n_world), approach_waypoint_.dot(n_world));
    if(p_apex.dot(n_world) < h_ref + 1e-3)
    {
      p_apex += n_world * (h_ref + 1e-3 - p_apex.dot(n_world));
    }

    posWp = {p_apex, approach_waypoint_};
    mc_rtc::log::info(
        "[HammeringSwing] Vertical approach enabled: apex=[{:.4f}, {:.4f}, {:.4f}], approach waypoint=[{:.4f}, {:.4f}, {:.4f}] "
        "(h_app={:.3f} m, start XY offset from nail axis={:.4f} m)",
        p_apex.x(), p_apex.y(), p_apex.z(),
        approach_waypoint_.x(), approach_waypoint_.y(), approach_waypoint_.z(),
        h_app, xy_dist);
  }
  else
  {
    // Original single-waypoint behavior (backward compatible)
    approach_waypoint_.setZero();
    posWp = {(current_pos + nail_point_) / 2.0 + n_world * ctl.params_.trajectory.waypoint_height};
  }
  // Compute consistent swing strike orientation from current horizontal pointing direction
  // (keeps hammer pointing out along its pre-swing heading without hardcoding a 90 deg roll)
  Eigen::Vector3d y_out_world;
  strike_rot_ = ctl.compute_swing_strike_orientation(n_world, y_out_world);
  ctl.last_swing_strike_orientation_ = strike_rot_;
  ctl.has_last_swing_orientation_ = true;

  mc_rtc::log::info(
      "[HammeringSwing] Hit {}/{}: BSpline start=[{:.4f}, {:.4f}, {:.4f}] -> target=[{:.4f}, {:.4f}, {:.4f}], "
      "duration={:.2f}s, v_end=[{:.2f}, {:.2f}, {:.2f}], K={}, D={}, W={}",
      ctl.number_of_hits + 1, ctl.params_.impact.max_hits,
      current_pos.x(), current_pos.y(), current_pos.z(),
      end_point_.x(), end_point_.y(), end_point_.z(),
      ctl.params_.trajectory.duration,
      ctl.params_.trajectory.final_velocity.x(), ctl.params_.trajectory.final_velocity.y(), ctl.params_.trajectory.final_velocity.z(),
      ctl.params_.trajectory.stiffness, ctl.params_.trajectory.damping, ctl.params_.trajectory.weight);

  // Pure open-loop B-spline plan (never modified by feedback)
  bspline_ = std::make_unique<mc_trajectory::BSpline>(
      ctl.params_.trajectory.duration,
      current_pos,
      end_point_,
      curve_constraints_,
      posWp);
  bspline_->update();
  sampled_trajectory_ = bspline_->sampleTrajectory();
  ctl.gui()->addElement({"Hammering task", "Debug"},
    mc_rtc::gui::Trajectory("BSpline Nominal Trajectory",
      [this]() -> const std::vector<Eigen::Vector3d> & { return sampled_trajectory_; }));

  ctl.reset_outer_loop_offset(true);
  ctl.nominal_bspline_pos_ = current_pos;
  ctl.control_target_pos_ = current_pos;

  // Separate TransformTask QP control input: tracks x_ctrl = x_nom(t) + comp_offset_
  transform_task_ = std::make_shared<mc_tasks::TransformTask>(
      ctl.robot().frame(ctl.params_.hammer_head_frame),
      ctl.params_.trajectory.stiffness,
      ctl.params_.trajectory.weight,
      false,
      false);
  transform_task_->name("HammerSwingTransform");
  transform_task_->setGains(ctl.params_.trajectory.stiffness, ctl.params_.trajectory.damping);
  transform_task_->dimWeight(ctl.params_.trajectory.dimweights);
  transform_task_->target(sva::PTransformd(strike_rot_, ctl.control_target_pos_));
  ctl.solver().addTask(transform_task_);
  ctl.bspline_active_ = true;

  // 2. Posture regularization: keep full posture weights on legs & torso for LIPM balance,
  // and relax ONLY left-arm joints in the nullspace using dimWeight.
  // If worker-solved q*_impact is ready and enabled, smoothly C1-ramp PostureTask from q_start
  // to q*_impact over the first weight_ramp_end_fraction (70%) of the swing so there is zero
  // initial wrist whip, then hold q*_impact completely static/frozen during final vertical descent.
  last_arm_nullspace_weight_ = -1.0;
  posture_ramp_active_ = false;
  apply_arm_nullspace_gains(ctl_);
  if(ctl.params_.mobility.use_impact_pose_posture && ctl.has_q_star_impact_
     && ctl.q_star_impact_.size() == ctl.robot().mbc().q.size())
  {
    auto posture = ctl.getPostureTask(ctl.robot().name());
    if(posture)
    {
      posture_q_start_ = ctl.robot().mbc().q;
      posture_q_target_ = posture_q_start_;
      for(const auto & jname : ctl.mobility_active_joints())
      {
        if(!ctl.robot().hasJoint(jname)) continue;
        const unsigned int jIdx = ctl.robot().jointIndexByName(jname);
        if(posture_q_target_[jIdx].size() == 1 && ctl.q_star_impact_[jIdx].size() == 1)
        {
          posture_q_target_[jIdx][0] = ctl.q_star_impact_[jIdx][0];
        }
      }
      posture->posture(posture_q_start_);
      const double frac = std::clamp(ctl.params_.vector_orientation.weight_ramp_end_fraction, 0.2, 0.85);
      posture_ramp_duration_ = std::max(0.2, frac * ctl.params_.trajectory.duration);
      posture_ramp_active_ = true;
      mc_rtc::log::info(
          "[HammeringSwing] Smoothly ramping PostureTask to q*_impact over {:.2f}s "
          "(m_eff*={:.2f} kg, recoil*={:.1f} deg, min_wrist_margin*={:.1f} deg, IK_pos_err={:.2f} mm).",
          posture_ramp_duration_,
          ctl.mobility_star_metrics_.m_eff,
          ctl.mobility_star_metrics_.recoil_angle_deg,
          ctl.mobility_star_metrics_.min_wrist_margin_deg,
          ctl.mobility_star_pos_err_ * 1000.0);
    }
  }

  // 3. Vector orientation tasks (start at low weight, ramp smoothly to full weight before descent):
  //    (a) Primary: align hammer striking face normal (+X_body) with -nail_normal (-Z_world)
  const double init_ori_weight = ctl.compute_orientation_weight(0.0, ctl.params_.trajectory.duration);
  ctl.vector_orientation_active_weight_ = init_ori_weight;
  vector_orientation_task_ = std::make_shared<mc_tasks::VectorOrientationTask>(
      ctl.robot().frame(ctl.params_.hammer_head_frame),
      ctl.normal_vector_to_align_in_hammerhead_frame);
  vector_orientation_task_->targetVector(-ctl.nail_normal_vector_world_frame);
  vector_orientation_task_->weight(init_ori_weight);
  vector_orientation_task_->stiffness(ctl.params_.vector_orientation.stiffness);
  vector_orientation_task_->damping(ctl.params_.vector_orientation.damping);
  ctl.solver().addTask(vector_orientation_task_);

  //    (b) Secondary yaw/heading constraint: disabled when secondary_weight_ratio <= 0 so the
  //        wrist twist DOF is free to achieve q*_impact without fighting PostureTask.
  if(ctl.params_.vector_orientation.secondary_weight_ratio > 1e-6)
  {
    secondary_orientation_task_ = std::make_shared<mc_tasks::VectorOrientationTask>(
        ctl.robot().frame(ctl.params_.hammer_head_frame),
        ctl.secondary_axis_in_hammerhead_frame);
    secondary_orientation_task_->name("HammerSecondaryAxisOrientation");
    secondary_orientation_task_->targetVector(y_out_world);
    secondary_orientation_task_->weight(ctl.params_.vector_orientation.secondary_weight_ratio * init_ori_weight);
    secondary_orientation_task_->stiffness(ctl.params_.vector_orientation.stiffness);
    secondary_orientation_task_->damping(ctl.params_.vector_orientation.damping);
    ctl.solver().addTask(secondary_orientation_task_);
    mc_rtc::log::info(
        "[HammeringSwing] Secondary axis orientation target (pointing out): [{:.3f}, {:.3f}, {:.3f}]",
        y_out_world.x(), y_out_world.y(), y_out_world.z());
  }
  else
  {
    secondary_orientation_task_.reset();
    mc_rtc::log::info("[HammeringSwing] Secondary yaw/heading orientation constraint DISABLED (free twist for q*_impact).");
  }

  // 4. Impulse / Peak torque CBF constraint instantiation
  if(ctl.params_.peak_torque.enable)
  {
    if(ctl.peakTorqueConstraint)
    {
      // Reuse existing constraint + sleeping worker thread across swings to avoid RT thread creation / join() stalls
      ctl.peakTorqueConstraint->gamma(ctl.params_.peak_torque.gamma);
      ctl.peakTorqueConstraint->limitMultiplier(ctl.params_.peak_torque.torque_limit_multiplier);
      ctl.peakTorqueConstraint->impactNormal(ctl.nail_normal_vector_world_frame);
      mc_rtc::log::info(
          "[HammeringSwing] Reusing PeakTorqueConstraint (gamma={}, limit_mult={}).",
          ctl.params_.peak_torque.gamma,
          ctl.params_.peak_torque.torque_limit_multiplier);
    }
    else
    {
      mc_solver::PeakTorqueConfig pt_config;
      pt_config.gamma = ctl.params_.peak_torque.gamma;
      pt_config.limit_multiplier = ctl.params_.peak_torque.torque_limit_multiplier;
      pt_config.worker_rate_hz = ctl.params_.peak_torque.update_frequency;
      pt_config.c_res = ctl.params_.impulse.c_res;
      pt_config.delta_t = ctl.params_.impulse.delta_t;

      // Fallback drive-train elastoplastic friction parameters
      pt_config.K = ctl.params_.peak_torque.K;
      pt_config.B = ctl.params_.peak_torque.B;
      pt_config.F_S = ctl.params_.peak_torque.F_S;
      pt_config.F_C = ctl.params_.peak_torque.F_C;
      pt_config.v_S = ctl.params_.peak_torque.v_S;
      pt_config.D = ctl.params_.peak_torque.D;

      // Per-joint HRP-5P elastoplastic friction parameters
      for(const auto & [jname, jf] : ctl.params_.peak_torque.joint_friction)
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

      // Harvest reflected rotor inertias J_m = Ir * kr^2 and verify 100% per-joint friction coverage
      const auto & mb = ctl.robot().mb();
      int startParam = ctl.robot().tvmRobot().qFloatingBase() ? ctl.robot().tvmRobot().qFloatingBase()->space().tSize() : 0;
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
            "[HammeringSwing] Verified HRP-5P per-joint CBF friction model: {}/{} actuated joints matched "
            "[{}, {}, {}, {}].",
            matched_friction_joints, total_actuated_joints,
            fmt_jf("LSP"), fmt_jf("LEP"), fmt_jf("LWRP"), fmt_jf("LHDY"));
      }
      else
      {
        mc_rtc::log::error(
            "[HammeringSwing] Per-joint CBF friction coverage INCOMPLETE: {}/{} joints matched ({} fell back to defaults).",
            matched_friction_joints, total_actuated_joints, missing_friction_joints.size());
      }

      // Populate physical drivetrain impact torque limits
      const auto & impact_limits = ctl.params_.peak_torque.impact_limits;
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
            "[HammeringSwing] Loaded {} impact torque limits (LHDY: {} Nm, LWRP: {} Nm, LWRR: {} Nm, LEP: {} Nm).",
            impact_limits.size(),
            impact_limits.count("LHDY") ? impact_limits.at("LHDY") : 0.0,
            impact_limits.count("LWRP") ? impact_limits.at("LWRP") : 0.0,
            impact_limits.count("LWRR") ? impact_limits.at("LWRR") : 0.0,
            impact_limits.count("LEP") ? impact_limits.at("LEP") : 0.0);
      }

      ctl.peakTorqueConstraint = std::make_unique<mc_solver::PeakTorqueConstraint>(
          ctl.robot(),
          ctl.params_.hammer_head_frame,
          ctl.nail_normal_vector_world_frame,
          pt_config);
      mc_rtc::log::info(
          "[HammeringSwing] Analytical PeakTorqueConstraint created (gamma={}, limit_mult={}, delta_t={:.3f}s, freq={} Hz).",
          ctl.params_.peak_torque.gamma,
          ctl.params_.peak_torque.torque_limit_multiplier,
          ctl.params_.impulse.delta_t,
          ctl.params_.peak_torque.update_frequency);
    }
  }
  else
  {
    if(ctl.params_.impulse.linear_impulsive_torque_ctr_flag)
    {
      mc_rtc::log::warning("[HammeringSwing] Linear ImpulseConstraint requires BSplineTrajectoryTask; using constant ImpulseConstraint.");
    }
    ctl.impulseConstraint = std::make_unique<mc_solver::ImpulseConstraint>(
        ctl.robots(), ctl.robot().robotIndex(),
        ctl.robot().frame(ctl.params_.hammer_head_frame), ctl.nail_normal_vector_world_frame,
        ctl.params_.impulse.lambda_high, ctl.params_.impulse.lambda_low,
        ctl.params_.impulse.delta_t, ctl.params_.impulse.c_res,
        ctl.params_.impulse.limit_multiplier, ctl.logger());
    ctl.impulseConstraint->filterCutoffPeriod(ctl.filter_cutoff_period_);
    mc_rtc::log::info("[HammeringSwing] Constant impulsive torque constraint created.");
  }

  add_logs(ctl_);
}

bool HammeringSwing::run(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HammeringTask_Torque &>(ctl_);
  const double dt = ctl.solver().dt();
  total_time_elapsed_ += dt;

  if(bspline_ && transform_task_)
  {
    const double t_eval = std::clamp(total_time_elapsed_, 0.0, ctl.params_.trajectory.duration);
    const double t_remaining = ctl.params_.trajectory.duration - total_time_elapsed_;
    const double height_above_nail = ctl.hammer_tip_actual_position_vector_realrobot.z() - nail_point_.z();
    if(t_remaining <= ctl.params_.outer_offset.pre_impact_freeze_duration
       || (downswing_detected_ && height_above_nail <= ctl.params_.outer_offset.pre_impact_freeze_height))
    {
      ctl.freeze_outer_loop_offset();
    }

    // 1. Evaluate pure open-loop B-spline reference
    const auto res = bspline_->splev(t_eval, 2);
    const Eigen::Vector3d & x_nom = res[0];
    const Eigen::Vector3d & v_nom = res[1];
    const Eigen::Vector3d & a_nom = res[2];

    // 2. Low-bandwidth outer-loop offset (QP velocity & acceleration remain 100% open-loop)
    const auto & frame = ctl.robot().frame(ctl.params_.hammer_head_frame);
    const Eigen::Vector3d & fb_offset = ctl.update_outer_loop_offset(x_nom, dt);
    const Eigen::Vector3d x_ctrl = x_nom + fb_offset;
    transform_task_->target(sva::PTransformd(strike_rot_, x_ctrl));
    transform_task_->targetVel(sva::MotionVecd(Eigen::Vector3d::Zero(), v_nom));
    Eigen::Vector6d refAcc = Eigen::Vector6d::Zero();
    refAcc.tail<3>() = frame.position().rotation() * a_nom;
    transform_task_->refAccel(refAcc);

    ctl.nominal_bspline_pos_ = x_nom;
    ctl.control_target_pos_ = x_ctrl;
    ctl.hammer_tip_reference_velocity_vector = v_nom;
    ctl.hammer_tip_reference_position_vector = end_point_;
  }

  // Smoothly ramp vector orientation weights from low initial weight to full weight before descent
  const double ori_w = ctl.compute_orientation_weight(total_time_elapsed_, ctl.params_.trajectory.duration);
  ctl.vector_orientation_active_weight_ = ori_w;
  if(vector_orientation_task_) vector_orientation_task_->weight(ori_w);
  if(secondary_orientation_task_)
    secondary_orientation_task_->weight(ctl.params_.vector_orientation.secondary_weight_ratio * ori_w);

  ctl.projected_momentum_of_hammer_tip =
      ctl.effective_mass * ctl.hammer_tip_actual_velocity_vector.dot(ctl.nail_normal_vector_world_frame);

  // Detect downswing when reference velocity points downward along nail normal (after initial acceleration ticks)
  if(total_time_elapsed_ > 0.1 * ctl.params_.trajectory.duration
     && ctl.hammer_tip_reference_velocity_vector.dot(ctl.nail_normal_vector_world_frame) <= 0.0)
  {
    downswing_detected_ = true;
    if(ctl.params_.peak_torque.enable && !ctl.peak_torque_cbf_active)
    {
      ctl.peak_torque_cbf_active = true;
      if(ctl.peakTorqueConstraint)
      {
        ctl.solver().addConstraintSet(ctl.peakTorqueConstraint);
        mc_rtc::log::info("[HammeringSwing] Downswing detected, added PeakTorqueConstraint to TVM solver.");
      }
    }
    else if(!ctl.params_.peak_torque.enable && !ctl.impulsive_constraint_flag)
    {
      ctl.impulsive_constraint_flag = true;
      if(ctl.params_.impulse.activation_height <= 0.0)
      {
        ctl.params_.impulse.activation_height = (ctl.robot().frame(ctl.params_.hammer_head_frame).position().translation() -
                                                 end_point_).norm();
      }
      if(ctl.impulseConstraint)
      {
        ctl.solver().addConstraintSet(ctl.impulseConstraint);
        mc_rtc::log::info("[HammeringSwing] Downswing detected, added impulse constraint to solver. Activation height = {}",
                          ctl.params_.impulse.activation_height);
      }
    }
  }

  ctl.vector_orientation_error = ctl.compute_vector_orientation_error();

  // Smooth C1 cosine ramp from q_start -> q*_impact (completes before final vertical descent,
  // then remains 100% static/frozen at q*_impact through impact; worker updates stay frozen).
  if(posture_ramp_active_)
  {
    auto posture = ctl.getPostureTask(ctl.robot().name());
    if(posture)
    {
      if(total_time_elapsed_ < posture_ramp_duration_)
      {
        const double tau = std::clamp(total_time_elapsed_ / posture_ramp_duration_, 0.0, 1.0);
        const double s = 0.5 * (1.0 - std::cos(M_PI * tau));
        auto q_interp = posture_q_start_;
        for(const auto & jname : ctl.mobility_active_joints())
        {
          if(!ctl.robot().hasJoint(jname)) continue;
          const unsigned int jIdx = ctl.robot().jointIndexByName(jname);
          if(q_interp[jIdx].size() == 1 && posture_q_target_[jIdx].size() == 1)
          {
            q_interp[jIdx][0] = posture_q_start_[jIdx][0] + s * (posture_q_target_[jIdx][0] - posture_q_start_[jIdx][0]);
          }
        }
        posture->posture(q_interp);
      }
      else
      {
        posture->posture(posture_q_target_);
        posture_ramp_active_ = false;
      }
    }
  }

  // Dynamically update left-arm nullspace posture weight/gains only when GUI values change
  apply_arm_nullspace_gains(ctl_);

  // ------------------------- Dual-Sensor Impact & Early Exit Detection -------------------------
  Eigen::Vector3d lh_force_vec = Eigen::Vector3d::Zero();
  if(ctl.realRobot().hasForceSensor("LeftHandForceSensor"))
  {
    lh_force_vec = ctl.realRobot().forceSensor("LeftHandForceSensor").force();
  }
  else if(ctl.robot().hasForceSensor("LeftHandForceSensor"))
  {
    lh_force_vec = ctl.robot().forceSensor("LeftHandForceSensor").force();
  }
  double hand_force = lh_force_vec.norm();

  bool bertec_available = (ctl.bertec_connected_ || ctl.sim_bertec_from_hand_);
  Eigen::Vector3d bertec_force_vec = bertec_available ? ctl.bertec_wrench_.force() : Eigen::Vector3d::Zero();
  double bertec_force = bertec_force_vec.norm();

  if(downswing_detected_)
  {
    if(hand_force > peak_lh_force_norm_)
    {
      peak_lh_force_norm_ = hand_force;
      peak_lh_force_vec_ = lh_force_vec;
    }
    if(bertec_force > peak_bertec_force_norm_)
    {
      peak_bertec_force_norm_ = bertec_force;
      peak_bertec_force_vec_ = bertec_force_vec;
    }
  }

  // Proximity deadband: only arm early impact exit once hammer tip is within early_exit_max_distance (default 0.20 m) of target
  double dist_to_target = (ctl.hammer_tip_actual_position_vector - ctl.params_.trajectory.nail_target_position).norm();
  bool within_impact_zone = (dist_to_target <= ctl.params_.impact.early_exit_max_distance);

  // 1. Bertec early exit (stationary workbench sensor -> zero arm-inertia noise on downswing)
  bool bertec_impact = bertec_available && downswing_detected_ && within_impact_zone
                       && (bertec_force >= ctl.params_.impact.bertec_force_threshold);

  // 2. LeftHandForceSensor early exit (always active in experiment & sim; gated inside proximity zone)
  bool lh_sensor_armed = within_impact_zone
                         && ((total_time_elapsed_ >= 0.85 * ctl.params_.trajectory.duration)
                             || (downswing_detected_ && hand_force >= 1.5 * ctl.params_.impact.sensor_force_threshold));
  bool lh_impact = lh_sensor_armed && (hand_force >= ctl.params_.impact.sensor_force_threshold);

  // 3. Position fail-safe (PHYSICAL realRobot() hammer tip passes below target Z while inside proximity zone;
  //    using realRobot() prevents premature exit while the physical hammer still lags ~15-20 mm above the nail)
  bool position_contact = downswing_detected_ && within_impact_zone
                          && (ctl.hammer_tip_actual_position_vector_realrobot.z() <= ctl.params_.trajectory.nail_target_position.z() - 0.005);

  // 4. Safety tracking-error guard (optional)
  bool tracking_error_trip = ctl.params_.safety.enable_tracking_error_guard
                             && (ctl.max_arm_tracking_error_ > ctl.params_.safety.max_arm_tracking_error);

  bool impact_exit = (bertec_impact || lh_impact || position_contact);
  bool timeout_exit = (total_time_elapsed_ >= ctl.params_.trajectory.duration + 0.5);

  bool user_stop = stop_ || ctl.sequence_stop_requested_;

  if(impact_exit || timeout_exit || tracking_error_trip || user_stop)
  {
    std::string exit_reason;
    auto append_reason = [&](const char * name) {
      if(!exit_reason.empty()) exit_reason += "+";
      exit_reason += name;
    };
    if(bertec_impact) append_reason("BertecForceSensor");
    if(lh_impact) append_reason("LeftHandForceSensor");
    if(position_contact) append_reason("PositionContact");
    if(tracking_error_trip) append_reason("TrackingErrorGuard");
    if(timeout_exit && !impact_exit) append_reason("DurationTimeout");
    if(user_stop) append_reason("UserStopButton");

    ctl.swing_exit_reason_ = exit_reason;
    ctl.impact_detected = (bertec_impact || lh_impact || position_contact);

    // Record dual-sensor readings (show max of current/downswing peak at impact)
    ctl.last_impact_lh_force_vec_ = (hand_force >= peak_lh_force_norm_) ? lh_force_vec : peak_lh_force_vec_;
    ctl.last_impact_lh_force_norm_ = std::max(hand_force, peak_lh_force_norm_);
    ctl.last_impact_bertec_force_vec_ = (bertec_force >= peak_bertec_force_norm_) ? bertec_force_vec : peak_bertec_force_vec_;
    ctl.last_impact_bertec_force_norm_ = std::max(bertec_force, peak_bertec_force_norm_);

    double detected_z = ctl.realRobot().frame(ctl.params_.hammer_head_frame).position().translation().z();

    // Update target Z from Bertec ONLY if Bertec triggered AND boolean is enabled
    if(bertec_impact)
    {
      ctl.last_bertec_impact_z_ = detected_z;
      ctl.bertec_triggered_last_hit_ = true;
      if(ctl.params_.impact.update_z_from_bertec)
      {
        double old_z = ctl.params_.trajectory.nail_target_position.z();
        double new_z = std::max(ctl.params_.impact.min_target_z,
                                detected_z + ctl.params_.impact.bertec_z_offset);
        ctl.params_.trajectory.nail_target_position.z() = new_z;
        mc_rtc::log::info(
            "[HammeringSwing] Bertec impact detected at z={:.4f} m -> updated nail target Z: {:.4f} m -> {:.4f} m "
            "(offset={:+.4f} m, min_z={:.2f} m).",
            detected_z, old_z, new_z, ctl.params_.impact.bertec_z_offset, ctl.params_.impact.min_target_z);
      }
    }
    else
    {
      ctl.bertec_triggered_last_hit_ = false;
    }

    if(!stop_)
    {
      ctl.number_of_hits++;
    }

    mc_rtc::log::info(
        "[HammeringSwing] Hit {}/{} exited via [{}] | LeftHandForce: {:.1f} N [{:.1f}, {:.1f}, {:.1f}] | "
        "BertecForce: {:.1f} N [{:.1f}, {:.1f}, {:.1f}] (conn={}, sim={}) | RealHammerZ: {:.4f} m | TargetZ: {:.4f} m",
        ctl.number_of_hits, ctl.params_.impact.max_hits, exit_reason,
        ctl.last_impact_lh_force_norm_,
        ctl.last_impact_lh_force_vec_.x(), ctl.last_impact_lh_force_vec_.y(), ctl.last_impact_lh_force_vec_.z(),
        ctl.last_impact_bertec_force_norm_,
        ctl.last_impact_bertec_force_vec_.x(), ctl.last_impact_bertec_force_vec_.y(), ctl.last_impact_bertec_force_vec_.z(),
        ctl.bertec_connected_, ctl.sim_bertec_from_hand_,
        detected_z, ctl.params_.trajectory.nail_target_position.z());

    // Do not export /tmp/impact_prediction_data.json synchronously on impact:
    // blocking disk I/O inside the 200 Hz RT loop caused 10-14 ms LoopDt overruns at retract onset.
    output("STOP");
    return true;
  }

  return false;
}

void HammeringSwing::teardown(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HammeringTask_Torque &>(ctl_);
  ctl.gui()->removeElement({}, ctl.params_.stop_hammering_button_name);
  ctl.gui()->removeElement({"Hammering task", "Debug"}, "BSpline Nominal Trajectory");

  ctl.reset_outer_loop_offset(false);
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
  ctl.trajectories_executed++;

  if(ctl.peakTorqueConstraint)
  {
    if(ctl.peak_torque_cbf_active)
    {
      ctl.solver().removeConstraintSet(*ctl.peakTorqueConstraint);
    }
    // Keep peakTorqueConstraint alive (worker sleeps at 0% CPU when removed from solver)
    // to avoid blocking the RT thread with worker_thread_.join() right at impact.
  }
  ctl.peak_torque_cbf_active = false;

  if(ctl.impulseConstraint)
  {
    if(ctl.impulsive_constraint_flag)
    {
      ctl.solver().removeConstraintSet(*ctl.impulseConstraint);
    }
    ctl.impulseConstraint.reset();
  }
  ctl.impulsive_constraint_flag = false;

  // Zero-snap handoff into HammeringRetract: lock posture target to current q (NOT pre-swing initial_posture_)
  auto posture = ctl.getPostureTask(ctl.robot().name());
  if(posture)
  {
    posture->refAccel(Eigen::VectorXd::Zero(ctl.robot().tvmRobot().qJoints()->size()));
    posture->posture(ctl.robot().mbc().q);

    Eigen::VectorXd dimW = posture->dimWeight();
    dimW.setOnes();
    posture->dimWeight(dimW);

    std::vector<tasks::qp::JointGains> jgs;
    for(const auto & joint_name : ctl.mobility_active_joints())
    {
      if(ctl.robot().hasJoint(joint_name))
      {
        jgs.push_back(tasks::qp::JointGains(joint_name, posture->stiffness(), posture->damping()));
      }
    }
    posture->jointGains(ctl.solver(), jgs);
  }

  rm_logs(ctl_);
  mc_rtc::log::info("[HammeringSwing] Tasks and constraints cleaned up cleanly (zero-snap handoff).");
}

void HammeringSwing::apply_arm_nullspace_gains(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HammeringTask_Torque &>(ctl_);
  const double w = std::max(1e-4, ctl.params_.posture.arm_nullspace_weight);
  const double k = ctl.params_.posture.arm_nullspace_stiffness;
  const double d = ctl.params_.posture.arm_nullspace_damping;
  const bool inc_torso = ctl.params_.mobility.include_torso_joints;
  if(w == last_arm_nullspace_weight_ && k == last_arm_nullspace_stiffness_
     && d == last_arm_nullspace_damping_ && inc_torso == last_include_torso_joints_)
  {
    return;
  }
  auto posture = ctl.getPostureTask(ctl.robot().name());
  if(!posture)
  {
    return;
  }
  Eigen::VectorXd dimW = posture->dimWeight();
  dimW.setOnes();
  const auto & robot = ctl.robot();
  const auto dofOffset = robot.mb().joint(0).dof();
  const auto active_joints = ctl.mobility_active_joints();
  std::vector<tasks::qp::JointGains> jgs;
  jgs.reserve(active_joints.size());
  for(const auto & joint_name : active_joints)
  {
    if(robot.hasJoint(joint_name))
    {
      const auto jIndex = static_cast<int>(robot.jointIndexByName(joint_name));
      const auto & joint = robot.mb().joint(jIndex);
      if(joint.dof() != 6)
      {
        const auto dofIndex = robot.mb().jointPosInDof(jIndex) - dofOffset;
        dimW.segment(dofIndex, joint.dof()).setConstant(w);
      }
      jgs.emplace_back(joint_name, k, d);
    }
  }
  posture->dimWeight(dimW);
  posture->jointGains(ctl.solver(), jgs);
  last_arm_nullspace_weight_ = w;
  last_arm_nullspace_stiffness_ = k;
  last_arm_nullspace_damping_ = d;
  last_include_torso_joints_ = inc_torso;
}

void HammeringSwing::add_logs(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HammeringTask_Torque &>(ctl_);
  ctl.logger().addLogEntry("HammeringSwing_eval", this, [this]() {
    return transform_task_ ? transform_task_->eval().norm() : 0.0;
  });
  ctl.logger().addLogEntry("HammeringSwing_time", this, [this]() {
    return total_time_elapsed_;
  });
  // WS-2: log the vertical approach waypoint (zero when enable_vertical_approach == false)
  ctl.logger().addLogEntry("bspline_approach_waypoint", this, [this]() { return approach_waypoint_; });
}

void HammeringSwing::rm_logs(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HammeringTask_Torque &>(ctl_);
  ctl.logger().removeLogEntry("HammeringSwing_eval");
  ctl.logger().removeLogEntry("HammeringSwing_time");
  ctl.logger().removeLogEntry("bspline_approach_waypoint");
}

const double HammeringSwing::compute_effective_mass_with_mbc(
    rbd::MultiBodyConfig mbc,
    mc_control::fsm::Controller & ctl_,
    const Eigen::Vector3d & normal_vector) const
{
  HammeringTask_Torque & ctl = static_cast<HammeringTask_Torque &>(ctl_);
  ctl.robot().forwardKinematics(mbc);
  const rbd::MultiBody & robot_mb = ctl.robot().mb();
  rbd::Jacobian jac(robot_mb, ctl.params_.hammer_head_frame);
  const Eigen::MatrixXd world_jacobian = jac.jacobian(robot_mb, mbc);
  Eigen::MatrixXd full_jacobian(6, robot_mb.nrDof());
  jac.fullJacobian(robot_mb, world_jacobian, full_jacobian);
  const Eigen::MatrixXd Jv = full_jacobian.bottomRows(3);

  rbd::ForwardDynamics fd(robot_mb);
  fd.computeH(robot_mb, mbc);
  const Eigen::MatrixXd & M = fd.H();
  auto M_ldlt = M.ldlt();

  const Eigen::VectorXd JvT_n = Jv.transpose() * normal_vector;
  const Eigen::VectorXd Minv_JvT_n = M_ldlt.solve(JvT_n);
  double unconstrained_inv_inertia = JvT_n.dot(Minv_JvT_n);

  struct ContactInfo
  {
    std::string bodyName;
    double mu;
    double X_foot;
    double Y_foot;
  };
  std::vector<ContactInfo> active_contacts;

  for(const auto & contact : ctl.contacts())
  {
    std::string r1_name = contact.r1.value_or(ctl.robot().name());
    std::string r2_name = contact.r2.value_or(ctl.robot().name());

    std::string surface_name = "";
    if(r1_name == ctl.robot().name()) surface_name = contact.r1Surface;
    else if(r2_name == ctl.robot().name()) surface_name = contact.r2Surface;

    if(!surface_name.empty() && ctl.robot().hasSurface(surface_name))
    {
      const mc_rbdyn::Surface & surf = ctl.robot().surface(surface_name);
      ContactInfo info;
      info.bodyName = surf.bodyName();
      info.mu = contact.friction;
      info.X_foot = 0.05;
      info.Y_foot = 0.05;

      const mc_rbdyn::PlanarSurface * ps = dynamic_cast<const mc_rbdyn::PlanarSurface *>(&surf);
      if(ps)
      {
        const auto & pts = ps->planarPoints();
        if(!pts.empty())
        {
          double min_x = 0, max_x = 0, min_y = 0, max_y = 0;
          for(const auto & pt : pts)
          {
            min_x = std::min(min_x, pt.first);
            max_x = std::max(max_x, pt.first);
            min_y = std::min(min_y, pt.second);
            max_y = std::max(max_y, pt.second);
          }
          info.X_foot = std::max(std::abs(min_x), std::abs(max_x));
          info.Y_foot = std::max(std::abs(min_y), std::abs(max_y));
        }
      }
      active_contacts.push_back(info);
    }
  }

  Eigen::MatrixXd Jc(6 * active_contacts.size(), robot_mb.nrDof());
  Jc.setZero();
  for(size_t i = 0; i < active_contacts.size(); ++i)
  {
    if(ctl.robot().hasBody(active_contacts[i].bodyName))
    {
      rbd::Jacobian jac_c(robot_mb, active_contacts[i].bodyName);
      Eigen::MatrixXd Jc_world = jac_c.jacobian(robot_mb, mbc);
      Eigen::MatrixXd Jc_full(6, robot_mb.nrDof());
      jac_c.fullJacobian(robot_mb, Jc_world, Jc_full);
      Jc.middleRows(i * 6, 6) = Jc_full;
    }
  }

  Eigen::MatrixXd Minv_JcT = Eigen::MatrixXd::Zero(robot_mb.nrDof(), Jc.rows());
  for(int i = 0; i < Jc.rows(); ++i)
  {
    Minv_JcT.col(i) = M_ldlt.solve(Jc.row(i).transpose());
  }
  Eigen::MatrixXd Lambda_contact = Jc * Minv_JcT;
  Lambda_contact.diagonal().array() += 1e-5;

  Eigen::VectorXd v2 = Jc * Minv_JvT_n;
  Eigen::VectorXd p_bolted = -Lambda_contact.ldlt().solve(v2);

  Eigen::VectorXd p_actual = p_bolted;
  double mu_tau = 0.05;

  for(size_t i = 0; i < active_contacts.size(); ++i)
  {
    int idx = i * 6;
    double f_z = p_actual(idx + 5);
    if(f_z <= 0.0)
    {
      p_actual.segment<6>(idx).setZero();
    }
    else
    {
      double f_lat = std::sqrt(p_actual(idx + 3) * p_actual(idx + 3) + p_actual(idx + 4) * p_actual(idx + 4));
      double mu = active_contacts[i].mu;
      if(f_lat > mu * f_z)
      {
        p_actual(idx + 3) *= (mu * f_z) / f_lat;
        p_actual(idx + 4) *= (mu * f_z) / f_lat;
      }
      double X_limit = active_contacts[i].X_foot * f_z;
      double Y_limit = active_contacts[i].Y_foot * f_z;
      p_actual(idx + 0) = std::max(-Y_limit, std::min(p_actual(idx + 0), Y_limit));
      p_actual(idx + 1) = std::max(-X_limit, std::min(p_actual(idx + 1), X_limit));
      p_actual(idx + 2) = std::max(-mu_tau * f_z, std::min(p_actual(idx + 2), mu_tau * f_z));
    }
  }

  double actual_inv_inertia = unconstrained_inv_inertia + v2.dot(p_actual);
  if(std::abs(actual_inv_inertia) < 1e-12) return 0.0;
  return 1.0 / actual_inv_inertia;
}

Eigen::VectorXd HammeringSwing::compute_emass_gradient_backward_difference_mbc(
    const rbd::MultiBodyConfig & mbc,
    mc_control::fsm::Controller & ctl_,
    const Eigen::Vector3d & normal_vector,
    const std::vector<std::string> & active_joints) const
{
  HammeringTask_Torque & ctl = static_cast<HammeringTask_Torque &>(ctl_);
  const rbd::MultiBody & robot_mb = ctl.robot().mb();
  constexpr double epsilon = 1e-5;

  Eigen::VectorXd gradient = Eigen::VectorXd::Zero(robot_mb.nrDof());
  const double effective_mass_current = compute_effective_mass_with_mbc(mbc, ctl_, normal_vector);

  for(const auto & joint_name : active_joints)
  {
    const unsigned int joint_mb_index = robot_mb.jointIndexByName(joint_name);
    const int dof_index = robot_mb.jointPosInDof(joint_mb_index);

    rbd::MultiBodyConfig mbc_minus = mbc;
    mbc_minus.q[joint_mb_index][0] -= epsilon;

    const double effective_mass_minus = compute_effective_mass_with_mbc(mbc_minus, ctl_, normal_vector);
    gradient(dof_index) = (effective_mass_current - effective_mass_minus) / epsilon;
  }
  return gradient;
}

EXPORT_SINGLE_STATE("HammeringSwing", HammeringSwing)

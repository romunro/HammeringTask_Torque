#include "HammeringInitial.h"
#include "../HammeringTask_Torque.h"
#include <mc_rtc/logging.h>
#include <algorithm>
#include <cmath>

void HammeringInitial::configure(const mc_rtc::Configuration &)
{
}

void HammeringInitial::start(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HammeringTask_Torque &>(ctl_);

  ctl.in_initial_state_ = true;
  ctl.start_hammering_requested_ = false;
  ctl.start_align_requested_ = false;
  ctl.initial_return_ramp_active_ = false;
  button_clicked_ = false;
  align_clicked_ = false;
  ctl.impulsive_constraint_flag = false;
  ctl.impact_detected = false;
  ctl.params_.impulse.activation_height = 0.0;
  total_time_elapsed_ = 0.0;
  ramp_elapsed_ = 0.0;

  auto posture = ctl.getPostureTask(ctl.robot().name());
  if(posture)
  {
    posture->resetJointsSelector(ctl.solver());
    Eigen::VectorXd dimW = posture->dimWeight();
    dimW.setOnes();
    posture->dimWeight(dimW);

    start_q_ = ctl.robot().mbc().q;
    target_q_ = ctl.saved_initial_posture_.empty() ? start_q_ : ctl.saved_initial_posture_;
    start_stiffness_ = posture->stiffness();
    start_weight_ = posture->weight();
    start_damping_ = posture->damping();

    // Check whether we need a smooth C1 return ramp to initial posture
    double max_diff = 0.0;
    for(size_t i = 0; i < start_q_.size() && i < target_q_.size(); ++i)
    {
      if(ctl.robot().mb().joint(static_cast<int>(i)).type() == rbd::Joint::Free) continue;
      for(size_t j = 0; j < start_q_[i].size() && j < target_q_[i].size(); ++j)
      {
        max_diff = std::max(max_diff, std::abs(target_q_[i][j] - start_q_[i][j]));
      }
    }

    if(!ctl.ee_jog_hold_current_pose_ && max_diff > 0.01)
    {
      return_ramp_active_ = true;
      ctl.initial_return_ramp_active_ = true;
      posture->posture(start_q_);
      mc_rtc::log::info(
          "[HammeringInitial] Smoothly returning to initial posture over {:.2f}s (max joint diff = {:.3f} rad).",
          ctl.params_.posture.return_ramp_duration, max_diff);
    }
    else
    {
      return_ramp_active_ = false;
      ctl.initial_return_ramp_active_ = false;
      posture->posture(start_q_);
      posture->stiffness(ctl.params_.posture.base_stiffness);
      posture->weight(ctl.params_.posture.base_weight);
      posture->damping(ctl.params_.posture.base_damping);
      mc_rtc::log::info("[HammeringInitial] Entered idle state, holding current posture cleanly.");
    }
  }
}

bool HammeringInitial::run(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HammeringTask_Torque &>(ctl_);
  double dt = ctl.solver().dt();
  total_time_elapsed_ += dt;

  // Mirror ramp flag onto the controller every tick for task-inventory logging (WS-1)
  ctl.initial_return_ramp_active_ = return_ramp_active_;

  auto posture = ctl.getPostureTask(ctl.robot().name());

  // Handle joystick / GUI start hammering request
  if(ctl.start_hammering_requested_)
  {
    ctl.start_hammering_requested_ = false;
    if(ctl.ee_jog_enabled_) ctl.enable_ee_jog(false);
    ctl.number_of_hits = 0;
    ctl.sequence_stop_requested_ = false;
    ctl.ee_jog_hold_current_pose_ = false;
    button_clicked_ = true;
  }

  // Handle permanent GUI auto-align request
  if(ctl.start_align_requested_)
  {
    ctl.start_align_requested_ = false;
    if(ctl.ee_jog_enabled_) ctl.enable_ee_jog(false);
    ctl.sequence_stop_requested_ = false;
    ctl.ee_jog_hold_current_pose_ = false;
    ctl.reset_alignment_state();
    align_clicked_ = true;
  }

  // Handle explicit user request to smoothly return to initial posture
  if(ctl.return_to_initial_requested_)
  {
    ctl.return_to_initial_requested_ = false;
    if(pre_swing_align_active_)
    {
      ctl.pre_swing_posture_align_enabled_ = false;
      disable_pre_swing_align(ctl_);
    }
    if(posture)
    {
      start_q_ = ctl.robot().mbc().q;
      target_q_ = ctl.saved_initial_posture_.empty() ? start_q_ : ctl.saved_initial_posture_;
      start_stiffness_ = posture->stiffness();
      start_weight_ = posture->weight();
      start_damping_ = posture->damping();
      ramp_elapsed_ = 0.0;
      return_ramp_active_ = true;
    }
  }

  // Handle Pre-Swing Posture Alignment toggle (settles arm cleanly before swinging)
  if(ctl.pre_swing_posture_align_enabled_ && !pre_swing_align_active_)
  {
    enable_pre_swing_align(ctl_);
  }
  else if(!ctl.pre_swing_posture_align_enabled_ && pre_swing_align_active_)
  {
    disable_pre_swing_align(ctl_);
  }

  // Pre-swing posture alignment:
  // - When EE tracking is OFF: hold current pose with align_pos_task_ + align_primary_ori_task_ (free twist) and align.
  // - When EE tracking is ON and controller is IDLE (!joystick_active_command_): keep ee_jog_task_ holding XYZ only,
  //   hold face normal with align_primary_ori_task_ (free twist), and apply mobility alignment seamlessly.
  // - When EE tracking is ON and controller IS commanding (joystick_active_command_): yield alignment and give full 6-DOF to EE jog.
  if(pre_swing_align_active_)
  {
    return_ramp_active_ = false;
    const double align_gain = (ctl.params_.mobility.step_gain > 1e-9) ? ctl.params_.mobility.step_gain : 0.25;

    if(ctl.ee_jog_enabled_ && ctl.ee_jog_task_)
    {
      if(ctl.joystick_active_command_)
      {
        if(ee_align_mode_active_ || align_pos_task_ || align_primary_ori_task_)
        {
          detach_pre_swing_align_tasks(ctl_);
          Eigen::Vector6d ee_dimW;
          ee_dimW << 0.3, 0.3, 0.3, 1.0, 1.0, 1.0;
          ctl.ee_jog_task_->dimWeight(ee_dimW);
          apply_ee_jog_posture_gains(ctl_);
          ee_align_mode_active_ = false;
        }
      }
      else
      {
        if(!ee_align_mode_active_)
        {
          // Remove redundant align_pos_task_ (ee_jog_task_ already holds XYZ) and free ee_jog orientation
          if(align_pos_task_)
          {
            ctl.solver().removeTask(align_pos_task_);
            align_pos_task_.reset();
          }
          Eigen::Vector6d pos_only_dimW;
          pos_only_dimW << 0.0, 0.0, 0.0, 1.0, 1.0, 1.0;
          ctl.ee_jog_task_->dimWeight(pos_only_dimW);

          if(!align_primary_ori_task_)
          {
            const auto & frame = ctl.robot().frame(ctl.params_.hammer_head_frame);
            const Eigen::Vector3d cur_normal_world =
                (frame.position().rotation().transpose() * ctl.normal_vector_to_align_in_hammerhead_frame).normalized();
            align_primary_ori_task_ = std::make_shared<mc_tasks::VectorOrientationTask>(
                frame, ctl.normal_vector_to_align_in_hammerhead_frame);
            align_primary_ori_task_->name("HammerInitialAlignPrimaryOri");
            align_primary_ori_task_->targetVector(cur_normal_world);
            align_primary_ori_task_->weight(400.0);
            align_primary_ori_task_->stiffness(80.0);
            align_primary_ori_task_->damping(2.0 * std::sqrt(80.0));
            ctl.solver().addTask(align_primary_ori_task_);
          }
          apply_align_posture_gains(ctl_);
          ee_align_mode_active_ = true;
        }

        // Sync ee_jog_task_ orientation with the aligning twist so touching the joystick later has zero snap
        const Eigen::Matrix3d cur_rot = ctl.robot().frame(ctl.params_.hammer_head_frame).position().rotation();
        ctl.ee_jog_target_pose_.rotation() = cur_rot;
        ctl.ee_jog_active_pose_.rotation() = cur_rot;
        ctl.apply_mobility_posture_step(dt, align_gain);
      }
    }
    else
    {
      if(ee_align_mode_active_ || !align_pos_task_)
      {
        ee_align_mode_active_ = false;
        detach_pre_swing_align_tasks(ctl_);
        attach_pre_swing_align_tasks(ctl_);
        apply_align_posture_gains(ctl_);
      }
      ctl.apply_mobility_posture_step(dt, align_gain);
    }
  }
  // If EE Tracker is enabled or holding a jogged pose, do not override posture target
  else if(ctl.ee_jog_enabled_)
  {
    return_ramp_active_ = false;
  }
  else if(posture && return_ramp_active_)
  {
    ramp_elapsed_ += dt;
    double ramp_duration = ctl.params_.posture.return_ramp_duration;
    if(ramp_duration > 0.0 && ramp_elapsed_ < ramp_duration)
    {
      double theta = std::clamp(ramp_elapsed_ / ramp_duration, 0.0, 1.0);
      // C1 cosine S-curve: zero initial & final velocity -> zero snap / zero overcurrent
      double s = 0.5 * (1.0 - std::cos(M_PI * theta));

      auto interp_q = start_q_;
      for(size_t i = 0; i < interp_q.size() && i < target_q_.size(); ++i)
      {
        if(ctl.robot().mb().joint(static_cast<int>(i)).type() == rbd::Joint::Free) continue;
        for(size_t j = 0; j < interp_q[i].size() && j < target_q_[i].size(); ++j)
        {
          interp_q[i][j] = start_q_[i][j] + s * (target_q_[i][j] - start_q_[i][j]);
        }
      }
      posture->posture(interp_q);

      double cur_k = start_stiffness_ + s * (ctl.params_.posture.base_stiffness - start_stiffness_);
      double cur_w = start_weight_ + s * (ctl.params_.posture.base_weight - start_weight_);
      double cur_d = start_damping_ + s * (ctl.params_.posture.base_damping - start_damping_);
      posture->stiffness(cur_k);
      posture->weight(cur_w);
      posture->damping(cur_d);
    }
    else
    {
      posture->posture(target_q_);
      posture->stiffness(ctl.params_.posture.base_stiffness);
      posture->weight(ctl.params_.posture.base_weight);
      posture->damping(ctl.params_.posture.base_damping);
      return_ramp_active_ = false;
      mc_rtc::log::info("[HammeringInitial] Smooth return to initial posture completed.");
    }
  }
  else if(posture && !ctl.ee_jog_hold_current_pose_)
  {
    posture->stiffness(ctl.params_.posture.base_stiffness);
    posture->weight(ctl.params_.posture.base_weight);
    posture->damping(ctl.params_.posture.base_damping);
  }

  if(align_clicked_)
  {
    if(ctl.stabilizing_eval_norm < 0.25 && ctl.stabilizer_dcm_error_norm_ < 0.04)
    {
      mc_rtc::log::info("[HammeringInitial] Auto-Align triggered (auto_strike={}).", ctl.alignment_auto_strike_);
      output("ALIGN_CLICKED");
      return true;
    }
  }

  if(button_clicked_ && ctl.number_of_hits < ctl.params_.impact.max_hits)
  {
    if(ctl.stabilizing_eval_norm < 0.25 && ctl.stabilizer_dcm_error_norm_ < 0.04)
    {
      mc_rtc::log::info(
          "[HammeringInitial] Start hammering triggered (hit 1/{}, stab_eval={:.4f}, dcm_err={:.4f} m).",
          ctl.params_.impact.max_hits, ctl.stabilizing_eval_norm, ctl.stabilizer_dcm_error_norm_);
      output("BUTTON_CLICKED");
      return true;
    }
  }

  return false;
}

void HammeringInitial::attach_pre_swing_align_tasks(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HammeringTask_Torque &>(ctl_);
  const auto & frame = ctl.robot().frame(ctl.params_.hammer_head_frame);
  const sva::PTransformd cur_pose = frame.position();
  // Hold the CURRENT hammer face normal (zero snap on enable) and leave twist free
  // so the optimizer has 4 redundant DOFs instead of over-constraining the wrist.
  const Eigen::Vector3d cur_normal_world =
      (cur_pose.rotation().transpose() * ctl.normal_vector_to_align_in_hammerhead_frame).normalized();

  align_pos_task_ = std::make_shared<mc_tasks::TransformTask>(frame, 120.0, 1000.0, false, false);
  align_pos_task_->name("HammerInitialAlignPos");
  align_pos_task_->setGains(120.0, 2.0 * std::sqrt(120.0));
  Eigen::Vector6d dw;
  dw << 0.0, 0.0, 0.0, 1.0, 1.0, 1.0;
  align_pos_task_->dimWeight(dw);
  align_pos_task_->target(cur_pose);
  ctl.solver().addTask(align_pos_task_);

  align_primary_ori_task_ = std::make_shared<mc_tasks::VectorOrientationTask>(
      frame, ctl.normal_vector_to_align_in_hammerhead_frame);
  align_primary_ori_task_->name("HammerInitialAlignPrimaryOri");
  align_primary_ori_task_->targetVector(cur_normal_world);
  align_primary_ori_task_->weight(500.0);
  align_primary_ori_task_->stiffness(ctl.params_.vector_orientation.stiffness);
  align_primary_ori_task_->damping(ctl.params_.vector_orientation.damping);
  ctl.solver().addTask(align_primary_ori_task_);
}

void HammeringInitial::detach_pre_swing_align_tasks(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HammeringTask_Torque &>(ctl_);
  if(align_pos_task_)
  {
    ctl.solver().removeTask(align_pos_task_);
    align_pos_task_.reset();
  }
  if(align_primary_ori_task_)
  {
    ctl.solver().removeTask(align_primary_ori_task_);
    align_primary_ori_task_.reset();
  }
}

void HammeringInitial::apply_align_posture_gains(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HammeringTask_Torque &>(ctl_);
  auto posture = ctl.getPostureTask(ctl.robot().name());
  if(!posture) return;
  posture->posture(ctl.robot().mbc().q);
  Eigen::VectorXd dimW = posture->dimWeight();
  dimW.setOnes();
  const auto & robot = ctl.robot();
  const auto dofOffset = robot.mb().joint(0).dof();
  const double w = std::max(1e-4, ctl.params_.posture.arm_nullspace_weight);
  std::vector<tasks::qp::JointGains> jgs;
  for(const auto & jname : ctl.mobility_active_joints())
  {
    if(robot.hasJoint(jname))
    {
      const int jIdx = static_cast<int>(robot.jointIndexByName(jname));
      const auto & joint = robot.mb().joint(jIdx);
      if(joint.dof() != 6)
      {
        const int dofIdx = robot.mb().jointPosInDof(jIdx) - dofOffset;
        dimW.segment(dofIdx, joint.dof()).setConstant(w);
      }
      jgs.emplace_back(jname, ctl.params_.posture.arm_nullspace_stiffness, ctl.params_.posture.arm_nullspace_damping);
    }
  }
  posture->dimWeight(dimW);
  posture->jointGains(ctl.solver(), jgs);
}

void HammeringInitial::apply_ee_jog_posture_gains(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HammeringTask_Torque &>(ctl_);
  auto posture = ctl.getPostureTask(ctl.robot().name());
  if(!posture) return;
  posture->posture(ctl.robot().mbc().q);
  Eigen::VectorXd dimW = posture->dimWeight();
  dimW.setOnes();
  const auto & robot = ctl.robot();
  const auto dofOffset = robot.mb().joint(0).dof();
  std::vector<tasks::qp::JointGains> jgs;
  for(const auto & jname : ctl.left_arm_joints_)
  {
    if(robot.hasJoint(jname))
    {
      const int jIdx = static_cast<int>(robot.jointIndexByName(jname));
      const auto & joint = robot.mb().joint(jIdx);
      if(joint.dof() > 0 && joint.dof() != 6)
      {
        const int dofIdx = robot.mb().jointPosInDof(jIdx) - dofOffset;
        if(dofIdx >= 0 && dofIdx + joint.dof() <= dimW.size())
        {
          dimW.segment(dofIdx, joint.dof()).setConstant(0.05);
        }
      }
      jgs.emplace_back(jname, 4.0, 4.0);
    }
  }
  posture->dimWeight(dimW);
  posture->jointGains(ctl.solver(), jgs);
}

void HammeringInitial::enable_pre_swing_align(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HammeringTask_Torque &>(ctl_);
  return_ramp_active_ = false;
  ctl.initial_return_ramp_active_ = false;
  ctl.ee_jog_hold_current_pose_ = true;
  ee_align_mode_active_ = false;

  if(!ctl.ee_jog_enabled_)
  {
    attach_pre_swing_align_tasks(ctl_);
    apply_align_posture_gains(ctl_);
  }

  pre_swing_align_active_ = true;
  mc_rtc::log::info("[HammeringInitial] Pre-swing mobility posture alignment ENABLED.");
}

void HammeringInitial::disable_pre_swing_align(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HammeringTask_Torque &>(ctl_);
  detach_pre_swing_align_tasks(ctl_);
  ee_align_mode_active_ = false;

  if(ctl.ee_jog_enabled_ && ctl.ee_jog_task_)
  {
    Eigen::Vector6d ee_dimW;
    ee_dimW << 0.3, 0.3, 0.3, 1.0, 1.0, 1.0;
    ctl.ee_jog_task_->dimWeight(ee_dimW);
    apply_ee_jog_posture_gains(ctl_);
  }
  else
  {
    auto posture = ctl.getPostureTask(ctl.robot().name());
    if(posture)
    {
      posture->posture(ctl.robot().mbc().q);
      Eigen::VectorXd dimW = posture->dimWeight();
      dimW.setOnes();
      posture->dimWeight(dimW);
      std::vector<tasks::qp::JointGains> jgs;
      for(const auto & jname : ctl.mobility_active_joints())
      {
        if(ctl.robot().hasJoint(jname))
        {
          jgs.emplace_back(jname, ctl.params_.posture.base_stiffness, ctl.params_.posture.base_damping);
        }
      }
      posture->jointGains(ctl.solver(), jgs);
    }
  }

  pre_swing_align_active_ = false;
  mc_rtc::log::info("[HammeringInitial] Pre-swing mobility posture alignment DISABLED (holding converged pose).");
}

void HammeringInitial::teardown(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HammeringTask_Torque &>(ctl_);
  if(pre_swing_align_active_)
  {
    disable_pre_swing_align(ctl_);
  }
  ctl.pre_swing_posture_align_enabled_ = false;
  ctl.in_initial_state_ = false;
  ctl.initial_return_ramp_active_ = false;
}

EXPORT_SINGLE_STATE("HammeringInitial", HammeringInitial)

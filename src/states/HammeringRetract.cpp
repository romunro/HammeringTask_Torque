#include "HammeringRetract.h"
#include "../HammeringTask_Torque.h"
#include <mc_rtc/logging.h>
#include <algorithm>
#include <cmath>

void HammeringRetract::configure(const mc_rtc::Configuration & /*config*/)
{
  // Configuration is managed by global ControllerParams loader
}

void HammeringRetract::start(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HammeringTask_Torque &>(ctl_);

  total_time_elapsed_ = 0.0;
  settle_timer_ = 0.0;
  unload_vel_filtered_ = 0.0;
  reached_retract_ = false;

  // Keep Stop button available during Retract so user can abort a multi-hit sequence cleanly
  ctl.gui()->addElement({}, mc_rtc::gui::Button(ctl.params_.stop_hammering_button_name, [&ctl]() {
    ctl.sequence_stop_requested_ = true;
    mc_rtc::log::info("[HammeringRetract] Stop hammering clicked; will return to idle after retract.");
  }));

  // Only relax left-arm joints in posture nullspace so legs/torso & LIPM stabilizer remain fully authoritative
  auto posture = ctl.getPostureTask(ctl.robot().name());
  if(posture)
  {
    posture->posture(ctl.robot().mbc().q);
    Eigen::VectorXd dimW = posture->dimWeight();
    dimW.setOnes();
    auto dofOffset = ctl.robot().mb().joint(0).dof();
    for(const auto & jname : ctl.left_arm_joints_)
    {
      if(ctl.robot().hasJoint(jname))
      {
        auto jIdx = static_cast<int>(ctl.robot().jointIndexByName(jname));
        const auto & joint = ctl.robot().mb().joint(jIdx);
        if(joint.dof() > 0 && joint.dof() != 6)
        {
          auto dofIdx = ctl.robot().mb().jointPosInDof(jIdx) - dofOffset;
          if(dofIdx >= 0 && dofIdx + joint.dof() <= dimW.size())
          {
            dimW.segment(dofIdx, joint.dof()).setConstant(0.01);
          }
        }
      }
    }
    posture->dimWeight(dimW);
  }

  // Anchor retract spot to nail XY (no cumulative XY drift over multiple hits) and real impact Z
  ctl.retract_impact_point = ctl.realRobot().frame(ctl.params_.hammer_head_frame).position().translation();
  Eigen::Vector3d anchor(ctl.params_.trajectory.nail_target_position.x(),
                         ctl.params_.trajectory.nail_target_position.y(),
                         ctl.retract_impact_point.z());
  Eigen::Vector3d get_away_target = anchor + ctl.params_.retract.retract_offset;

  // Maintain strike orientation smoothly so the retract spot is strike-ready for the next hit
  sva::PTransformd target_transform(ctl.strike_orientation(), get_away_target);

  transform_task_ = std::make_shared<mc_tasks::TransformTask>(
      ctl.robot().frame(ctl.params_.hammer_head_frame),
      ctl.params_.retract.transform_task_stiffness,
      ctl.params_.retract.transform_task_weight);

  double ori_w = std::clamp(ctl.params_.retract.orientation_dim_weight, 0.0, 1.0);
  Eigen::Vector6d dimW;
  dimW << ori_w, ori_w, ori_w, 1.0, 1.0, 1.0;
  transform_task_->dimWeight(dimW);
  transform_task_->target(target_transform);
  transform_task_->refAccel(sva::MotionVecd::Zero());

  if(ctl.enable_retract_compliancy)
  {
    // Drop stiffness strictly to 0.0 with pure viscous damping to absorb impact momentum with ZERO snap
    double init_k = 0.0;
    double init_d = std::max(1.0, ctl.params_.retract.initial_damping);
    transform_task_->setGains(init_k, init_d);
    ctl.retract_active_stiffness = init_k;
    ctl.retract_active_damping = init_d;
  }
  else
  {
    double target_k = ctl.params_.retract.transform_task_stiffness;
    double target_d = (ctl.params_.retract.transform_task_damping > 0.0)
                          ? ctl.params_.retract.transform_task_damping
                          : 2.0 * std::sqrt(target_k);
    transform_task_->setGains(target_k, target_d);
    ctl.retract_active_stiffness = target_k;
    ctl.retract_active_damping = target_d;
  }

  ctl.solver().addTask(transform_task_);

  mc_rtc::log::info(
      "[HammeringRetract] Compliant retract started (K: 0 -> {:.1f} over {:.2f}s) to retract spot [{:.4f}, {:.4f}, {:.4f}] "
      "(hit {}/{}).",
      ctl.params_.retract.transform_task_stiffness, ctl.params_.retract.compliant_ramp_duration,
      get_away_target.x(), get_away_target.y(), get_away_target.z(),
      ctl.number_of_hits, ctl.params_.impact.max_hits);
}

bool HammeringRetract::run(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HammeringTask_Torque &>(ctl_);
  double dt = ctl.solver().dt();
  total_time_elapsed_ += dt;

  // Smooth C1 cosine S-curve stiffness ramp from 0.0 -> target_k
  double ramp_duration = ctl.params_.retract.compliant_ramp_duration;
  if(ctl.enable_retract_compliancy && transform_task_ && ramp_duration > 0.0)
  {
    double theta = std::clamp(total_time_elapsed_ / ramp_duration, 0.0, 1.0);
    double s = 0.5 * (1.0 - std::cos(M_PI * theta));

    double target_k = ctl.params_.retract.transform_task_stiffness;
    double target_d = (ctl.params_.retract.transform_task_damping > 0.0)
                          ? ctl.params_.retract.transform_task_damping
                          : 2.0 * std::sqrt(target_k);
    double init_d = std::max(1.0, ctl.params_.retract.initial_damping);

    double current_stiffness = s * target_k;
    double current_damping = init_d + s * (target_d - init_d);
    transform_task_->setGains(current_stiffness, current_damping);

    ctl.retract_active_stiffness = current_stiffness;
    ctl.retract_active_damping = current_damping;

    // Position-control contact-unloading compliance:
    // While stiffness starts at 0.0 (zero position snap), open-loop robot() still carries downward
    // swing momentum at impact. Yield smoothly along +nail_normal whenever the hand force sensor
    // feels residual contact push or cmd is penetrating below real, preventing sustained pushing
    // into the rigid nail that would overcurrent the arm or tip the bipedal base.
    Eigen::Vector3d n = ctl.nail_normal_vector_world_frame.normalized();
    const sva::PTransformd X_0_cmd = ctl.robot().frame(ctl.params_.hammer_head_frame).position();
    Eigen::Vector3d cmd_pos = X_0_cmd.translation();
    Eigen::Vector3d real_pos = ctl.realRobot().frame(ctl.params_.hammer_head_frame).position().translation();
    double penetration = std::max(0.0, (real_pos - cmd_pos).dot(n));
    double lh_norm = ctl.realRobot().hasForceSensor("LeftHandForceSensor")
                         ? ctl.realRobot().forceSensor("LeftHandForceSensor").force().norm()
                         : 0.0;

    double v_unload_raw = 0.0;
    if(total_time_elapsed_ < 0.6 && (lh_norm > 40.0 || penetration > 0.002))
    {
      double f_excess = std::max(0.0, lh_norm - 40.0);
      v_unload_raw = std::clamp(0.002 * f_excess + 10.0 * penetration, 0.0, 0.50);
    }
    unload_vel_filtered_ = 0.5 * unload_vel_filtered_ + 0.5 * v_unload_raw;
    // Transform world-frame unloading velocity into Hammer_head frame coordinates for refVelB
    Eigen::Vector3d v_unload_body = X_0_cmd.rotation() * (unload_vel_filtered_ * n);
    transform_task_->refVelB(sva::MotionVecd(Eigen::Vector3d::Zero(), v_unload_body));
  }

  double trans_err = transform_task_ ? transform_task_->eval().tail<3>().norm() : 0.0;
  double ee_vel = ctl.hammer_tip_actual_velocity_vector.norm();

  if(!reached_retract_ && total_time_elapsed_ >= std::min(0.3, ramp_duration * 0.25))
  {
    if((trans_err < 0.025 && ee_vel < 0.06) || total_time_elapsed_ >= ctl.params_.retract.timeout)
    {
      reached_retract_ = true;
    }
  }

  if(reached_retract_)
  {
    bool more_hits = (!ctl.sequence_stop_requested_ && ctl.number_of_hits < ctl.params_.impact.max_hits);
    if(!more_hits)
    {
      mc_rtc::log::info(
          "[HammeringRetract] Retract completed (trans_err={:.4f} m, elapsed={:.2f}s, hits={}/{}). Returning to initial.",
          trans_err, total_time_elapsed_, ctl.number_of_hits, ctl.params_.impact.max_hits);
      output("STOP");
      return true;
    }

    // For multi-hit, wait until LIPM stabilizer & hammer are settled before launching next hit from retract spot
    bool stable = (ctl.stabilizing_eval_norm < 0.25 && ctl.stabilizer_dcm_error_norm_ < 0.04 && ee_vel < 0.05);
    if(stable)
    {
      settle_timer_ += dt;
    }
    else
    {
      settle_timer_ = 0.0;
    }

    double hard_timeout = ctl.params_.retract.timeout + ctl.params_.retract.settle_duration + 2.0;
    if(settle_timer_ >= ctl.params_.retract.settle_duration || total_time_elapsed_ >= hard_timeout)
    {
      mc_rtc::log::info(
          "[HammeringRetract] Retract spot stable (trans_err={:.4f} m, stab={:.4f}, dcm_err={:.4f} m). "
          "Launching next hit ({}/{}) directly from retract spot!",
          trans_err, ctl.stabilizing_eval_norm, ctl.stabilizer_dcm_error_norm_,
          ctl.number_of_hits + 1, ctl.params_.impact.max_hits);
      output("NEXT_HIT");
      return true;
    }
  }

  return false;
}

void HammeringRetract::teardown(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HammeringTask_Torque &>(ctl_);
  ctl.gui()->removeElement({}, ctl.params_.stop_hammering_button_name);

  if(transform_task_)
  {
    ctl.solver().removeTask(transform_task_);
    transform_task_.reset();
  }

  auto posture = ctl.getPostureTask(ctl.robot().name());
  if(posture)
  {
    Eigen::VectorXd dimW = posture->dimWeight();
    dimW.setOnes();
    posture->dimWeight(dimW);
    posture->posture(ctl.robot().mbc().q);
  }

  ctl.retract_active_stiffness = 0.0;
  ctl.retract_active_damping = 0.0;
  mc_rtc::log::info("[HammeringRetract] Retract completed and task removed.");
}

EXPORT_SINGLE_STATE("HammeringRetract", HammeringRetract)

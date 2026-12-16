#include "HammeringAlignMeasure.h"
#include "../HammeringTask_Torque.h"
#include <mc_rtc/logging.h>
#include <algorithm>

void HammeringAlignMeasure::configure(const mc_rtc::Configuration &)
{
}

void HammeringAlignMeasure::start(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HammeringTask_Torque &>(ctl_);
  ctl.set_sag_compensation_active(false);
  elapsed_ = 0.0;
  capture_duration_ = std::max(0.04, ctl.params_.alignment.impulse_window_ms * 1e-3 + 0.020);

  // Zero-stiffness, damped velocity hold at full weight (never call weight() after addTask() in TVM)
  hold_task_ = std::make_shared<mc_tasks::TransformTask>(
      ctl.robot().frame(ctl.params_.hammer_head_frame), 0.0, 500.0);
  hold_task_->name("align_measure_hold");
  hold_task_->damping(ctl.params_.retract.v_plus_damping);
  hold_task_->target(ctl.robot().frame(ctl.params_.hammer_head_frame).position());
  hold_task_->refVelB(sva::MotionVecd::Zero());
  hold_task_->refAccel(sva::MotionVecd::Zero());
  ctl.solver().addTask(hold_task_);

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
}

bool HammeringAlignMeasure::run(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HammeringTask_Torque &>(ctl_);
  elapsed_ += ctl.solver().dt();

  // Check for user stop request - exit immediately without applying target update
  if(ctl.sequence_stop_requested_)
  {
    mc_rtc::log::info("[HammeringAlignMeasure] User stop requested, exiting immediately");
    output("MEASURED");
    return true;
  }

  // Continue streaming samples into the ring buffer across the impact peak
  ctl.push_alignment_wrench_sample(ctl.total_time_elapsed);

  if(elapsed_ >= capture_duration_)
  {
    const double pre_v_xy = ctl.pre_impact_tip_vel_xy_.norm();
    if(pre_v_xy > ctl.params_.alignment.max_impact_lateral_vel)
    {
      ctl.last_alignment_est_ = hammer_alignment::AlignmentEstimate{};
      ctl.last_alignment_update_ = hammer_alignment::AlignmentUpdateResult{};
      ctl.alignment_tap_index_++;
      mc_rtc::log::warning(
          "[HammeringAlignMeasure] Tap {}/{} REJECTED by vx/vy gate: pre-impact |v_xy|={:.4f} m/s > max {:.4f} m/s "
          "(vx={:+.4f}, vy={:+.4f}). Target unchanged.",
          ctl.alignment_tap_index_, ctl.params_.alignment.max_probe_taps,
          pre_v_xy, ctl.params_.alignment.max_impact_lateral_vel,
          ctl.pre_impact_tip_vel_xy_.x(), ctl.pre_impact_tip_vel_xy_.y());
      output("MEASURED");
      return true;
    }

    const auto cfg = ctl.build_alignment_config();
    ctl.last_alignment_est_ =
        ctl.wrench_analyzer_.compute(cfg, ctl.pre_impact_lambda_eff_, ctl.pre_impact_tip_vel_xy_);
    ctl.last_alignment_update_ = ctl.alignment_updater_.update(ctl.last_alignment_est_, cfg);

    // Apply XY correction and valid Z update
    ctl.params_.trajectory.nail_target_position.head<2>() += ctl.last_alignment_update_.target_xy_correction;
    if(ctl.last_alignment_est_.contact_detected && ctl.last_alignment_update_.target_z_new > 0.0)
    {
      ctl.params_.trajectory.nail_target_position.z() = ctl.last_alignment_update_.target_z_new;
    }
    ctl.alignment_tap_index_++;

    mc_rtc::log::info(
        "[HammeringAlignMeasure] Tap {}/{}: contact={} (src={}) | est_err=[{:.4f}, {:.4f}] m | "
        "corr=[{:.4f}, {:.4f}] m | J_m_head=[{:.4f}, {:.4f}, {:.4f}] | tan_ratio={:.3f} | converged={}",
        ctl.alignment_tap_index_, ctl.params_.alignment.max_probe_taps,
        ctl.last_alignment_est_.contact_detected, ctl.last_alignment_est_.contact_source,
        ctl.last_alignment_est_.estimated_error_xy_world.x(), ctl.last_alignment_est_.estimated_error_xy_world.y(),
        ctl.last_alignment_update_.target_xy_correction.x(), ctl.last_alignment_update_.target_xy_correction.y(),
        ctl.last_alignment_est_.J_m_head.x(), ctl.last_alignment_est_.J_m_head.y(), ctl.last_alignment_est_.J_m_head.z(),
        ctl.last_alignment_est_.tangential_force_ratio, ctl.last_alignment_update_.converged);

    output("MEASURED");
    return true;
  }

  return false;
}

void HammeringAlignMeasure::teardown(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HammeringTask_Torque &>(ctl_);
  if(hold_task_)
  {
    ctl.solver().removeTask(hold_task_);
    hold_task_.reset();
  }
  auto posture = ctl.getPostureTask(ctl.robot().name());
  if(posture)
  {
    Eigen::VectorXd dimW = posture->dimWeight();
    dimW.setOnes();
    posture->dimWeight(dimW);
    posture->posture(ctl.robot().mbc().q);
  }
}

EXPORT_SINGLE_STATE("HammeringAlignMeasure", HammeringAlignMeasure)

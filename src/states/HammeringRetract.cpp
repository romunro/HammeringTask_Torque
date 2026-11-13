#include "HammeringRetract.h"
#include "../HammeringTask_Torque.h"
#include <mc_rtc/logging.h>

void HammeringRetract::configure(const mc_rtc::Configuration & /*config*/)
{
  // Configuration is now fully managed by the global ControllerParams loader
}

void HammeringRetract::start(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HammeringTask_Torque &>(ctl_);
  
  total_time_elapsed_ = 0.0;

  auto posture = ctl.getPostureTask(ctl.robot().name());
  if(posture)
  {
    posture->stiffness(ctl.params_.retract.posture_task_stiffness);
    posture->weight(ctl.params_.retract.posture_task_weight);
    posture->damping(2.0 * std::sqrt(ctl.params_.retract.posture_task_stiffness));
  }

  // The true point of impact is where the physical hammer head is right now
  ctl.retract_impact_point = ctl.realRobot().frame(ctl.params_.hammer_head_frame).position().translation();
  
  // Calculate the target by adding the XYZ offset to the impact point
  Eigen::Vector3d get_away_target = ctl.retract_impact_point + ctl.params_.retract.retract_offset;

  // The orientation is derived from the nail frame
  Eigen::Matrix3d target_rot = sva::RotX(M_PI)
      * sva::RotY(M_PI / 2.0)
      * ctl.robots().robot(ctl.params_.nail_robot_name).frame(ctl.params_.nail_frame).position().rotation();

  // Combine target rotation and target translation properly in the world frame
  sva::PTransformd target_transform(target_rot, get_away_target);

  transform_task_ = std::make_shared<mc_tasks::TransformTask>(
      ctl.robot().frame(ctl.params_.hammer_head_frame), ctl.params_.retract.transform_task_stiffness, ctl.params_.retract.transform_task_weight);
  
  // Free orientation: only constrain XYZ so it doesn't fight joint limits
  transform_task_->dimWeight(Eigen::Vector6d(0, 0, 0, 1, 1, 1));

  // No explicit target velocity, let the physics handle it
  transform_task_->target(target_transform);
  
  if (ctl.enable_retract_compliancy)
  {
    // Start highly compliant (or pure zero stiffness if configured to 0)
    double initial_stiffness = std::min(2.0, ctl.params_.retract.transform_task_stiffness);
    double initial_damping = initial_stiffness > 0.0 ? 2.0 * std::sqrt(initial_stiffness) : 0.0;
    transform_task_->setGains(initial_stiffness, initial_damping);
    ctl.retract_active_stiffness = initial_stiffness;
    ctl.retract_active_damping = initial_damping;
  }
  else
  {
    // If compliancy is disabled, instantly snap with target stiffness
    transform_task_->setGains(ctl.params_.retract.transform_task_stiffness, 2.0 * std::sqrt(ctl.params_.retract.transform_task_stiffness));
    ctl.retract_active_stiffness = ctl.params_.retract.transform_task_stiffness;
    ctl.retract_active_damping = 2.0 * std::sqrt(ctl.params_.retract.transform_task_stiffness);
  }

  ctl.solver().addTask(transform_task_);

  mc_rtc::log::info("[HammeringRetract] Retracting hammer with offset {} to target: {}", 
                    ctl.params_.retract.retract_offset.transpose(), get_away_target.transpose());
}

bool HammeringRetract::run(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HammeringTask_Torque &>(ctl_);
  total_time_elapsed_ += ctl.solver().dt();

  // Smoothly ramp the stiffness to gently "reel in" the hammer if compliancy is enabled
  double ramp_duration = ctl.params_.retract.compliant_ramp_duration;
  if(ctl.enable_retract_compliancy && transform_task_ && total_time_elapsed_ <= ramp_duration && ramp_duration > 0.0)
  {
    double ratio = total_time_elapsed_ / ramp_duration;
    double target_k = ctl.params_.retract.transform_task_stiffness;
    double target_d = 2.0 * std::sqrt(target_k);
    double current_stiffness = 2.0 + ratio * (target_k - 2.0);
    double current_damping = 2.0 * std::sqrt(2.0) + ratio * (target_d - 2.0 * std::sqrt(2.0));
    transform_task_->setGains(current_stiffness, current_damping);
    
    ctl.retract_active_stiffness = current_stiffness;
    ctl.retract_active_damping = current_damping;
  }

  // Since orientation is freed, only check the translation error (the last 3 elements of eval())
  if(transform_task_ && (transform_task_->eval().tail<3>().norm() < 0.03 || total_time_elapsed_ >= ctl.params_.retract.timeout))
  {
    mc_rtc::log::info("[HammeringRetract] Retract completed (trans_err: {:.4f}, elapsed: {:.2f}s). Returning to idle.",
                      transform_task_->eval().tail<3>().norm(), total_time_elapsed_);
    output("STOP");
    return true;
  }

  return false;
}

void HammeringRetract::teardown(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HammeringTask_Torque &>(ctl_);
  if(transform_task_)
  {
    ctl.solver().removeTask(transform_task_);
    transform_task_.reset();
  }
  
  ctl.retract_active_stiffness = 0.0;
  ctl.retract_active_damping = 0.0;
  mc_rtc::log::info("[HammeringRetract] Retract completed and task removed.");
}

EXPORT_SINGLE_STATE("HammeringRetract", HammeringRetract)

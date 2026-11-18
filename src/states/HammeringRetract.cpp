#include "HammeringRetract.h"
#include "../HammeringTask_Torque.h"
#include <mc_rtc/logging.h>

void HammeringRetract::configure(const mc_rtc::Configuration & /*config*/)
{
  // Configuration is now fully managed by the global ControllerParams loader
}

void HammeringRetract::setup_transform_task(HammeringTask_Torque & ctl)
{
  transform_task_ = std::make_shared<mc_tasks::TransformTask>(
      ctl.robot().frame(ctl.params_.hammer_head_frame), ctl.params_.retract.transform_task_stiffness, ctl.params_.retract.transform_task_weight);
  
  // Only constrain 3D translation on transform_task_ during retract (free orientation so wrist never spins or locks up):
  Eigen::Vector6d dimW = Eigen::Vector6d::Zero();
  dimW.tail<3>().setOnes();
  transform_task_->dimWeight(dimW);
  transform_task_->target(target_transform_);

  if(ctl.enable_retract_compliancy)
  {
    // Start with low stiffness and ramp up over compliant_ramp_duration
    double initial_stiffness = 2.0;
    double initial_damping = 2.0 * std::sqrt(initial_stiffness);
    transform_task_->setGains(initial_stiffness, initial_damping);
    ctl.retract_active_stiffness = initial_stiffness;
    ctl.retract_active_damping = initial_damping;
  }
  else
  {
    double target_k = ctl.params_.retract.transform_task_stiffness;
    double target_d = ctl.params_.retract.transform_task_damping > 0.0 ? ctl.params_.retract.transform_task_damping : 2.0 * std::sqrt(target_k);
    transform_task_->setGains(target_k, target_d);
    ctl.retract_active_stiffness = target_k;
    ctl.retract_active_damping = target_d;
  }

  ctl.solver().addTask(transform_task_);

  // Restore full dimWeights to posture task and gently pull nullspace back toward stance:
  auto posture = ctl.getPostureTask(ctl.robot().name());
  if(posture)
  {
    posture->dimWeight(Eigen::VectorXd::Ones(ctl.robot().mb().nrDof()));
    if(!ctl.stance_posture_.empty())
    {
      posture->posture(ctl.stance_posture_);
    }
    else
    {
      posture->posture(ctl.robot().mbc().q);
    }
    posture->stiffness(ctl.params_.retract.posture_task_stiffness);
    posture->weight(ctl.params_.retract.posture_task_weight);
    posture->damping(2.0 * std::sqrt(ctl.params_.retract.posture_task_stiffness));

    std::vector<tasks::qp::JointGains> jgs;
    for(const auto & joint_name : ctl.mass_maximization_active_joints)
    {
      if(ctl.robot().hasJoint(joint_name))
      {
        jgs.push_back(tasks::qp::JointGains(joint_name, posture->stiffness(), posture->damping()));
      }
    }
    posture->jointGains(ctl.solver(), jgs);
  }

  mc_rtc::log::info("[HammeringRetract] Retracting hammer with offset {} to target: {}", 
                    ctl.params_.retract.retract_offset.transpose(), target_transform_.translation().transpose());
}

void HammeringRetract::start(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HammeringTask_Torque &>(ctl_);
  
  total_time_elapsed_ = 0.0;
  dwell_completed_ = false;

  // The true point of impact is where the physical hammer head is right now
  ctl.retract_impact_point = ctl.realRobot().frame(ctl.params_.hammer_head_frame).position().translation();
  
  // Calculate the target by adding the XYZ offset to the impact point
  Eigen::Vector3d get_away_target = ctl.retract_impact_point + ctl.params_.retract.retract_offset;

  // Get current hammer head orientation at impact:
  Eigen::Matrix3d target_rot = ctl.robot().frame(ctl.params_.hammer_head_frame).position().rotation();
  target_transform_ = sva::PTransformd(target_rot, get_away_target);

  // If compliant dwell duration > 0, dwell in compliant bounce mode first
  if(ctl.params_.retract.compliant_dwell_t > 0.0)
  {
    ctl.in_bounce_phase_ = true;
    mc_rtc::log::info("[HammeringRetract] Entering compliant impact dwell (t = {:.3f}s, gravity comp: {}, friction comp: OFF).",
                      ctl.params_.retract.compliant_dwell_t, ctl.enable_gravity_comp_bounce_);

    // Set posture task to compliant mode during dwell
    auto posture = ctl.getPostureTask(ctl.robot().name());
    if(posture)
    {
      posture->dimWeight(Eigen::VectorXd::Ones(ctl.robot().mb().nrDof()));
      posture->stiffness(1.0);
      posture->damping(2.0);
      posture->weight(10.0);
    }
  }
  else
  {
    ctl.in_bounce_phase_ = false;
    dwell_completed_ = true;
    setup_transform_task(ctl);
  }
}

bool HammeringRetract::run(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HammeringTask_Torque &>(ctl_);
  total_time_elapsed_ += ctl.solver().dt();

  // Phase 1: Compliant Dwell (Bounce observation)
  if(!dwell_completed_)
  {
    if(total_time_elapsed_ >= ctl.params_.retract.compliant_dwell_t)
    {
      dwell_completed_ = true;
      ctl.in_bounce_phase_ = false;
      mc_rtc::log::info("[HammeringRetract] Compliant impact dwell completed ({:.3f}s). Beginning hammer retraction.",
                        total_time_elapsed_);
      setup_transform_task(ctl);
    }
    return false;
  }

  // Phase 2: Retraction (with optional compliant bounce ramp)
  double retract_time = total_time_elapsed_ - ctl.params_.retract.compliant_dwell_t;
  double ramp_duration = ctl.params_.retract.compliant_ramp_duration;
  if(ctl.enable_retract_compliancy && transform_task_ && retract_time <= ramp_duration && ramp_duration > 0.0)
  {
    double ratio = retract_time / ramp_duration;
    double target_k = ctl.params_.retract.transform_task_stiffness;
    double target_d = ctl.params_.retract.transform_task_damping;
    double current_stiffness = 2.0 + ratio * (target_k - 2.0);
    double current_damping = 2.0 * std::sqrt(2.0) + ratio * (target_d - 2.0 * std::sqrt(2.0));
    transform_task_->setGains(current_stiffness, current_damping);
    
    ctl.retract_active_stiffness = current_stiffness;
    ctl.retract_active_damping = current_damping;
  }

  // Since orientation is freed, only check the translation error (the last 3 elements of eval())
  if(transform_task_ && (transform_task_->eval().tail<3>().norm() < 0.03 || total_time_elapsed_ >= (ctl.params_.retract.timeout + ctl.params_.retract.compliant_dwell_t)))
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
  ctl.in_bounce_phase_ = false;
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

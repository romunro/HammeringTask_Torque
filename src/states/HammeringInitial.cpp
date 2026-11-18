#include "HammeringInitial.h"
#include "../HammeringTask_Torque.h"
#include <mc_rtc/logging.h>

void HammeringInitial::configure(const mc_rtc::Configuration &)
{
}

void HammeringInitial::start(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HammeringTask_Torque &>(ctl_);

  button_clicked_ = false;
  ctl.impulsive_constraint_flag = false;
  ctl.impact_detected = false;
  ctl.params_.impulse.activation_height = 0.0;
  total_time_elapsed_ = 0.0;

  // Re-add start hammering button
  ctl.gui()->addElement({}, mc_rtc::gui::Button("Start hammering", [this, &ctl]() {
    button_clicked_ = true;
    if(ctl.number_of_hits >= ctl.params_.impact.max_hits)
    {
      ctl.number_of_hits = 0;
    }
  }));

  auto posture = ctl.getPostureTask(ctl.robot().name());
  if(posture)
  {
    posture->dimWeight(Eigen::VectorXd::Ones(ctl.robot().mb().nrDof()));
    posture->resetJointsSelector(ctl.solver());
    if(!ctl.stance_posture_.empty())
    {
      posture->posture(ctl.stance_posture_);
    }
    else
    {
      posture->target(ctl.robot().module().stance());
      ctl.stance_posture_ = posture->posture();
    }
    // Capture the starting stiffness and weight so we can ramp them smoothly
    start_stiffness_ = posture->stiffness();
    start_weight_ = posture->weight();
  }

  mc_rtc::log::info("[HammeringInitial] Entered idle state, waiting for trigger.");
}

bool HammeringInitial::run(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HammeringTask_Torque &>(ctl_);
  total_time_elapsed_ += ctl.solver().dt();

  // Smoothly ramp the posture task back to its high stiffness standard posture
  auto posture = ctl.getPostureTask(ctl.robot().name());
  if(posture)
  {
    if(ctl.ee_jog_enabled_)
    {
      // When jogging is active, do NOT fight the jog task with high posture stiffness/weight!
      posture->stiffness(1.0);
      posture->weight(1.0);
      posture->damping(2.0);
    }
    else
    {
      double ramp_duration = ctl.params_.posture.return_ramp_duration;
      if(ramp_duration > 0.0 && total_time_elapsed_ <= ramp_duration)
      {
        double ratio = total_time_elapsed_ / ramp_duration;
        double current_stiffness = start_stiffness_ + ratio * (ctl.params_.posture.base_stiffness - start_stiffness_);
        double current_weight = start_weight_ + ratio * (ctl.params_.posture.base_weight - start_weight_);
        posture->stiffness(current_stiffness);
        posture->weight(current_weight);
        posture->damping(2.0 * std::sqrt(current_stiffness));
      }
      else
      {
        posture->stiffness(ctl.params_.posture.base_stiffness);
        posture->weight(ctl.params_.posture.base_weight);
        posture->damping(ctl.params_.posture.base_damping);
      }
    }
  }

  if(button_clicked_ && ctl.number_of_hits < ctl.params_.impact.max_hits)
  {
    mc_rtc::log::info("[HammeringInitial] Start hammering triggered");
    output("BUTTON_CLICKED");
    return true;
  }

  return false;
}

void HammeringInitial::teardown(mc_control::fsm::Controller & ctl_)
{
  ctl_.gui()->removeElement({}, "Start hammering");
}

EXPORT_SINGLE_STATE("HammeringInitial", HammeringInitial)

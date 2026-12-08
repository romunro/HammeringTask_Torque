#pragma once

#include <mc_control/fsm/State.h>
#include <mc_tasks/TransformTask.h>
#include <memory>

struct HammeringRetract : mc_control::fsm::State
{
  void configure(const mc_rtc::Configuration & config) override;
  void start(mc_control::fsm::Controller & ctl) override;
  bool run(mc_control::fsm::Controller & ctl) override;
  void teardown(mc_control::fsm::Controller & ctl) override;

private:
  std::shared_ptr<mc_tasks::TransformTask> transform_task_;
  double total_time_elapsed_ = 0.0;
  double settle_timer_ = 0.0;
  double unload_vel_filtered_ = 0.0;
  bool reached_retract_ = false;
};

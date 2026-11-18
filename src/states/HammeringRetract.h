#pragma once

#include <mc_control/fsm/State.h>
#include <mc_tasks/TransformTask.h>
#include <SpaceVecAlg/SpaceVecAlg>
#include <memory>

class HammeringTask_Torque;

struct HammeringRetract : mc_control::fsm::State
{
  void configure(const mc_rtc::Configuration & config) override;
  void start(mc_control::fsm::Controller & ctl) override;
  bool run(mc_control::fsm::Controller & ctl) override;
  void teardown(mc_control::fsm::Controller & ctl) override;

private:
  void setup_transform_task(HammeringTask_Torque & ctl);

  std::shared_ptr<mc_tasks::TransformTask> transform_task_;
  double total_time_elapsed_ = 0.0;
  bool dwell_completed_ = false;
  sva::PTransformd target_transform_;
};

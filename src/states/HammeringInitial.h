#pragma once

#include <mc_control/fsm/State.h>
#include <vector>

struct HammeringInitial : mc_control::fsm::State
{
  void configure(const mc_rtc::Configuration & config) override;
  void start(mc_control::fsm::Controller & ctl) override;
  bool run(mc_control::fsm::Controller & ctl) override;
  void teardown(mc_control::fsm::Controller & ctl) override;

private:
  bool button_clicked_ = false;
  bool align_clicked_ = false;
  double total_time_elapsed_ = 0.0;
  double ramp_elapsed_ = 0.0;
  bool return_ramp_active_ = false;
  std::vector<std::vector<double>> start_q_;
  std::vector<std::vector<double>> target_q_;
  double start_stiffness_ = 1.0;
  double start_weight_ = 5.0;
  double start_damping_ = 15.0;
};

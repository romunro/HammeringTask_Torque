#pragma once

#include <mc_control/fsm/State.h>
#include <mc_tasks/TransformTask.h>
#include <mc_tasks/VectorOrientationTask.h>
#include <memory>
#include <vector>

struct HammeringInitial : mc_control::fsm::State
{
  void configure(const mc_rtc::Configuration & config) override;
  void start(mc_control::fsm::Controller & ctl) override;
  bool run(mc_control::fsm::Controller & ctl) override;
  void teardown(mc_control::fsm::Controller & ctl) override;

private:
  void enable_pre_swing_align(mc_control::fsm::Controller & ctl);
  void disable_pre_swing_align(mc_control::fsm::Controller & ctl);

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

  // Pre-swing composite mobility alignment mode (holds current Hammer_head pos + face normal while optimizing nullspace)
  void attach_pre_swing_align_tasks(mc_control::fsm::Controller & ctl);
  void detach_pre_swing_align_tasks(mc_control::fsm::Controller & ctl);
  void apply_align_posture_gains(mc_control::fsm::Controller & ctl);
  void apply_ee_jog_posture_gains(mc_control::fsm::Controller & ctl);
  bool pre_swing_align_active_ = false;
  bool ee_align_mode_active_ = false;
  std::shared_ptr<mc_tasks::TransformTask> align_pos_task_;
  std::shared_ptr<mc_tasks::VectorOrientationTask> align_primary_ori_task_;
};

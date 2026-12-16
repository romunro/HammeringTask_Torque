#pragma once

#include <mc_control/fsm/State.h>
#include <mc_tasks/TransformTask.h>
#include <mc_tasks/VectorOrientationTask.h>
#include <mc_trajectory/BSpline.h>
#include <ndcurves/curve_constraint.h>
#include <Eigen/Core>
#include <memory>
#include <vector>

struct HammeringAlignProbe : mc_control::fsm::State
{
  void configure(const mc_rtc::Configuration & config) override;
  void start(mc_control::fsm::Controller & ctl) override;
  bool run(mc_control::fsm::Controller & ctl) override;
  void teardown(mc_control::fsm::Controller & ctl) override;

private:
  // Pure open-loop B-spline reference (never modified by feedback) + separate TransformTask QP control input.
  std::unique_ptr<mc_trajectory::BSpline> bspline_;
  std::shared_ptr<mc_tasks::TransformTask> transform_task_;
  std::shared_ptr<mc_tasks::VectorOrientationTask> vector_orientation_task_;
  std::shared_ptr<mc_tasks::VectorOrientationTask> secondary_orientation_task_;
  ndcurves::curve_constraints<Eigen::Vector3d> curve_constraints_;

  Eigen::Vector3d nail_point_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d approach_waypoint_ = Eigen::Vector3d::Zero();
  Eigen::Matrix3d strike_rot_ = Eigen::Matrix3d::Identity();
  std::vector<Eigen::Vector3d> sampled_trajectory_;
  Eigen::Vector3d lh_ema_force_ = Eigen::Vector3d::Zero();
  bool lh_ema_initialized_ = false;
  double total_time_elapsed_ = 0.0;
  bool downswing_detected_ = false;
  bool stop_ = false;
};

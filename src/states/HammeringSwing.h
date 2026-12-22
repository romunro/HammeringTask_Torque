#pragma once

#include <mc_control/fsm/State.h>
#include <mc_tasks/TransformTask.h>
#include <mc_tasks/VectorOrientationTask.h>
#include <mc_trajectory/BSpline.h>
#include <ndcurves/curve_constraint.h>
#include <RBDyn/MultiBodyConfig.h>
#include <memory>
#include <vector>

struct HammeringSwing : mc_control::fsm::State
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
  Eigen::Vector3d end_point_ = Eigen::Vector3d::Zero();
  Eigen::Matrix3d strike_rot_ = Eigen::Matrix3d::Identity();
  std::vector<Eigen::Vector3d> sampled_trajectory_;

  // WS-2: vertical approach waypoint (nail_point_ + n_world * approach_waypoint_height);
  // zero when enable_vertical_approach == false. Logged as bspline_approach_waypoint.
  Eigen::Vector3d approach_waypoint_ = Eigen::Vector3d::Zero();

  double total_time_elapsed_ = 0.0;
  bool downswing_detected_ = false;
  bool stop_ = false;
  double last_arm_nullspace_weight_ = -1.0;
  double last_arm_nullspace_stiffness_ = -1.0;
  double last_arm_nullspace_damping_ = -1.0;
  bool last_include_torso_joints_ = false;

  // Smooth C1 cosine ramp from q_start -> q*_impact (completes before final vertical descent)
  bool posture_ramp_active_ = false;
  double posture_ramp_duration_ = 0.0;
  std::vector<std::vector<double>> posture_q_start_;
  std::vector<std::vector<double>> posture_q_target_;

  // Peak sensor readings tracked during downswing for impact reporting
  Eigen::Vector3d peak_lh_force_vec_ = Eigen::Vector3d::Zero();
  double peak_lh_force_norm_ = 0.0;
  Eigen::Vector3d peak_bertec_force_vec_ = Eigen::Vector3d::Zero();
  double peak_bertec_force_norm_ = 0.0;

  const std::vector<std::string> mass_maximization_active_joints = {
      "LSC", "LSP", "LSR", "LSY", "LEP", "LWRY", "LWRR", "LWRP", "LHDY"
  };

  Eigen::VectorXd _gradient_of_m;
  rbd::MultiBodyConfig _new_mbc;

  void apply_arm_nullspace_gains(mc_control::fsm::Controller & ctl);
  void add_logs(mc_control::fsm::Controller & ctl);
  void rm_logs(mc_control::fsm::Controller & ctl);
  const double compute_effective_mass_with_mbc(rbd::MultiBodyConfig mbc,
                                              mc_control::fsm::Controller & ctl_,
                                              const Eigen::Vector3d & normal_vector) const;
  Eigen::VectorXd compute_emass_gradient_backward_difference_mbc(const rbd::MultiBodyConfig & mbc,
                                                                mc_control::fsm::Controller & ctl_,
                                                                const Eigen::Vector3d & normal_vector,
                                                                const std::vector<std::string> & active_joints) const;
};

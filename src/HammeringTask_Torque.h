#pragma once

#include <mc_control/mc_controller.h>
#include <mc_control/fsm/Controller.h>
#include <mc_rtc/gui/plot.h>

#include <mc_solver/DynamicsConstraint.h>
#include <mc_solver/ContactConstraint.h>
#include <mc_solver/CompoundJointConstraint.h>
#include <mc_solver/ImpulseConstraint.h>
#include <mc_solver/PeakTorqueConstraint.h>
#include <mc_tasks/PostureTask.h>
#include <mc_tasks/TransformTask.h>
#include <ndcurves/curve_constraint.h>

#include <mc_tasks/lipm_stabilizer/StabilizerTask.h>
#include <mc_tasks/lipm_stabilizer/Contact.h>
#include <mc_filter/LowPass.h>
#include <mc_joystick_plugin/joystick_inputs.h>
#include <RBDyn/Jacobian.h>
#include <RBDyn/FD.h>
#include <RBDyn/Coriolis.h>

#include <vector>
#include <string>
#include <memory>
#include <functional>
#include "api.h"
#include "Parameters.h"
#include "HammerImuSubscriber.h"
#include "alignment/AlignmentTypes.h"
#include "alignment/ImpactWrenchAnalyzer.h"
#include "alignment/AlignmentUpdater.h"
#include "alignment/SimNailSensor.h"
#include "mobility/MobilityOptimizerWorker.h"

typedef Eigen::Vector3d Point;
typedef Point point_t;
typedef ndcurves::curve_constraints<point_t> curve_constraints_t;

#include <Tasks/QPTasks.h>

struct HammeringTask_Torque_DLLAPI HammeringTask_Torque : public mc_control::fsm::Controller
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  HammeringTask_Torque(mc_rbdyn::RobotModulePtr rm, double dt, const mc_rtc::Configuration & config);

  bool run() override;
  void reset(const mc_control::ControllerResetData & reset_data) override;

  void load_parameters();
  void apply_parameters();
  void init_peak_torque_constraint();
  void add_logs();
  void addToGUI();
  void export_impact_prediction_data(const std::string & custom_path = "");

  int get_dof(const std::string & jname) const;
  double compute_effective_mass_with_mbc(rbd::MultiBodyConfig mbc,
                                         mc_control::fsm::Controller & ctl_,
                                         const Eigen::Vector3d & normal_vector);
  double compute_effective_mass_d_with_mbc(rbd::MultiBodyConfig mbc,
                                           mc_control::fsm::Controller & ctl_,
                                           const Eigen::Vector3d & normal_vector,
                                           double effective_mass);
  Eigen::Matrix3d compute_hammer_mobility(const rbd::MultiBodyConfig & mbc);
  Eigen::Matrix3d compute_hammer_lambda_eff(const rbd::MultiBodyConfig & mbc);

  std::vector<std::string> mobility_active_joints() const;
  void update_mobility_telemetry(double dt);
  void apply_mobility_posture_step(double dt, double step_gain_override = -1.0);
  void set_mobility_ellipsoid_visible(bool visible);
  double compute_q_star_tracking_err_inf() const;
  Eigen::VectorXd active_joints_q_actual() const;

  // 6-DOF End-Effector Tracker (Nail Finding)
  void enable_ee_jog(bool enable);
  void update_ee_jog_interpolation(double dt);
  void update_ee_jog_joystick(double dt);
  Eigen::Matrix3d strike_orientation() const;
  void move_ee_to_retract_spot();
  void request_smooth_return_to_initial();

  // Configuration parameters (leading, loaded from YAML)
  ControllerParams params_;
  mc_rtc::Configuration config_;

  // 6-DOF End-Effector Jogging & Targeting Controls
  std::shared_ptr<mc_tasks::TransformTask> ee_jog_task_;
  sva::PTransformd ee_jog_target_pose_ = sva::PTransformd::Identity();
  sva::PTransformd ee_jog_active_pose_ = sva::PTransformd::Identity();
  bool ee_jog_enabled_ = false;
  bool ee_jog_hold_current_pose_ = false;
  bool return_to_initial_requested_ = false;
  bool start_hammering_requested_ = false;
  bool start_align_requested_ = false;
  std::vector<Eigen::Vector3d> sampled_bspline_trajectory_;
  // Critically damped: D = 2*sqrt(K) with K = 120 -> D ~= 21.91 (WS-1 tuning)
  double ee_jog_stiffness_ = 120.0;
  double ee_jog_damping_ = 21.9089; // 2 * sqrt(120.0), critical damping
  double ee_jog_weight_ = 800.0;
  double ee_jog_max_linear_vel_ = 0.08;  // 8 cm/s (humanoid-safe)
  double ee_jog_max_angular_vel_ = 0.35; // ~20 deg/s
  Eigen::Vector3d ee_jog_min_bounds_ = {0.10, -0.20, 0.55};
  Eigen::Vector3d ee_jog_max_bounds_ = {0.75, 0.75, 1.50};

  // Joystick EE jogging & shortcuts (mc_joystick_plugin)
  std::function<Eigen::Vector2d(joystickAnalogicInputs)> joystick_stick_func_;
  std::function<bool(joystickButtonInputs)> joystick_button_func_;
  std::function<bool(joystickButtonInputs)> joystick_button_event_func_;
  std::function<double(joystickAnalogicInputs)> joystick_trigger_func_;
  double joystick_idle_time_ = 0.0;
  bool joystick_snap_back_pending_ = false;
  bool joystick_active_command_ = false;
  bool joystick_dpad_up_prev_ = false;
  bool joystick_dpad_down_prev_ = false;

  // Initial & held posture snapshots
  std::vector<std::vector<double>> saved_initial_posture_;
  std::vector<std::vector<double>> hold_posture_;

  // Frame alignments
  const Eigen::Vector3d normal_vector_to_align_in_hammerhead_frame = {1, 0, 0};
  const Eigen::Vector3d secondary_axis_in_hammerhead_frame = {0, 1, 0};
  const Eigen::Vector3d normal_vector_nail_frame = {0, 0, 1};
  Eigen::Matrix3d nail_rot = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d last_swing_strike_orientation_ = Eigen::Matrix3d::Identity();
  bool has_last_swing_orientation_ = false;
  Eigen::Vector3d nail_normal_vector_world_frame = {0, 0, 0};
  Eigen::Matrix6d P_n = Eigen::Matrix6d::Zero();
  double retract_active_stiffness = 0.0;
  double retract_active_damping = 0.0;
  double retract_v_plus_vn_minus = 0.0;
  double retract_v_plus_vn_plus = 0.0;
  double retract_v_plus_active_scale = 0.0;
  Eigen::Vector3d retract_impact_point = Eigen::Vector3d::Zero();

  // Runtime State
  bool impact_detected = false;
  bool impulsive_constraint_flag = false;
  bool bspline_active_ = false;
  bool sequence_stop_requested_ = false;
  bool in_initial_state_ = false;
  // Mirrors HammeringInitial::return_ramp_active_ for task-inventory logging (WS-1)
  bool initial_return_ramp_active_ = false;

  int trajectories_executed = 0;
  int number_of_hits = 0;
  double total_time_elapsed = 0.0;

  // Bertec Force Plate & Dual-Sensor Impact Telemetry
  sva::ForceVecd bertec_wrench_ = sva::ForceVecd::Zero();
  bool bertec_verified_ = false;
  bool bertec_connected_ = false;
  bool sim_bertec_from_hand_ = false;
  bool bertec_triggered_last_hit_ = false;
  double last_bertec_impact_z_ = 0.0;
  std::string swing_exit_reason_ = "idle";
  Eigen::Vector3d last_impact_lh_force_vec_ = Eigen::Vector3d::Zero();
  double last_impact_lh_force_norm_ = 0.0;
  Eigen::Vector3d last_impact_bertec_force_vec_ = Eigen::Vector3d::Zero();
  double last_impact_bertec_force_norm_ = 0.0;

  // Hammer-mounted ROS2 IMU telemetry (logging only; not used for swing exit yet)
  std::unique_ptr<HammerImuSubscriber> hammer_imu_sub_;
  HammerImuSample hammer_imu_sample_;
  double hammer_imu_age_ms_ = -1.0;
  bool hammer_imu_stale_ = true;
  bool hammer_imu_verified_ = false;

  // Safety telemetry
  double max_arm_tracking_error_ = 0.0;
  double max_arm_motor_current_ = 0.0;

  // Telemetry & Logs
  double effective_mass = 0.0;
  double effective_mass_d = 0.0;

  Eigen::Vector3d hammer_tip_actual_velocity_vector = {0, 0, 0};
  Eigen::Vector3d hammer_tip_actual_position_vector = {0, 0, 0};
  Eigen::Vector3d hammer_tip_actual_position_vector_realrobot = {0, 0, 0};
  Eigen::Vector3d hammer_tip_position_observer_error = {0, 0, 0};
  Eigen::Vector3d floating_base_position_observer_error = {0, 0, 0};

  Eigen::Vector3d hammer_tip_reference_velocity_vector = {0, 0, 0};
  Eigen::Vector3d hammer_tip_reference_position_vector = {0, 0, 0};
  double projected_momentum_of_hammer_tip = 0.0;
  double vector_orientation_error = 0.0;
  double vector_orientation_active_weight_ = 0.0;

  std::vector<double> qd;
  Eigen::VectorXd qdm;
  mc_filter::LowPass<Eigen::VectorXd> qd_filter_{0.005, 0.03183};
  mc_filter::LowPass<Eigen::VectorXd> qdm_filter_{0.005, 0.03183};
  mc_filter::LowPass<Eigen::VectorXd> tau_imp_derivate_filter_{0.005, 0.03183};
  mc_filter::LowPass<Eigen::VectorXd> tau_imp_derivate_qp_filter_{0.005, 0.03183};
  mc_filter::LowPass<Eigen::VectorXd> tau_imp_derivate_act_filter_{0.005, 0.03183};
  mc_filter::LowPass<Eigen::VectorXd> tau_imp_derivate_num_filter_{0.005, 0.03183};
  double filter_cutoff_period_ = 0.03183;
  Eigen::VectorXd qd_previous;
  Eigen::VectorXd tau_imp_true_speed;
  Eigen::VectorXd tau_imp_true_force;
  Eigen::VectorXd tau_imp;
  Eigen::VectorXd tau_imp_act;
  Eigen::VectorXd tau_imp_previous;
  Eigen::VectorXd tau_imp_derivate;
  Eigen::VectorXd tau_imp_derivate_qp;
  Eigen::VectorXd tau_imp_derivate_act;
  Eigen::VectorXd tau_imp_derivate_num;
  Eigen::VectorXd tau_imp_derivate_low_limit;
  Eigen::VectorXd tau_imp_derivate_high_limit;
  Eigen::VectorXd end_effector_velocity;

  double stabilizing_eval_norm = 0.0;
  double stabilizing_speed_norm = 0.0;
  double stabilizer_dcm_error_norm_ = 0.0;
  double stabilizer_zmp_error_norm_ = 0.0;
  Eigen::Vector3d nominal_com_ = Eigen::Vector3d::Zero();
  int zero_imu_ticks_ = 0;
  bool zero_imu_warned_ = false;

  // Solver constraints & tasks
  std::unique_ptr<mc_solver::DynamicsConstraint> dynamicsConstraint;
  std::unique_ptr<mc_solver::CompoundJointConstraint> compoundJointConstraint;
  std::unique_ptr<mc_solver::ImpulseConstraint> impulseConstraint;
  std::unique_ptr<mc_solver::PeakTorqueConstraint> peakTorqueConstraint;
  bool peak_torque_cbf_active = false;
  std::unique_ptr<mc_solver::ContactConstraint> contactConstraintSet;
  std::shared_ptr<mc_tasks::lipm_stabilizer::StabilizerTask> stabilizerTask;
  mc_rbdyn::lipm_stabilizer::StabilizerConfiguration stabiConf;

  // Cached RBDyn kinematics/dynamics helpers (avoid per-tick heap allocations)
  std::unique_ptr<rbd::Jacobian> hammer_jac_;
  std::unique_ptr<rbd::Jacobian> sensor_jac_;
  std::unique_ptr<rbd::Jacobian> left_foot_jac_;
  std::unique_ptr<rbd::Jacobian> right_foot_jac_;
  std::unique_ptr<rbd::ForwardDynamics> fd_;
  std::unique_ptr<rbd::Coriolis> coriolis_;

  // Mobility ellipsoid telemetry & dedicated-core v2 posture optimization worker
  std::unique_ptr<MobilityOptimizerWorker> mobility_worker_;
  MobilityMetrics mobility_metrics_;
  MobilityMetrics mobility_star_metrics_;
  bool has_q_star_impact_ = false;
  std::vector<std::vector<double>> q_star_impact_;
  Eigen::VectorXd q_star_active_;
  double mobility_star_pos_err_ = 0.0;
  double mobility_star_ori_err_deg_ = 0.0;
  double mobility_worker_solve_ms_ = 0.0;
  uint64_t mobility_worker_seq_ = 0;
  Eigen::VectorXd cached_mobility_grad_;
  bool debug_show_mobility_ellipsoid_ = false;
  bool pre_swing_posture_align_enabled_ = false;

  // RT wall-clock LoopDt telemetry [ms] & detected RT CPU core (for worker SMT exclusion)
  double loop_dt_ms_ = 0.0;
  double loop_dt_max_ms_ = 0.0;
  int rt_cpu_ = -1;

  // Robot sensors & doubles
  std::shared_ptr<mc_rbdyn::Robots> comparisonRobots_;
  const mc_rbdyn::BodySensor * floatingBaseSensor_ = nullptr;

  const std::vector<std::string> left_arm_joints_ = {
      "LSC", "LSP", "LSR", "LSY", "LEP", "LWRY", "LWRR", "LWRP", "LHDY"
  };

  const std::vector<std::string> mass_maximization_active_joints = {
      "LCY" , "LCR" , "LCP" , "LKP" , "LAP" , "LAR" ,
      "RCY" , "RCR" , "RCP" , "RKP" , "RAP" , "RAR" ,
      "WP"  , "WR"  , "WY"  , "HY"  , "HP"  ,
      "LSC" , "LSP" , "LSR" , "LSY" , "LEP" , "LWRY", "LWRR", "LWRP", "LHDY",
      "RSC" , "RSP" , "RSR" , "RSY" , "REP" , "RWRY", "RWRR", "RWRP", "RHDY"
  };

  std::string selected_plot_joint_ = "LWRR";
  std::string selected_plot_mode_ = "Impulsive Torque";
  const std::vector<std::string> plot_modes_ = {"Impulsive Torque", "Derivative of Impulsive Torque"};

  double plot_timer_ = 0.0;
  bool should_plot_tick_ = false;

  // Joint friction model & compensation (Torque mode only)
  bool enable_friction_compensation_ = false;
  bool enable_retract_compliancy = true;
  std::vector<double> sim_friction_torques_;
  std::vector<double> joint_friction_torques_;

  // Force-based hammer-nail alignment (WS-4 / WS-5)
  hammer_alignment::ImpactWrenchAnalyzer wrench_analyzer_;
  hammer_alignment::AlignmentUpdater alignment_updater_;
  hammer_alignment::SimNailSensorBridge sim_nail_bridge_;
  bool sim_nail_sensor_connected_ = false;
  sva::ForceVecd sim_nail_wrench_ = sva::ForceVecd::Zero();
  bool alignment_active_ = false;
  bool alignment_auto_strike_ = false;
  int alignment_tap_index_ = 0;
  Eigen::Vector3d sim_true_nail_pos_ = Eigen::Vector3d::Zero();
  Eigen::Vector2d pre_impact_tip_vel_xy_ = Eigen::Vector2d::Zero();
  Eigen::Matrix3d pre_impact_lambda_eff_ = Eigen::Matrix3d::Zero();
  hammer_alignment::AlignmentEstimate last_alignment_est_;
  hammer_alignment::AlignmentUpdateResult last_alignment_update_;

  hammer_alignment::AlignmentConfig build_alignment_config() const;
  void push_alignment_wrench_sample(double t);
  void reset_alignment_state();

  // O(1) LeftHandForceSensor gravity + inertia + tare compensation
  std::vector<int> lh_downstream_bodies_;
  sva::ForceVecd lh_wrench_raw_ = sva::ForceVecd::Zero();
  sva::ForceVecd lh_wrench_no_grav_ = sva::ForceVecd::Zero();
  sva::ForceVecd lh_inertial_wrench_ = sva::ForceVecd::Zero();
  sva::ForceVecd lh_tare_offset_ = sva::ForceVecd::Zero();
  sva::ForceVecd lh_wrench_comp_ = sva::ForceVecd::Zero();
  sva::ForceVecd lh_wrench_world_on_nail_ = sva::ForceVecd::Zero();
  bool lh_inertia_comp_enabled_ = true;
  bool debug_show_hammer_frames_ = false;
  void init_lh_downstream_bodies();
  void update_lh_compensated_wrench();
  void tare_lh_force_sensor();

  // Pure open-loop B-spline setpoint x_nom(t) and QP control target x_nom(t) + outer_offset_
  Eigen::Vector3d nominal_bspline_pos_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d control_target_pos_ = Eigen::Vector3d::Zero();

  // Option C: Low-bandwidth, slew-rate-limited outer-loop reference offset (QP stays open-loop)
  bool outer_offset_active_ = false;
  Eigen::Vector3d outer_offset_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d outer_offset_integral_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d outer_offset_e_filt_ = Eigen::Vector3d::Zero();

  static Eigen::Vector3d clamp_offset_xyz(const Eigen::Vector3d & v, double max_xy, double max_z);
  void reset_outer_loop_offset(bool active);
  void freeze_outer_loop_offset();
  const Eigen::Vector3d & update_outer_loop_offset(const Eigen::Vector3d & x_nom, double dt);

  // Shared helpers for HammeringSwing & HammeringAlignProbe
  Eigen::Matrix3d compute_swing_strike_orientation(const Eigen::Vector3d & n_world, Eigen::Vector3d & y_out_world) const;
  double compute_orientation_weight(double t_elapsed, double duration) const;
  double compute_vector_orientation_error() const;
};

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
#include <RBDyn/Jacobian.h>
#include <RBDyn/FD.h>
#include <RBDyn/Coriolis.h>

#include <vector>
#include <string>
#include <memory>
#include "api.h"
#include "Parameters.h"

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

  // 6-DOF End-Effector Tracker (Nail Finding)
  void enable_ee_jog(bool enable);
  void update_ee_jog_interpolation(double dt);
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
  double ee_jog_stiffness_ = 60.0;
  double ee_jog_damping_ = 15.49;
  double ee_jog_weight_ = 500.0;
  double ee_jog_max_linear_vel_ = 0.08;  // 8 cm/s (humanoid-safe)
  double ee_jog_max_angular_vel_ = 0.35; // ~20 deg/s
  Eigen::Vector3d ee_jog_min_bounds_ = {0.10, -0.20, 0.55};
  Eigen::Vector3d ee_jog_max_bounds_ = {0.75, 0.75, 1.50};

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
  bool force_felt = false;
  bool bspline_active_ = false;
  bool sequence_stop_requested_ = false;
  bool in_initial_state_ = false;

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

  // Safety telemetry
  double max_arm_tracking_error_ = 0.0;
  double max_arm_motor_current_ = 0.0;

  // Telemetry & Logs
  double effective_mass = 0.0;
  double effective_mass_d = 0.0;
  double effective_mass_dd = 0.0;
  double eff_mass_diff_checker = 0.0;

  Eigen::Vector3d hammer_tip_actual_velocity_vector = {0, 0, 0};
  Eigen::Vector3d hammer_tip_actual_position_vector = {0, 0, 0};
  Eigen::Vector3d hammer_tip_actual_position_vector_realrobot = {0, 0, 0};
  Eigen::Vector3d hammer_tip_position_observer_error = {0, 0, 0};
  Eigen::Vector3d floating_base_position_observer_error = {0, 0, 0};

  Eigen::Vector3d hammer_tip_reference_velocity_vector = {0, 0, 0};
  Eigen::Vector3d hammer_tip_reference_position_vector = {0, 0, 0};
  Eigen::Vector3d bspline_tracking_error = {0, 0, 0};
  Eigen::VectorXd bspline_eval;
  double bspline_eval_norm = 0.0;
  double projected_momentum_of_hammer_tip = 0.0;
  double vector_orientation_error = 0.0;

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

  double com_eval_norm = 0.0;
  double pelvis_eval_norm = 0.0;
  double torso_eval_norm = 0.0;
  double contacts_eval_norm = 0.0;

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
  std::unique_ptr<rbd::ForwardDynamics> fd_;
  std::unique_ptr<rbd::Coriolis> coriolis_;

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
};

#pragma once

#include <Eigen/Core>
#include <mc_rtc/Configuration.h>
#include <SpaceVecAlg/SpaceVecAlg>
#include <string>
#include <array>
#include <vector>
#include <map>

struct PostureParams
{
  double base_weight = 500.0;
  double base_stiffness = 100.0;
  double base_damping = 20.0;
  
  double return_ramp_duration = 5.0;

  double arm_nullspace_weight = 0.05;
  double arm_nullspace_stiffness = 1.0;
  double arm_nullspace_damping = 15.0;
};

struct TrajectoryParams
{
  double duration = 2.0;
  double waypoint_height = 0.4;
  double stiffness = 100.0;
  double damping = 20.0;
  double weight = 2000.0;
  Eigen::Vector6d dimweights = (Eigen::Vector6d() << 0, 0, 0, 1, 1, 1).finished();
  Eigen::Vector3d init_velocity = {0, 0, 0};
  Eigen::Vector3d final_velocity = {0, 0, -0.5};
  Eigen::Vector3d nail_target_position = {0.4, 0.4, 0.9};
  double effective_mass_maximization_weight = 0.0;
};

struct VectorOrientationParams
{
  double weight = 50.0;
  double stiffness = 100.0;
  double damping = 20.0;
};

struct MassMaximizationParams
{
  bool enable = false;
  double weight = 0.0;
  double stiffness = 100.0;
  double damping = 20.0;
  double optimization_weight = 0.0;
};

struct ImpulseParams
{
  double c_res = 1.0;
  double delta_t = 0.001;
  double limit_multiplier = 1.0;
  double lambda_high = 60.0;
  double lambda_low = 25.0;
  double tau_high_multiplier = 1.5;
  double K = 0.5;
  double activation_height = 0.0;
  bool linear_impulsive_torque_ctr_flag = true;
  std::array<double, 3> damping = {0.1, 0.01, 0.5};
  double velocity_percentage = 0.9;
  bool infTorque = true;
  double filter_cutoff_frequency = 5.0;
};

struct JointFrictionParams
{
  double K = 5000.0;   // Presliding elasticity [Nm/rad]
  double B = 50.0;     // Presliding damping [Nms/rad]
  double F_S = 2.5;    // Breakaway static friction torque [Nm]
  double F_C = 0.4;    // Coulomb friction torque [Nm]
  double v_S = 0.06;   // Stribeck velocity threshold [rad/s]
  double D = 4.5;      // Viscous damping coefficient [Nms/rad]
};

struct PeakTorqueCBFParams
{
  bool enable = false;
  double gamma = 25.0;                   // CBF convergence rate parameter
  double torque_limit_multiplier = 0.85; // 85% of URDF tu to protect gearboxes
  double update_frequency = 50.0;        // Background worker frequency in Hz

  // Cisneros chattering-free drive-train elastoplastic friction model parameters
  // Note: These values are approached values by inference (guessing the harmonic drive number)
  // and are fitted to the Cisneros Chattering free model. These values do not represent real experiment fitted data.
  double K = 5000.0;   // Presliding elasticity [Nm/rad]
  double B = 50.0;     // Presliding damping [Nms/rad]
  double F_S = 2.5;    // Breakaway static friction torque [Nm]
  double F_C = 0.4;    // Coulomb friction torque [Nm]
  double v_S = 0.06;   // Stribeck velocity threshold [rad/s]
  double D = 4.5;      // Viscous damping coefficient [Nms/rad]

  // Optional per-joint elastoplastic friction parameters (from robot module config)
  std::map<std::string, JointFrictionParams> joint_friction;

  // Physical drivetrain impact torque limits per joint [Nm] (from robot module config)
  std::map<std::string, double> impact_limits;
};

struct ImpactDetectionParams
{
  double nail_force_threshold = 100.0;
  double sensor_force_threshold = 250.0;
  int max_hits = 1;
};

struct FrictionParams
{
  bool enable = false; // Disabled by default
  bool use_ref_vel = true; // Use reference/controller velocity (pure feedforward)
  std::vector<double> coulomb = {2.8, 2.8, 2.8, 2.8, 1.25, 1.25, 1.25}; // Per-joint Coulomb friction [Nm]
  std::vector<double> viscous = {2.416, 2.416, 2.416, 2.416, 1.100, 1.100, 1.100}; // Per-joint viscous friction [Nm/(rad/s)]
  std::vector<double> velocity_threshold = {0.0349, 0.0349, 0.0349, 0.0349, 0.0349, 0.0349, 0.0349}; // Per-joint velocity smoothing threshold [rad/s]
};

struct RetractParams
{
  double compliant_dwell_t = 0.15; // Compliant dwell duration [s]
  bool enable_gravity_comp_bounce = true; // Toggle gravity compensation in bounce (default: true)
  bool enable_compliant_bounce = true; // Enable compliant bounce ramp
  Eigen::Vector3d retract_offset = {-0.05, 0.0, 0.10};
  double transform_task_stiffness = 40.0;
  double transform_task_damping = 12.65;
  double transform_task_weight = 100.0;
  double posture_task_stiffness = 10.0;
  double posture_task_weight = 10.0;
  double compliant_ramp_duration = 1.5;
  bool show_target = false;
  double timeout = 2.0;
};

struct ControllerParams
{
  std::string control_mode = "Torque";
  double timestep = 0.005;
  std::string hammer_head_frame = "Hammer_head";
  std::string nail_frame = "nail";
  std::string nail_robot_name = "nail";
  std::string main_robot_name = "kinova_hammer";

  std::string stop_hammering_button_name = "Stop hammering";
  std::string linear_constraint_button_name = "Linear constraint activation";
  double plot_dt = 0.05;
  std::string plot_joint = "joint_1";

  bool bezier_curve_verbose = false;
  bool jacobian_verbose = false;
  bool enable_friction_compensation = false;

  PostureParams posture;
  TrajectoryParams trajectory;
  VectorOrientationParams vector_orientation;
  MassMaximizationParams mass_maximization;
  ImpulseParams impulse;
  PeakTorqueCBFParams peak_torque;
  ImpactDetectionParams impact;
  FrictionParams friction;
  RetractParams retract;

  void load(const mc_rtc::Configuration & config);
};

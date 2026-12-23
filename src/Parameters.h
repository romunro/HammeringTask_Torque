#pragma once

#include <Eigen/Core>
#include <mc_rbdyn/lipm_stabilizer/StabilizerConfiguration.h>
#include <mc_rtc/Configuration.h>
#include <SpaceVecAlg/SpaceVecAlg>
#include <string>
#include <array>
#include <vector>
#include <map>

struct StabilizerParams
{
  double torso_stiffness = 10.0;
  double torso_damping = 6.32;
  double torso_weight = 100.0;
  double torso_pitch = 0.0;

  double pelvis_stiffness = 10.0;
  double pelvis_damping = 6.32;
  double pelvis_weight = 100.0;

  Eigen::Vector2d dcm_p = {4.0, 4.0};
  Eigen::Vector2d dcm_i = {10.0, 10.0};
  Eigen::Vector2d dcm_d = {0.2, 0.2};
  double comd_error_gain = 1.0;
  double dcm_integrator_time_constant = 15.0;
  double dcm_derivator_time_constant = 5.0;

  Eigen::Vector3d com_stiffness = {1000.0, 1000.0, 100.0};
  Eigen::Vector3d com_damping = {63.25, 63.25, 20.0};
  double com_weight = 1000.0;
  Eigen::Vector3d com_dim_weight = {1.0, 1.0, 1.0};
  double com_height = 0.962871;
  bool has_com_height = false;

  double contact_weight = 100000.0;
  sva::MotionVecd contact_stiffness = sva::MotionVecd({1.0, 1.0, 1.0}, {1.0, 1.0, 1.0});
  sva::MotionVecd contact_damping = sva::MotionVecd({150.0, 150.0, 150.0}, {150.0, 150.0, 150.0});
  Eigen::Vector2d contact_admittance = {0.0035, 0.0035};
  mc_rbdyn::Gains3d df_admittance = {0.0, 0.0, 0.0001};
  mc_rbdyn::Gains3d df_damping = {0.0, 0.0, 0.0};

  Eigen::Vector2d zmpcc_com_admittance = {0.0, 0.0};
  double zmpcc_max_com_offset = 0.05;
  double zmpcc_integrator_leak_rate = 0.1;
};

struct PostureParams
{
  double base_weight = 8.0;
  double base_stiffness = 2.0;
  double base_damping = 10.0;
  
  double return_ramp_duration = 4.0;

  double arm_nullspace_weight = 0.01;
  double arm_nullspace_stiffness = 10.0;
  double arm_nullspace_damping = 6.32;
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

  // WS-2: vertical straight-down approach segment above the target so that
  // tangential velocity v_xy ~ 0 over the final approach_waypoint_height of descent,
  // even when the swing starts from an arbitrary XY offset or contact happens early.
  double approach_waypoint_height = 0.05;   // [m] vertical segment above nail target
  bool enable_vertical_approach = true;     // false -> original single-waypoint behavior
};

// WS-4 / WS-5: force-based center-finding alignment parameters (see docs/hammer_alignment_plan.md Section 3.1A)
struct AlignmentParams
{
  bool enable = false;                      // Keep false by default so standard hammering is unchanged
  double probe_final_velocity_z = -0.18;    // [m/s] light tap speed
  double probe_duration = 1.2;              // [s]
  double lh_contact_threshold = 15.0;       // [N] LH detection threshold (above 3-sigma noise)
  double bertec_contact_threshold = 15.0;   // [N] Bertec / Nail6DOF threshold
  Eigen::Vector2d baseline_window_ms = {50.0, 10.0}; // [ms] pre-contact baseline [start_before, end_before]
  double impulse_window_ms = 60.0;          // [ms] post-contact impulse integration window
  double learning_rate_xy = 0.5;            // damped step size alpha in (0, 1]
  double max_step_xy = 0.010;               // [m] per-tap XY clamp (10 mm)
  double max_total_correction_xy = 0.040;   // [m] safety radius around initial guess (40 mm)
  double convergence_tol_xy = 0.001;        // [m] stop when |delta_xy| < 1.0 mm
  double convergence_moment_tol = 0.15;     // [Nm] head moment impulse/peak below threshold
  int max_probe_taps = 8;                   // hard cap on alignment iterations
  std::string sensor_mode = "fused";        // "fused" | "lh_only" | "nail_only"
  std::string sim_nail_sensor_name = "NailForceSensor";
  Eigen::Vector3d sim_target_offset = {0.0, 0.0, 0.0}; // [m] deliberate offset injected for MuJoCo test (WS-3/WS-6)
  double tangential_ratio_threshold = 0.85;            // ||J_f_tangent|| / |J_f_normal| gate
  double max_impact_lateral_vel = 0.05;               // [m/s] reject alignment tap if pre-impact |v_xy| exceeds this
};

struct VectorOrientationParams
{
  double weight = 200.0;
  double stiffness = 40.0;
  double damping = 12.0;
  double min_weight_ratio = 0.05;          // Start swing at this fraction of weight (avoids t=0 wrist whip)
  double weight_ramp_end_fraction = 0.70;  // Reach 100% weight by this fraction of swing duration (before descent)
  double secondary_weight_ratio = 0.0;     // Disabled by default (0.0) so hammer yaw/twist is free for q*_impact alignment
};

struct ImpulseParams
{
  double c_res = 1.0;
  double delta_t = 0.050;
  double limit_multiplier = 1.0;
  double lambda_high = 60.0;
  double lambda_low = 25.0;
  double tau_high_multiplier = 1.5;
  double K = 0.5;
  double activation_height = 0.0;
  bool linear_impulsive_torque_ctr_flag = true;
  std::array<double, 3> damping = {0.1, 0.01, 0.5};
  double velocity_percentage = 0.7;
  bool infTorque = false;
  double filter_cutoff_frequency = 5.0;
  bool enable_calculation = false;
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

struct HammerImuParams
{
  bool enable = true;
  std::string topic = "/olive/olixSense/x1/id001/imu";
  double stale_timeout_ms = 100.0;
};

struct ImpactDetectionParams
{
  double nail_force_threshold = 100.0;
  double sensor_force_threshold = 200.0;
  double bertec_force_threshold = 50.0;
  bool update_z_from_bertec = true;
  double bertec_z_offset = -0.005; // Default -5 mm deeper on next hit
  double min_target_z = 0.70;      // Safety floor [m]
  double early_exit_max_distance = 0.20; // Must be within 20 cm of target to trigger early impact exit [m]
  int max_hits = 1;
};

struct SafetyParams
{
  bool enable_tracking_error_guard = false;
  double max_arm_tracking_error = 0.20; // [rad]
  double max_arm_motor_current = 30.0;  // [A]
};

struct FrictionParams
{
  bool enable = false;
  double tau_c = 0.5;   // Coulomb friction torque [Nm]
  double f_v = 0.0;     // Viscous friction coefficient [Nm/(rad/s)]
  double v_th = 0.02;   // Velocity smoothing threshold [rad/s]
  bool use_ref_vel = true; // Use reference/controller velocity (pure feedforward)
  std::vector<std::string> joints; // Joints to compensate (empty = all)
};

struct RetractParams
{
  Eigen::Vector3d retract_offset = {0.0, 0.0, 0.20};
  double transform_task_stiffness = 40.0;
  double transform_task_damping = 0.0; // 0 -> auto 2*sqrt(k)
  double initial_damping = 45.0;       // Fallback pure viscous brake when v+ refVel is disabled
  double transform_task_weight = 150.0;
  double orientation_dim_weight = 0.25;
  double posture_task_stiffness = 1.0;
  double posture_task_weight = 5.0;
  double compliant_ramp_duration = 1.5;
  double settle_duration = 0.5;
  bool show_target = false;
  double timeout = 3.5;

  // Option A: Predicted post-impact generalized velocity v+ as left-arm joint-space refVel
  bool use_v_plus_ref_vel = true;
  double v_plus_c_res = 0.5;       // Physical restitution coefficient used to predict v+
  double v_plus_damping = 25.0;    // Pure velocity-tracking damping on left-arm joints [1/s]
  double v_plus_weight = 500.0;    // Weight of left-arm v+ velocity task during shock absorption
  double v_plus_duration = 0.20;   // Smooth cosine decay & handoff duration [s]
};

struct MobilityOptParams
{
  // v2 composite nullspace posture objective:
  //   J_v2(q) = w_m * (Lambda^-1_nn)^2 + w_a * tan^2(theta_recoil) + w_lim * J_lim,v2(q) + w_reg * ||q_A - q_A,nom||^2
  double step_gain = 0.0;                 // Idle pre-swing alignment gain (frozen during swing)
  double w_m = 0.2;                       // Effective-mass weight on (Lambda^-1_nn)^2 [kg^2]
  double w_a = 10.0;                      // Scale-invariant principal-axis alignment weight on tan^2(theta_recoil)
  double w_lim = 0.5;                     // Joint-limit deadzone barrier weight
  double w_reg = 0.10;                    // Branch-proximity regularization weight on ||q_A - q_A,nom||^2 [rad^-2]
  int lim_barrier_power = 3;              // Barrier exponent p in {2, 3}
  double wrist_margin_deg = 25.0;         // Deadzone barrier & soft-clamp margin [deg] on LWRP, LWRR, LWRY, LHDY
  double arm_margin_deg = 15.0;           // Deadzone barrier margin [deg] on LSC, LSP, LSR, LSY, LEP
  double torso_margin_deg = 10.0;         // Deadzone barrier margin [deg] if torso joints (WP, WY) are included
  double max_joint_vel = 0.4;             // Max posture target step velocity [rad/s]
  double update_rate_hz = 25.0;           // Background worker update rate [Hz] (5-50 Hz)
  bool include_torso_joints = false;      // Optionally include WP, WY alongside LSC..LHDY
  bool use_impact_pose_posture = true;    // Pass q*_impact as static PostureTask ref in HammeringSwing (frozen during swing)
  double ellipsoid_scale = 0.25;          // Visualization scale s [m*kg] for mobility ellipsoid & arrows
  double ellipsoid_max_radius = 0.20;     // Clamp max displayed visual semi-axis radius [m]
  bool show_ellipsoid = false;            // Initial toggle for Mobility Ellipsoid RViz/GUI debug visual
};

struct OuterOffsetParams
{
  bool enable = true;
  double kp = 0.30;                         // Low proportional gain on LPF'd (x_nom - x_real) [0..1]
  double ki = 0.50;                         // Slow integral gain on LPF'd (x_nom - x_real) [1/s]
  double filter_tau = 0.12;                 // 1st-order LPF time constant [s] (~1.3 Hz cutoff)
  double max_rate = 0.04;                   // Slew-rate limit on offset change [m/s] (0.2 mm/tick @ 200 Hz)
  double max_offset_xy = 0.020;             // Hard clamp on XY offset norm [m]
  double max_offset_z = 0.020;              // Hard clamp on |Z| offset [m]
  double max_integral_ratio = 0.60;         // Anti-windup clamp fraction of max_offset
  bool xy_only = false;                     // If true, zero out Z offset (compensate XY sag only)
  double pre_impact_freeze_duration = 0.08; // Freeze offset this long before nominal impact [s]
  double pre_impact_freeze_height = 0.04;   // Also freeze on downswing when x_real.z - nail.z <= height [m]
};

struct ControllerParams
{
  std::string control_mode = "Position";
  double timestep = 0.005;
  std::string hammer_head_frame = "Hammer_head";
  std::string nail_frame = "nail";
  std::string nail_robot_name = "nail";
  std::string main_robot_name = "hrp5_p";

  std::string stop_hammering_button_name = "Stop hammering";
  std::string linear_constraint_button_name = "Linear constraint activation";
  double plot_dt = 0.05;
  std::string plot_joint = "LWRR";

  bool bezier_curve_verbose = false;
  bool jacobian_verbose = false;
  bool enable_friction_compensation = false;

  StabilizerParams stabilizer;
  PostureParams posture;
  TrajectoryParams trajectory;
  VectorOrientationParams vector_orientation;
  ImpulseParams impulse;
  PeakTorqueCBFParams peak_torque;
  ImpactDetectionParams impact;
  SafetyParams safety;
  FrictionParams friction;
  RetractParams retract;
  AlignmentParams alignment;
  OuterOffsetParams outer_offset;
  MobilityOptParams mobility;
  HammerImuParams hammer_imu;

  void load(const mc_rtc::Configuration & config);
};

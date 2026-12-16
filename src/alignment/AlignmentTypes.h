#pragma once

#include <SpaceVecAlg/SpaceVecAlg>
#include <Eigen/Core>
#include <string>
#include <array>

namespace hammer_alignment
{

/**
 * @brief Configuration parameters for alignment estimation.
 * 
 * Matches Section 3.1B of docs/hammer_alignment_plan.md.
 */
struct AlignmentConfig
{
  // Sensor thresholds [N]
  double lh_contact_threshold = 15.0;        ///< LH force detection threshold
  double bertec_contact_threshold = 15.0;    ///< Bertec/Nail force detection threshold
  
  // Timing windows [ms]
  std::array<double, 2> baseline_window_ms = {50.0, 10.0};  ///< Pre-contact baseline [start_before, end_before]
  double impulse_window_ms = 60.0;           ///< Post-contact impulse integration window
  
  // Learning parameters
  double learning_rate_xy = 0.5;             ///< Damped step size alpha in (0, 1]
  double max_step_xy = 0.010;                ///< Per-tap XY clamp [m] (10 mm)
  double max_total_correction_xy = 0.040;    ///< Safety radius around initial guess [m] (40 mm)
  
  // Convergence criteria
  double convergence_tol_xy = 0.001;         ///< Stop when |delta_xy| < 1.0 mm [m]
  double convergence_moment_tol = 0.15;      ///< Head moment impulse threshold [Nm*s]
  int max_probe_taps = 8;                    ///< Hard cap on alignment iterations
  
  // Sensor mode: "fused" | "lh_only" | "nail_only"
  std::string sensor_mode = "fused";
  
  // Z-axis parameters
  double min_target_z = -0.1;                ///< Minimum target Z [m]
  double z_offset = 0.0;                     ///< Offset from detected contact Z [m]
  
  // Tangential force ratio threshold for convergence.
  // Bent 7-DOF arm has off-diagonal inertia Lambda_xz producing ~0.60 lateral force
  // ratio even on pure vertical impact, so the gate must sit above that baseline.
  double tangential_ratio_threshold = 0.85;
};

/**
 * @brief Single wrench sample with timestamp and sensor data.
 */
struct WrenchSample
{
  double t = 0.0;                                          ///< Timestamp [s]
  sva::ForceVecd lh_wrench = sva::ForceVecd::Zero();       ///< LeftHandForceSensor in sensor frame (couple, force)
  sva::ForceVecd nail_wrench = sva::ForceVecd::Zero();     ///< Bertec or MuJoCo NailForceSensor (couple, force)
  bool nail_sensor_valid = false;                          ///< !stale && connected (or sim valid)
  sva::PTransformd X_W_head = sva::PTransformd::Identity();    ///< Hammer_head pose in world
  sva::PTransformd X_W_lh_sensor = sva::PTransformd::Identity(); ///< LH sensor pose in world
  sva::PTransformd X_W_nail_sensor = sva::PTransformd::Identity(); ///< Nail/Bertec sensor pose in world
};

/**
 * @brief Alignment estimate result from ImpactWrenchAnalyzer.
 */
struct AlignmentEstimate
{
  bool contact_detected = false;                          ///< Whether contact was detected
  std::string contact_source = "none";                    ///< Source: "fused" | "nail" | "lh" | "none"
  
  Eigen::Vector3d J_f_head = Eigen::Vector3d::Zero();     ///< Impulse force in Hammer_head frame [N*s]
  Eigen::Vector3d J_m_head = Eigen::Vector3d::Zero();     ///< Impulse moment at Hammer_head [Nm*s]
  Eigen::Vector3d J_f_nail = Eigen::Vector3d::Zero();     ///< Impulse force at nail/Bertec [N*s]
  Eigen::Vector3d J_m_nail = Eigen::Vector3d::Zero();     ///< Impulse moment at nail/Bertec [Nm*s]
  
  Eigen::Vector2d estimated_error_xy_world = Eigen::Vector2d::Zero(); ///< Nail - head in world XY [m]
  double tangential_force_ratio = 0.0;                    ///< ||J_f_xy_res|| / |J_f_z| (or raw if Lambda unavailable)
  double lambda_xz_over_zz = 0.0;                         ///< Posture inertia coupling ratio Lambda_xz / Lambda_zz
  double lambda_yz_over_zz = 0.0;                         ///< Posture inertia coupling ratio Lambda_yz / Lambda_zz
  Eigen::Vector2d J_f_xy_inertia_pred = Eigen::Vector2d::Zero(); ///< Predicted inertial XY impulse [N*s]
  Eigen::Vector2d J_f_xy_residual = Eigen::Vector2d::Zero();     ///< Decoupled XY impulse residual [N*s]
  double detected_contact_z = 0.0;                        ///< Detected contact Z position [m]
  bool converged = false;                                 ///< Whether alignment has converged
};

/**
 * @brief Result of an alignment update step.
 */
struct AlignmentUpdateResult
{
  Eigen::Vector2d target_xy_correction = Eigen::Vector2d::Zero(); ///< Applied XY correction [m]
  double target_z_new = 0.0;                              ///< New target Z [m]
  bool converged = false;                                 ///< Whether alignment has converged
  bool spiral_search_active = false;                      ///< Whether spiral search is active (complete miss)
  int taps_remaining = 0;                                 ///< Remaining probe taps before abort
};

} // namespace hammer_alignment

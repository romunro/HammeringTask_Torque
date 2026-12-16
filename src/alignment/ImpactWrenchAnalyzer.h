#pragma once

#include "AlignmentTypes.h"
#include <array>
#include <cstddef>

namespace hammer_alignment
{

/**
 * @brief RT-safe 6-DOF impact wrench analyzer with zero-allocation ring buffer.
 * 
 * Implements:
 * - Pre-contact baseline subtraction over [t_c - baseline_start, t_c - baseline_end]
 * - Trapezoidal impulse integration over [t_c, t_c + impulse_window_ms]
 * - LeftHandForceSensor 6-DOF wrench transformation to Hammer_head via X_S_H = X_W_head * X_W_lh_sensor.inv()
 * - Lever-arm inversion: Δy_H = -J_{m,H,z}/J_{f,H,x}, Δz_H = +J_{m,H,y}/J_{f,H,x}
 * - NailForceSensor/Bertec 6-DOF world CoP calculation (only when nail_sensor_valid)
 * - Sensor fusion ("fused", "lh_only", "nail_only") with automatic stale fallback to "lh_only"
 * - Tangential-to-normal impulse ratio ||J_f_xy|| / |J_f_z|
 */
class ImpactWrenchAnalyzer
{
public:
  static constexpr std::size_t RING_BUFFER_SIZE = 256;  ///< Fixed-size ring buffer (1.28 s @ 200 Hz)

  ImpactWrenchAnalyzer();
  ~ImpactWrenchAnalyzer() = default;

  // Non-copyable, non-movable (RT safety)
  ImpactWrenchAnalyzer(const ImpactWrenchAnalyzer &) = delete;
  ImpactWrenchAnalyzer &operator=(const ImpactWrenchAnalyzer &) = delete;

  /**
   * @brief Reset the analyzer state for a new probe tap.
   * 
   * Zero heap allocations. Clears ring buffer and resets all internal state.
   */
  void reset();

  /**
   * @brief Push a wrench sample into the ring buffer.
   * 
   * Zero heap allocations. Overwrites oldest sample if buffer is full.
   * 
   * @param s Wrench sample to push
   */
  void push(const WrenchSample &s);

  /**
   * @brief Get the current number of samples in the ring buffer.
   * 
   * @return Number of valid samples (0 to RING_BUFFER_SIZE)
   */
  std::size_t size() const;

  /**
   * @brief Check if contact onset has been detected.
   * 
   * Contact is detected when either:
   * - (nail_sensor_valid && ||f_nail - f_nail_0|| >= bertec_thr) OR
   * - ||f_lh - f_lh_0|| >= lh_thr
   * 
   * @return true if contact onset detected
   */
  bool hasContactOnset() const;

  /**
   * @brief Get the timestamp of contact onset.
   * 
   * @return Contact onset time [s], or 0.0 if no contact detected
   */
  double contactOnsetTime() const;

  /**
   * @brief Compute alignment estimate from buffered wrench samples.
   * 
   * Implements:
   * 1. Baseline subtraction over pre-contact window
   * 2. Trapezoidal impulse integration over post-contact window
   * 3. LH 6-DOF head-frame lever-arm inversion
   * 4. Nail/Bertec world CoP estimation (when valid)
   * 5. Sensor fusion with stale fallback
   * 
   * Zero heap allocations.
   * 
   * @param cfg Alignment configuration parameters
   * @return AlignmentEstimate with contact detection, impulses, and XY error estimate
   */
  AlignmentEstimate compute(const AlignmentConfig &cfg,
                            const Eigen::Matrix3d &lambda_eff = Eigen::Matrix3d::Zero(),
                            const Eigen::Vector2d &pre_impact_vel_xy = Eigen::Vector2d::Zero()) const;

private:
  /**
   * @brief Compute baseline wrench (mean over pre-contact window).
   * 
   * @param t_contact Contact onset time [s]
   * @param cfg Configuration parameters
   * @param lh_baseline Output: LH baseline wrench (couple, force)
   * @param nail_baseline Output: Nail baseline wrench (couple, force)
   */
  void computeBaseline(double t_contact, const AlignmentConfig &cfg,
                       sva::ForceVecd &lh_baseline, sva::ForceVecd &nail_baseline) const;

  /**
   * @brief Integrate impulse over post-contact window using trapezoidal rule.
   * 
   * @param t_start Start time [s] (contact onset)
   * @param t_end End time [s] (t_start + impulse_window_ms)
   * @param lh_baseline LH baseline to subtract
   * @param nail_baseline Nail baseline to subtract
   * @param J_f_head Output: Impulse force in head frame [N*s]
   * @param J_m_head Output: Impulse moment at head [Nm*s]
   * @param J_f_nail Output: Impulse force at nail [N*s]
   * @param J_m_nail Output: Impulse moment at nail [Nm*s]
   */
  void integrateImpulse(double t_start, double t_end,
                        const sva::ForceVecd &lh_baseline, const sva::ForceVecd &nail_baseline,
                        Eigen::Vector3d &J_f_head, Eigen::Vector3d &J_m_head,
                        Eigen::Vector3d &J_f_nail, Eigen::Vector3d &J_m_nail) const;

  /**
   * @brief Transform LH wrench from sensor frame to Hammer_head frame.
   * 
   * Uses X_S_H = X_W_head * X_W_lh_sensor.inv() and dualMul().
   * 
   * @param sample Wrench sample containing transform data
   * @param lh_wrench Input: LH wrench in sensor frame
   * @param J_f_head Output: Force in head frame
   * @param J_m_head Output: Moment at head origin
   */
  void transformLHWrenchToHead(const WrenchSample &sample, const sva::ForceVecd &lh_wrench,
                               Eigen::Vector3d &J_f_head, Eigen::Vector3d &J_m_head) const;

  /**
   * @brief Compute XY error from LH lever-arm inversion.
   * 
   * Solves: Δy_H = -J_{m,H,z}/J_{f,H,x}, Δz_H = +J_{m,H,y}/J_{f,H,x}
   * Then rotates to world XY frame.
   * 
   * @param J_f_head Impulse force in head frame [N*s]
   * @param J_m_head Impulse moment at head [Nm*s]
   * @param X_W_head Hammer_head pose in world (for rotation to world)
   * @param min_force_threshold Minimum |J_{f,H,x}| to avoid divide-by-zero [N*s]
   * @return Estimated XY error in world frame [m], or zero if invalid
   */
  Eigen::Vector2d computeLHErrorXY(const Eigen::Vector3d &J_f_head, const Eigen::Vector3d &J_m_head,
                                   const sva::PTransformd &X_W_head, double min_force_threshold) const;

  /**
   * @brief Compute XY error from nail/Bertec CoP.
   * 
   * CoP_x = (-J_{m,y} + h J_{f,x}) / J_{f,z}, CoP_y = (J_{m,x} + h J_{f,y}) / J_{f,z}
   * where h = z_contact - z_sensor.
   * 
   * @param J_f_nail Impulse force at nail [N*s]
   * @param J_m_nail Impulse moment at nail [Nm*s]
   * @param X_W_nail_sensor Nail sensor pose in world
   * @param detected_contact_z Detected contact Z position [m]
   * @param min_force_threshold Minimum |J_{f,z}| to avoid divide-by-zero [N*s]
   * @return Estimated XY error in world frame [m], or zero if invalid
   */
  Eigen::Vector2d computeNailErrorXY(const Eigen::Vector3d &J_f_nail, const Eigen::Vector3d &J_m_nail,
                                     const sva::PTransformd &X_W_nail_sensor, double detected_contact_z,
                                     double min_force_threshold) const;

  // Ring buffer storage (pre-allocated, zero heap allocations in push/compute)
  std::array<WrenchSample, RING_BUFFER_SIZE> ring_buffer_;
  std::size_t head_index_;   ///< Index of next write position
  std::size_t count_;        ///< Number of valid samples

  // Contact onset detection state
  bool contact_onset_detected_;
  double contact_onset_time_;
  sva::ForceVecd lh_baseline_at_onset_;   ///< LH wrench at contact onset (for threshold comparison)
  sva::ForceVecd nail_baseline_at_onset_; ///< Nail wrench at contact onset

  // Cached transforms at contact onset (for consistent frame transformation)
  sva::PTransformd X_W_head_at_onset_;
  sva::PTransformd X_W_lh_sensor_at_onset_;
  sva::PTransformd X_W_nail_sensor_at_onset_;
};

} // namespace hammer_alignment

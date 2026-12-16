#pragma once

#include "AlignmentTypes.h"
#include <Eigen/Core>

namespace hammer_alignment
{

/**
 * @brief Damped iterative alignment target updater with safety fence and spiral search fallback.
 * 
 * Implements:
 * - Damped XY step: clamp(alpha * e_xy, +-max_step_xy)
 * - Cumulative safety fence: max_total_correction_xy around initial target
 * - Z update from detected contact Z: max(min_target_z, detected_z + z_offset)
 * - Convergence check: ||e_xy|| < convergence_tol_xy && tangential_ratio < 0.08
 * - Bounded 2D spiral search fallback on !contact_detected (complete miss)
 */
class AlignmentUpdater
{
public:
  AlignmentUpdater();
  ~AlignmentUpdater() = default;

  // Non-copyable, non-movable
  AlignmentUpdater(const AlignmentUpdater &) = delete;
  AlignmentUpdater &operator=(const AlignmentUpdater &) = delete;

  /**
   * @brief Reset the updater state for a new alignment session.
   */
  void reset();

  /**
   * @brief Initialize with the initial target position.
   * 
   * @param initial_target_xy Initial XY target [m]
   * @param initial_target_z Initial Z target [m]
   */
  void initialize(const Eigen::Vector2d &initial_target_xy, double initial_target_z);

  /**
   * @brief Update the alignment target based on the latest estimate.
   * 
   * Applies damped XY correction with safety fence, updates Z if contact detected,
   * checks convergence criteria, and initiates spiral search on complete miss.
   * 
   * @param est Alignment estimate from ImpactWrenchAnalyzer
   * @param cfg Configuration parameters
   * @return AlignmentUpdateResult with applied corrections and status flags
   */
  AlignmentUpdateResult update(const AlignmentEstimate &est, const AlignmentConfig &cfg);

  /**
   * @brief Get the current target position.
   * 
   * @return Current XY target [m]
   */
  Eigen::Vector2d currentTargetXY() const;

  /**
   * @brief Get the current Z target.
   * 
   * @return Current Z target [m]
   */
  double currentTargetZ() const;

  /**
   * @brief Check if alignment has converged.
   * 
   * @return true if converged
   */
  bool isConverged() const;

  /**
   * @brief Get the number of taps performed so far.
   * 
   * @return Tap count
   */
  int tapCount() const;

private:
  /**
   * @brief Apply damped XY step with safety fence.
   * 
   * @param error_xy Estimated XY error [m]
   * @param cfg Configuration parameters
   * @return Clamped correction to apply [m]
   */
  Eigen::Vector2d computeDampedStep(const Eigen::Vector2d &error_xy, const AlignmentConfig &cfg) const;

  /**
   * @brief Check if cumulative correction exceeds safety fence.
   * 
   * @param proposed_correction Proposed XY correction [m]
   * @param cfg Configuration parameters
   * @return true if within safety fence
   */
  bool isWithinSafetyFence(const Eigen::Vector2d &proposed_correction, const AlignmentConfig &cfg) const;

  /**
   * @brief Compute next point on bounded 2D spiral search.
   * 
   * Spiral parameters: step = 0.6 * R_hammer, max_radius = 40 mm.
   * Uses Archimedean spiral pattern centered at initial target.
   * 
   * @param cfg Configuration parameters
   * @return Next spiral point relative to initial target [m]
   */
  Eigen::Vector2d computeSpiralPoint(const AlignmentConfig &cfg) const;

  // State variables
  Eigen::Vector2d initial_target_xy_;     ///< Initial XY target (for safety fence reference)
  double initial_target_z_;               ///< Initial Z target
  Eigen::Vector2d current_target_xy_;     ///< Current XY target after updates
  double current_target_z_;               ///< Current Z target after updates
  bool converged_;                        ///< Convergence flag
  int tap_count_;                         ///< Number of taps performed
  int spiral_step_index_;                 ///< Current step in spiral search (for complete miss recovery)
  bool spiral_search_active_;             ///< Whether spiral search is active

  // Best-hit memory & adaptive damping
  bool has_valid_hit_ = false;                            ///< Whether a valid nail hit has been recorded
  Eigen::Vector2d best_target_xy_ = Eigen::Vector2d::Zero(); ///< Target XY at best (lowest-cost) hit
  double best_cost_ = 1e9;                                ///< Best error norm seen so far [m]
  double adaptive_alpha_scale_ = 1.0;                     ///< Adaptive damping scale for overshoot suppression

  // Spiral search parameters
  static constexpr double SPIRAL_STEP_FACTOR = 0.6;       ///< Step = 0.6 * R_hammer
  static constexpr double SPIRAL_MAX_RADIUS = 0.040;      ///< Max radius [m] (40 mm)
  static constexpr double HAMMER_HEAD_RADIUS = 0.015;     ///< Typical hammer head radius [m] (15 mm)
};

} // namespace hammer_alignment

#include "AlignmentUpdater.h"
#include <cmath>
#include <algorithm>

namespace hammer_alignment
{

AlignmentUpdater::AlignmentUpdater()
    : initial_target_xy_(Eigen::Vector2d::Zero()), initial_target_z_(0.0),
      current_target_xy_(Eigen::Vector2d::Zero()), current_target_z_(0.0),
      converged_(false), tap_count_(0), spiral_step_index_(0), spiral_search_active_(false)
{
}

void AlignmentUpdater::reset()
{
  initial_target_xy_ = Eigen::Vector2d::Zero();
  initial_target_z_ = 0.0;
  current_target_xy_ = Eigen::Vector2d::Zero();
  current_target_z_ = 0.0;
  converged_ = false;
  tap_count_ = 0;
  spiral_step_index_ = 0;
  spiral_search_active_ = false;
  has_valid_hit_ = false;
  best_target_xy_ = Eigen::Vector2d::Zero();
  best_cost_ = 1e9;
  adaptive_alpha_scale_ = 1.0;
}

void AlignmentUpdater::initialize(const Eigen::Vector2d &initial_target_xy, double initial_target_z)
{
  reset();
  initial_target_xy_ = initial_target_xy;
  initial_target_z_ = initial_target_z;
  current_target_xy_ = initial_target_xy;
  current_target_z_ = initial_target_z;
}

Eigen::Vector2d AlignmentUpdater::computeDampedStep(const Eigen::Vector2d &error_xy, const AlignmentConfig &cfg) const
{
  // Damped step: clamp(alpha * adaptive_scale * e_xy, +-max_step_xy) per component
  Eigen::Vector2d raw_step = (cfg.learning_rate_xy * adaptive_alpha_scale_) * error_xy;

  double max_step = cfg.max_step_xy;
  Eigen::Vector2d clamped_step = raw_step.cwiseMin(Eigen::Vector2d(max_step, max_step))
                                     .cwiseMax(Eigen::Vector2d(-max_step, -max_step));

  return clamped_step;
}

bool AlignmentUpdater::isWithinSafetyFence(const Eigen::Vector2d &proposed_correction, const AlignmentConfig &cfg) const
{
  // Check if cumulative offset from initial target exceeds max_total_correction_xy
  Eigen::Vector2d new_target = current_target_xy_ + proposed_correction;
  Eigen::Vector2d offset_from_initial = new_target - initial_target_xy_;

  return offset_from_initial.norm() <= cfg.max_total_correction_xy;
}

Eigen::Vector2d AlignmentUpdater::computeSpiralPoint(const AlignmentConfig &cfg) const
{
  // Archimedean spiral: r = a * theta, where step = 0.6 * R_hammer per revolution
  // We'll use discrete steps around the circle at increasing radii

  double step_size = SPIRAL_STEP_FACTOR * HAMMER_HEAD_RADIUS; // 0.6 * 15mm = 9mm
  int points_per_revolution = 8;                              // 8 points per full revolution

  if (spiral_step_index_ == 0)
  {
    // First point: no offset (already at initial target)
    return Eigen::Vector2d::Zero();
  }

  // Calculate which "ring" and position within that ring
  int ring = (spiral_step_index_ - 1) / points_per_revolution;
  int pos_in_ring = (spiral_step_index_ - 1) % points_per_revolution;

  double radius = step_size * (ring + 1); // Increasing radius per ring

  // Cap at max radius
  if (radius > SPIRAL_MAX_RADIUS)
  {
    radius = SPIRAL_MAX_RADIUS;
  }

  // Angle for this position in the ring
  double angle = 2.0 * M_PI * pos_in_ring / points_per_revolution;

  return Eigen::Vector2d(radius * std::cos(angle), radius * std::sin(angle));
}

AlignmentUpdateResult AlignmentUpdater::update(const AlignmentEstimate &est, const AlignmentConfig &cfg)
{
  AlignmentUpdateResult result;
  tap_count_++;

  // Check if we've exceeded max probe taps
  if (tap_count_ > cfg.max_probe_taps)
  {
    result.converged = false;
    result.taps_remaining = 0;
    return result;
  }

  result.taps_remaining = cfg.max_probe_taps - tap_count_;

  // Handle complete miss (no contact detected)
  if (!est.contact_detected)
  {
    if (has_valid_hit_)
    {
      // We previously hit the nail and stepped off it: revert to best hit and halve step size
      Eigen::Vector2d revert_step = best_target_xy_ - current_target_xy_;
      current_target_xy_ = best_target_xy_;
      adaptive_alpha_scale_ = std::max(0.25, adaptive_alpha_scale_ * 0.5);
      result.target_xy_correction = revert_step;
      result.target_z_new = current_target_z_;
      result.converged = false;
      result.spiral_search_active = false;
      return result;
    }

    spiral_search_active_ = true;
    Eigen::Vector2d spiral_offset = computeSpiralPoint(cfg);
    spiral_step_index_++;

    // Return incremental delta so caller's `target += result.target_xy_correction` lands on initial + spiral_offset
    Eigen::Vector2d new_target = initial_target_xy_ + spiral_offset;
    Eigen::Vector2d delta = new_target - current_target_xy_;
    current_target_xy_ = new_target;

    result.target_xy_correction = delta;
    result.target_z_new = current_target_z_;
    result.converged = false;
    result.spiral_search_active = true;
    return result;
  }

  // Contact detected: reset spiral search flag
  spiral_search_active_ = false;

  // Track best (lowest-error) hit and damp overshoot if error grew
  double cost = est.estimated_error_xy_world.norm();
  if (!has_valid_hit_ || cost < best_cost_)
  {
    has_valid_hit_ = true;
    best_cost_ = cost;
    best_target_xy_ = current_target_xy_;
  }
  else if (cost > best_cost_ * 1.15)
  {
    adaptive_alpha_scale_ = std::max(0.25, adaptive_alpha_scale_ * 0.5);
  }

  // Step 1: Compute damped XY correction
  Eigen::Vector2d xy_correction = computeDampedStep(est.estimated_error_xy_world, cfg);

  // Step 2: Strictly enforce safety fence relative to initial_target_xy_
  Eigen::Vector2d proposed_target = current_target_xy_ + xy_correction;
  Eigen::Vector2d offset_from_initial = proposed_target - initial_target_xy_;
  if (offset_from_initial.norm() > cfg.max_total_correction_xy)
  {
    proposed_target = initial_target_xy_ + offset_from_initial.normalized() * cfg.max_total_correction_xy;
    xy_correction = proposed_target - current_target_xy_;
  }

  // Apply XY correction
  current_target_xy_ = proposed_target;
  result.target_xy_correction = xy_correction;

  // Step 3: Update Z if contact detected
  if (est.contact_detected && est.detected_contact_z > 0.0)
  {
    double new_z = std::max(cfg.min_target_z, est.detected_contact_z + cfg.z_offset);
    current_target_z_ = new_z;
  }
  result.target_z_new = current_target_z_;

  // Step 4: Check convergence criteria
  // Converged when: contact_detected && ||e_xy|| < convergence_tol_xy && tangential_ratio < threshold
  bool xy_converged = (est.estimated_error_xy_world.norm() < cfg.convergence_tol_xy);
  bool ratio_converged = (est.tangential_force_ratio < cfg.tangential_ratio_threshold);

  if (xy_converged && ratio_converged)
  {
    converged_ = true;
  }

  result.converged = converged_;
  result.spiral_search_active = false;

  return result;
}

Eigen::Vector2d AlignmentUpdater::currentTargetXY() const
{
  return current_target_xy_;
}

double AlignmentUpdater::currentTargetZ() const
{
  return current_target_z_;
}

bool AlignmentUpdater::isConverged() const
{
  return converged_;
}

int AlignmentUpdater::tapCount() const
{
  return tap_count_;
}

} // namespace hammer_alignment

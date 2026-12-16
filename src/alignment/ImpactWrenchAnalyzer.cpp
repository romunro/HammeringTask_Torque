#include "ImpactWrenchAnalyzer.h"
#include <cmath>
#include <algorithm>

namespace hammer_alignment
{

ImpactWrenchAnalyzer::ImpactWrenchAnalyzer()
    : ring_buffer_(), head_index_(0), count_(0),
      contact_onset_detected_(false), contact_onset_time_(0.0),
      lh_baseline_at_onset_(sva::ForceVecd::Zero()), nail_baseline_at_onset_(sva::ForceVecd::Zero()),
      X_W_head_at_onset_(sva::PTransformd::Identity()),
      X_W_lh_sensor_at_onset_(sva::PTransformd::Identity()),
      X_W_nail_sensor_at_onset_(sva::PTransformd::Identity())
{
}

void ImpactWrenchAnalyzer::reset()
{
  // Zero heap allocations: just reset indices and flags
  head_index_ = 0;
  count_ = 0;
  contact_onset_detected_ = false;
  contact_onset_time_ = 0.0;
  lh_baseline_at_onset_ = sva::ForceVecd::Zero();
  nail_baseline_at_onset_ = sva::ForceVecd::Zero();
  X_W_head_at_onset_ = sva::PTransformd::Identity();
  X_W_lh_sensor_at_onset_ = sva::PTransformd::Identity();
  X_W_nail_sensor_at_onset_ = sva::PTransformd::Identity();
}

void ImpactWrenchAnalyzer::push(const WrenchSample &s)
{
  // Zero heap allocations: write directly to pre-allocated ring buffer
  ring_buffer_[head_index_] = s;
  head_index_ = (head_index_ + 1) % RING_BUFFER_SIZE;
  if (count_ < RING_BUFFER_SIZE)
  {
    count_++;
  }

  // Contact onset detection: check if this sample crosses threshold
  // Also re-latch if a new impact occurs > 200 ms after an earlier false upswing onset
  const bool allow_onset = !contact_onset_detected_ || ((s.t - contact_onset_time_) > 0.20);
  if (allow_onset)
  {
    if (count_ == 1)
    {
      lh_baseline_at_onset_ = s.lh_wrench;
      if (s.nail_sensor_valid)
      {
        nail_baseline_at_onset_ = s.nail_wrench;
      }
    }
    else
    {
      double lh_force_delta = (s.lh_wrench.force() - lh_baseline_at_onset_.force()).norm();
      bool lh_threshold_crossed = (lh_force_delta >= 15.0);

      bool nail_threshold_crossed = false;
      if (s.nail_sensor_valid)
      {
        double nail_force_delta = (s.nail_wrench.force() - nail_baseline_at_onset_.force()).norm();
        nail_threshold_crossed = (nail_force_delta >= 15.0);
      }

      if (lh_threshold_crossed || nail_threshold_crossed)
      {
        contact_onset_detected_ = true;
        contact_onset_time_ = s.t;
        // Cache transforms at onset for consistent frame transformation
        X_W_head_at_onset_ = s.X_W_head;
        X_W_lh_sensor_at_onset_ = s.X_W_lh_sensor;
        X_W_nail_sensor_at_onset_ = s.X_W_nail_sensor;
      }
      else
      {
        // Smooth rolling pre-contact baseline so initial motion transients decay cleanly
        constexpr double alpha = 0.05;
        lh_baseline_at_onset_.force() = (1.0 - alpha) * lh_baseline_at_onset_.force() + alpha * s.lh_wrench.force();
        lh_baseline_at_onset_.couple() = (1.0 - alpha) * lh_baseline_at_onset_.couple() + alpha * s.lh_wrench.couple();
        if (s.nail_sensor_valid)
        {
          nail_baseline_at_onset_.force() = (1.0 - alpha) * nail_baseline_at_onset_.force() + alpha * s.nail_wrench.force();
          nail_baseline_at_onset_.couple() = (1.0 - alpha) * nail_baseline_at_onset_.couple() + alpha * s.nail_wrench.couple();
        }
      }
    }
  }
}

std::size_t ImpactWrenchAnalyzer::size() const
{
  return count_;
}

bool ImpactWrenchAnalyzer::hasContactOnset() const
{
  return contact_onset_detected_;
}

double ImpactWrenchAnalyzer::contactOnsetTime() const
{
  return contact_onset_time_;
}

void ImpactWrenchAnalyzer::computeBaseline(double t_contact, const AlignmentConfig &cfg,
                                           sva::ForceVecd &lh_baseline, sva::ForceVecd &nail_baseline) const
{
  // Baseline window: [t_c - baseline_start, t_c - baseline_end] in ms
  double t_baseline_start = t_contact - cfg.baseline_window_ms[0] / 1000.0;
  double t_baseline_end = t_contact - cfg.baseline_window_ms[1] / 1000.0;

  sva::ForceVecd lh_sum = sva::ForceVecd::Zero();
  sva::ForceVecd nail_sum = sva::ForceVecd::Zero();
  std::size_t lh_count = 0;
  std::size_t nail_count = 0;

  // Iterate through ring buffer in chronological order
  // If buffer is full, oldest sample is at head_index_; otherwise samples are at 0..count_-1
  std::size_t start_idx = (count_ == RING_BUFFER_SIZE) ? head_index_ : 0;
  for (std::size_t i = 0; i < count_; ++i)
  {
    std::size_t idx = (start_idx + i) % RING_BUFFER_SIZE;
    const WrenchSample &s = ring_buffer_[idx];

    if (s.t >= t_baseline_start && s.t <= t_baseline_end)
    {
      lh_sum.force() += s.lh_wrench.force();
      lh_sum.couple() += s.lh_wrench.couple();
      lh_count++;

      if (s.nail_sensor_valid)
      {
        nail_sum.force() += s.nail_wrench.force();
        nail_sum.couple() += s.nail_wrench.couple();
        nail_count++;
      }
    }
  }

  if (lh_count > 0)
  {
    lh_baseline.force() = lh_sum.force() / static_cast<double>(lh_count);
    lh_baseline.couple() = lh_sum.couple() / static_cast<double>(lh_count);
  }
  else
  {
    lh_baseline = sva::ForceVecd::Zero();
  }

  if (nail_count > 0)
  {
    nail_baseline.force() = nail_sum.force() / static_cast<double>(nail_count);
    nail_baseline.couple() = nail_sum.couple() / static_cast<double>(nail_count);
  }
  else
  {
    nail_baseline = sva::ForceVecd::Zero();
  }
}

void ImpactWrenchAnalyzer::integrateImpulse(double t_start, double t_end,
                                            const sva::ForceVecd &lh_baseline, const sva::ForceVecd &nail_baseline,
                                            Eigen::Vector3d &J_f_head, Eigen::Vector3d &J_m_head,
                                            Eigen::Vector3d &J_f_nail, Eigen::Vector3d &J_m_nail) const
{
  J_f_head.setZero();
  J_m_head.setZero();
  J_f_nail.setZero();
  J_m_nail.setZero();

  // Trapezoidal integration over [t_start, t_end]
  double prev_t = -1.0;
  sva::ForceVecd prev_lh_corrected_head = sva::ForceVecd::Zero();
  sva::ForceVecd prev_nail_corrected = sva::ForceVecd::Zero();

  // Iterate through ring buffer in chronological order
  std::size_t start_idx = (count_ == RING_BUFFER_SIZE) ? head_index_ : 0;
  for (std::size_t i = 0; i < count_; ++i)
  {
    std::size_t idx = (start_idx + i) % RING_BUFFER_SIZE;
    const WrenchSample &s = ring_buffer_[idx];

    if (s.t < t_start || s.t > t_end)
    {
      continue;
    }

    // Subtract baseline in sensor frame
    sva::ForceVecd lh_corrected_sensor(s.lh_wrench.couple() - lh_baseline.couple(),
                                       s.lh_wrench.force() - lh_baseline.force());
    sva::ForceVecd nail_corrected = s.nail_sensor_valid
                                        ? sva::ForceVecd(s.nail_wrench.couple() - nail_baseline.couple(),
                                                         s.nail_wrench.force() - nail_baseline.force())
                                        : sva::ForceVecd::Zero();

    // Transform LH wrench from sensor frame to Hammer_head frame using cached onset transforms
    Eigen::Vector3d f_h, m_h;
    transformLHWrenchToHead(s, lh_corrected_sensor, f_h, m_h);
    sva::ForceVecd lh_corrected_head(m_h, f_h);

    if (prev_t >= 0.0)
    {
      double dt = s.t - prev_t;
      // Trapezoidal rule: integral += 0.5 * (f_prev + f_curr) * dt
      J_f_head += 0.5 * (prev_lh_corrected_head.force() + lh_corrected_head.force()) * dt;
      J_m_head += 0.5 * (prev_lh_corrected_head.couple() + lh_corrected_head.couple()) * dt;

      if (s.nail_sensor_valid)
      {
        J_f_nail += 0.5 * (prev_nail_corrected.force() + nail_corrected.force()) * dt;
        J_m_nail += 0.5 * (prev_nail_corrected.couple() + nail_corrected.couple()) * dt;
      }
    }

    prev_t = s.t;
    prev_lh_corrected_head = lh_corrected_head;
    prev_nail_corrected = nail_corrected;
  }
}

void ImpactWrenchAnalyzer::transformLHWrenchToHead(const WrenchSample &sample, const sva::ForceVecd &lh_wrench,
                                                   Eigen::Vector3d &J_f_head, Eigen::Vector3d &J_m_head) const
{
  // X_S_H = X_W_head * X_W_lh_sensor.inv() transforms from LH sensor frame S to Hammer_head frame H
  sva::PTransformd X_S_H = sample.X_W_head * sample.X_W_lh_sensor.inv();

  // dualMul transforms wrench (couple, force) from S to H
  sva::ForceVecd wrench_H = X_S_H.dualMul(lh_wrench);

  J_f_head = wrench_H.force();
  J_m_head = wrench_H.couple();
}

Eigen::Vector2d ImpactWrenchAnalyzer::computeLHErrorXY(const Eigen::Vector3d &J_f_head, const Eigen::Vector3d &J_m_head,
                                                       const sva::PTransformd &X_W_head, double min_force_threshold) const
{
  // Lever-arm inversion: Δy_H = -J_{m,H,z}/J_{f,H,x}, Δz_H = +J_{m,H,y}/J_{f,H,x}
  // Guard against divide-by-zero and near-90deg orientation singularity
  const double cos_tilt = -X_W_head.rotation()(0, 2);
  if (std::abs(J_f_head.x()) < min_force_threshold || std::abs(cos_tilt) < 0.5)
  {
    return Eigen::Vector2d::Zero();
  }

  double delta_y_H = -J_m_head.z() / J_f_head.x();
  double delta_z_H = +J_m_head.y() / J_f_head.x();

  // The contact offset in head frame is (0, Δy_H, Δz_H) since striking normal is +X_H
  Eigen::Vector3d delta_r_H(0.0, delta_y_H, delta_z_H);

  // Rotate to world frame: X_W_head.rotation() is R_HW (world->head), so transpose gives R_WH (head->world)
  Eigen::Vector3d delta_r_world = X_W_head.rotation().transpose() * delta_r_H;

  // Return XY components in world frame
  return delta_r_world.head<2>();
}

Eigen::Vector2d ImpactWrenchAnalyzer::computeNailErrorXY(const Eigen::Vector3d &J_f_nail, const Eigen::Vector3d &J_m_nail,
                                                         const sva::PTransformd &X_W_nail_sensor, double detected_contact_z,
                                                         double min_force_threshold) const
{
  // Guard against divide-by-zero
  if (std::abs(J_f_nail.z()) < min_force_threshold)
  {
    return Eigen::Vector2d::Zero();
  }

  // Height offset from sensor to contact plane: h = z_contact - z_sensor
  double h = std::clamp(detected_contact_z - X_W_nail_sensor.translation().z(), 0.0, 0.02);

  // CoP calculation in nail sensor frame (sensor Z-axis aligns with world Z)
  // CoP_x = (-J_{m,y} + h J_{f,x}) / J_{f,z}
  // CoP_y = (J_{m,x} + h J_{f,y}) / J_{f,z}
  double cop_x = (-J_m_nail.y() + h * J_f_nail.x()) / J_f_nail.z();
  double cop_y = (+J_m_nail.x() + h * J_f_nail.y()) / J_f_nail.z();

  Eigen::Vector3d cop_local_world = X_W_nail_sensor.rotation().transpose() * Eigen::Vector3d(cop_x, cop_y, 0.0);
  // Un-cheated CoP error: if hammer hits at +cop_local relative to nail center,
  // target must move by -cop_local to center the hammer on the nail (zero moment).
  return -cop_local_world.head<2>();
}

AlignmentEstimate ImpactWrenchAnalyzer::compute(const AlignmentConfig &cfg,
                                                const Eigen::Matrix3d &lambda_eff,
                                                const Eigen::Vector2d &pre_impact_vel_xy) const
{
  AlignmentEstimate estimate;

  if (!contact_onset_detected_ || count_ == 0)
  {
    estimate.contact_detected = false;
    estimate.contact_source = "none";
    return estimate;
  }

  estimate.contact_detected = true;

  // Step 1: Compute baseline over pre-contact window
  sva::ForceVecd lh_baseline, nail_baseline;
  computeBaseline(contact_onset_time_, cfg, lh_baseline, nail_baseline);

  // Step 2: Integrate impulse over post-contact window
  // integrateImpulse already transforms LH wrenches to head frame internally,
  // so J_f_head and J_m_head are directly in Hammer_head frame.
  double t_impulse_end = contact_onset_time_ + cfg.impulse_window_ms / 1000.0;
  Eigen::Vector3d J_f_head, J_m_head, J_f_nail, J_m_nail;
  integrateImpulse(contact_onset_time_, t_impulse_end, lh_baseline, nail_baseline,
                   J_f_head, J_m_head, J_f_nail, J_m_nail);

  estimate.J_f_head = J_f_head;
  estimate.J_m_head = J_m_head;
  estimate.J_f_nail = J_f_nail;
  estimate.J_m_nail = J_m_nail;

  // Step 4: Compute XY error estimates from both sensors
  double min_force_threshold = 1.0; // [N*s] minimum impulse to avoid noise amplification

  Eigen::Vector2d error_xy_lh = computeLHErrorXY(J_f_head, J_m_head, X_W_head_at_onset_, min_force_threshold);
  double detected_contact_z = X_W_head_at_onset_.translation().z();
  Eigen::Vector2d error_xy_nail = computeNailErrorXY(J_f_nail, J_m_nail, X_W_nail_sensor_at_onset_,
                                                      detected_contact_z, min_force_threshold);
  // Subtract residual hammer-head tilt CoP bias on the 7 mm nail head (guarded against sin_tilt == 0 / cos_tilt < 0.5)
  const Eigen::Vector3d n_head_world = X_W_head_at_onset_.rotation().row(0).transpose();
  const double cos_tilt = -n_head_world.z();
  if (std::abs(cos_tilt) < 0.5)
  {
    error_xy_nail.setZero();
  }
  else
  {
    const Eigen::Vector2d n_head_xy = n_head_world.head<2>();
    const double sin_tilt = n_head_xy.norm();
    if (sin_tilt > 1e-6)
    {
      constexpr double kNailRadius = 0.001075;  // 2.15 mm diameter nail head
      constexpr double kTiltSatRad = 0.015;
      const Eigen::Vector2d tilt_cop_bias =
          (-kNailRadius * std::tanh(sin_tilt / kTiltSatRad)) * (n_head_xy / sin_tilt);
      // error_xy_nail == -cop_world, so subtracting tilt_cop_bias from cop_world adds +tilt_cop_bias
      error_xy_nail += tilt_cop_bias;
    }
  }

  // Step 5: Sensor fusion with stale fallback
  bool lh_valid = (std::abs(J_f_head.x()) > min_force_threshold);
  bool nail_valid = cfg.sensor_mode != "lh_only" &&
                    std::abs(J_f_nail.z()) > min_force_threshold;

  if ((cfg.sensor_mode == "nail_only" || cfg.sensor_mode == "fused") && nail_valid)
  {
    estimate.contact_source = "nail";
    estimate.estimated_error_xy_world = error_xy_nail;
  }
  else if (lh_valid)
  {
    // Use LH estimate (either lh_only mode or fallback from stale/invalid nail)
    estimate.contact_source = "lh";
    estimate.estimated_error_xy_world = error_xy_lh;
  }
  else
  {
    // Miss or weak impulse: no valid contact from either sensor.
    // Do NOT declare contact_detected=true here; that would cause false convergence.
    estimate.contact_detected = false;
    estimate.contact_source = "none";
    estimate.estimated_error_xy_world.setZero();
    estimate.converged = false;
    return estimate;
  }

  // Step 6: Compute tangential-to-normal impulse ratio (posture-decoupled when Lambda_eff is valid)
  const bool is_on_nail = (estimate.contact_source == "nail");
  const Eigen::Vector3d J_f_world = is_on_nail
                                        ? (X_W_nail_sensor_at_onset_.rotation().transpose() * J_f_nail)
                                        : (X_W_head_at_onset_.rotation().transpose() * J_f_head);
  if (lambda_eff(2, 2) > 1e-3 && std::abs(J_f_world.z()) > min_force_threshold)
  {
    const double Lzz = lambda_eff(2, 2);
    const Eigen::Vector2d L_xz(lambda_eff(0, 2), lambda_eff(1, 2));
    estimate.lambda_xz_over_zz = L_xz.x() / Lzz;
    estimate.lambda_yz_over_zz = L_xz.y() / Lzz;
    const Eigen::Matrix2d S = lambda_eff.topLeftCorner<2, 2>() - (L_xz * L_xz.transpose()) / Lzz;
    const double sgn = is_on_nail ? -1.0 : 1.0;
    const Eigen::Vector2d J_hat = (L_xz / Lzz) * J_f_world.z() + sgn * (S * (-pre_impact_vel_xy));
    estimate.J_f_xy_inertia_pred = J_hat;
    estimate.J_f_xy_residual = J_f_world.head<2>() - J_hat;
    estimate.tangential_force_ratio = estimate.J_f_xy_residual.norm() / std::abs(J_f_world.z());
  }
  else
  {
    // Fallback to raw tangential ratio when Lambda_eff is unavailable or singular
    if (is_on_nail && std::abs(J_f_nail.z()) > min_force_threshold)
    {
      estimate.tangential_force_ratio = Eigen::Vector2d(J_f_nail.x(), J_f_nail.y()).norm() / std::abs(J_f_nail.z());
    }
    else
    {
      double J_f_x_abs = std::abs(J_f_head.x());
      if (J_f_x_abs > min_force_threshold)
      {
        Eigen::Vector2d J_f_tangent(J_f_head.y(), J_f_head.z());
        estimate.tangential_force_ratio = J_f_tangent.norm() / J_f_x_abs;
      }
      else
      {
        estimate.tangential_force_ratio = 0.0;
      }
    }
  }

  // Step 7: Detected contact Z from head position at onset
  estimate.detected_contact_z = detected_contact_z;

  return estimate;
}

} // namespace hammer_alignment

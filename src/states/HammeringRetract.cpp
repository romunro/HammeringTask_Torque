#include "HammeringRetract.h"
#include "../HammeringTask_Torque.h"
#include <Eigen/Cholesky>
#include <Eigen/SVD>
#include <RBDyn/FD.h>
#include <RBDyn/Jacobian.h>
#include <RBDyn/MultiBodyConfig.h>
#include <mc_rtc/logging.h>
#include <mc_tvm/RobotFrame.h>
#include <algorithm>
#include <cmath>
#include <set>
#include <string>
#include <vector>

namespace
{

struct PredictedPostImpactVel
{
  Eigen::VectorXd v_plus;
  double v_n_minus = 0.0;
  double v_n_plus = 0.0;
  double m_eff = 0.0;
  bool valid = false;
};

/**
 * @brief Compute dynamically consistent post-impact generalized velocity v+
 *        in the bilateral foot-contact nullspace:
 *
 *        v+ = v- + Z * Mc^-1 * Z^T * J_n^T * p_ext,
 *        p_ext = -(1 + c_res) * m_eff * v_n-   (for approaching v_n- < 0).
 */
PredictedPostImpactVel computePredictedPostImpactVelocity(HammeringTask_Torque & ctl, double c_res)
{
  PredictedPostImpactVel res;
  const auto & rob = ctl.robot();
  const auto & mb = rob.mb();
  const auto & mbc = rob.mbc();
  const int N = mb.nrDof();
  if(N <= 0 || !rob.hasFrame(ctl.params_.hammer_head_frame))
  {
    return res;
  }

  // 1. Pre-impact generalized velocity v- (in RBDyn DOF basis matching fullJacobian)
  Eigen::VectorXd v_minus = rbd::dofToVector(mb, mbc.alpha);

  // 2. Mass matrix M0 = M_robot + S^T diag(J_m) S
  //    rbd::ForwardDynamics::computeH() already adds rotorInertia * gearRatio^2 for 1-DOF joints;
  //    add a 0.05 kg*m^2 fallback only if a 1-DOF actuated joint has zero embedded rotor inertia.
  rbd::ForwardDynamics fd(mb);
  fd.computeH(mb, mbc);
  Eigen::MatrixXd M0 = fd.H();
  for(int jIdx = 0; jIdx < mb.nrJoints(); ++jIdx)
  {
    const auto & j = mb.joint(jIdx);
    if(j.dof() == 1)
    {
      int dofPos = mb.jointPosInDof(jIdx);
      double J_refl = j.rotorInertia() * j.gearRatio() * j.gearRatio();
      if(dofPos >= 0 && dofPos < N && J_refl <= 0.0)
      {
        M0(dofPos, dofPos) += 0.05;
      }
    }
  }

  // 3. Collect left-arm DOF indices (the exact DOFs actuated by left_arm_vel_task_ while
  //    LIPM stabilizer + posture task hold the torso/legs stationary). Solving the 3D
  //    sticking-contact impulse in this subspace guarantees J_v_arm * v+_arm = [0, 0, +c_res*|v_n-|]
  //    with zero uncancelled tangential velocity at the hammer tip.
  std::vector<int> arm_dofs;
  arm_dofs.reserve(ctl.left_arm_joints_.size());
  for(const auto & jname : ctl.left_arm_joints_)
  {
    if(rob.hasJoint(jname))
    {
      int jIdx = static_cast<int>(rob.jointIndexByName(jname));
      int dofPos = mb.jointPosInDof(jIdx);
      int dof = mb.joint(jIdx).dof();
      for(int d = 0; d < dof; ++d)
      {
        if(dofPos + d >= 0 && dofPos + d < N)
        {
          arm_dofs.push_back(dofPos + d);
        }
      }
    }
  }
  const int n_arm = static_cast<int>(arm_dofs.size());
  if(n_arm < 3)
  {
    return res;
  }

  // 4. 3D linear Jacobian J_v at hammer head frame restricted to left-arm DOFs
  const auto & frame = rob.frame(ctl.params_.hammer_head_frame);
  auto h_jac = frame.tvm_frame().rbdJacobian();
  Eigen::MatrixXd J_h(6, N);
  h_jac.fullJacobian(mb, h_jac.jacobian(mb, mbc), J_h);
  Eigen::MatrixXd J_v_full = J_h.bottomRows(3);
  Eigen::Vector3d n = ctl.nail_normal_vector_world_frame.normalized();

  Eigen::MatrixXd M_arm(n_arm, n_arm);
  Eigen::MatrixXd J_v_arm(3, n_arm);
  Eigen::VectorXd v_arm_minus(n_arm);
  for(int a = 0; a < n_arm; ++a)
  {
    int da = arm_dofs[static_cast<size_t>(a)];
    v_arm_minus(a) = v_minus(da);
    J_v_arm.col(a) = J_v_full.col(da);
    for(int b = 0; b < n_arm; ++b)
    {
      M_arm(a, b) = M0(da, arm_dofs[static_cast<size_t>(b)]);
    }
  }

  Eigen::Vector3d v_tip_minus_full = J_v_full * v_minus;
  res.v_n_minus = n.dot(v_tip_minus_full);

  // Only apply upward rebound impulse if approaching the nail (v_n- < 0)
  if(res.v_n_minus >= -1e-4)
  {
    res.v_plus = Eigen::VectorXd::Zero(N);
    res.v_n_plus = 0.0;
    res.valid = true;
    return res;
  }

  // 5. Left-arm 3D sticking-contact impulse solve:
  //    Lambda_arm^-1 = J_v_arm * M_arm^-1 * J_v_arm^T  in R^(3x3)
  //    v_tip+ = -c_res * v_n- * n  (purely normal rebound, zero tangential slip)
  Eigen::LLT<Eigen::MatrixXd> llt(M_arm);
  Eigen::MatrixXd W;
  if(llt.info() == Eigen::Success)
  {
    W = llt.solve(J_v_arm.transpose());
  }
  else
  {
    W = M_arm.ldlt().solve(J_v_arm.transpose());
  }

  Eigen::Matrix3d Lambda_inv = J_v_arm * W;
  double inv_m_eff = n.dot(Lambda_inv * n);
  if(inv_m_eff <= 1e-12 || !std::isfinite(inv_m_eff))
  {
    return res;
  }

  res.m_eff = 1.0 / inv_m_eff;
  Eigen::Vector3d v_tip_arm_minus = J_v_arm * v_arm_minus;
  Eigen::Vector3d v_tip_plus_des = -std::clamp(c_res, 0.0, 1.0) * res.v_n_minus * n;
  Eigen::Vector3d dv_tip = v_tip_plus_des - v_tip_arm_minus;
  Eigen::Vector3d p_3d = Lambda_inv.ldlt().solve(dv_tip);
  if(!p_3d.allFinite())
  {
    return res;
  }

  Eigen::VectorXd v_arm_plus = v_arm_minus + W * p_3d;
  res.v_plus = Eigen::VectorXd::Zero(N);
  for(int a = 0; a < n_arm; ++a)
  {
    res.v_plus(arm_dofs[static_cast<size_t>(a)]) = v_arm_plus(a);
  }
  res.v_n_plus = n.dot(J_v_arm * v_arm_plus);
  res.valid = true;
  return res;
}

} // namespace

void HammeringRetract::configure(const mc_rtc::Configuration & /*config*/)
{
  // Configuration is managed by global ControllerParams loader
}

void HammeringRetract::start(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HammeringTask_Torque &>(ctl_);
  ctl.set_sag_compensation_active(false);

  total_time_elapsed_ = 0.0;
  settle_timer_ = 0.0;
  unload_vel_filtered_ = 0.0;
  reached_retract_ = false;
  v_plus_mode_active_ = false;
  transform_task_added_ = false;
  ctl.retract_v_plus_vn_minus = 0.0;
  ctl.retract_v_plus_vn_plus = 0.0;
  ctl.retract_v_plus_active_scale = 0.0;

  // Keep Stop button available during Retract so user can abort a multi-hit sequence cleanly
  ctl.gui()->addElement({}, mc_rtc::gui::Button(ctl.params_.stop_hammering_button_name, [&ctl]() {
    ctl.sequence_stop_requested_ = true;
    mc_rtc::log::info("[HammeringRetract] Stop hammering clicked; will return to idle after retract.");
  }));

  // Only relax left-arm joints in global posture nullspace so legs/torso & LIPM stabilizer remain fully authoritative
  auto posture = ctl.getPostureTask(ctl.robot().name());
  if(posture)
  {
    posture->posture(ctl.robot().mbc().q);
    Eigen::VectorXd dimW = posture->dimWeight();
    dimW.setOnes();
    auto dofOffset = ctl.robot().mb().joint(0).dof();
    for(const auto & jname : ctl.left_arm_joints_)
    {
      if(ctl.robot().hasJoint(jname))
      {
        auto jIdx = static_cast<int>(ctl.robot().jointIndexByName(jname));
        const auto & joint = ctl.robot().mb().joint(jIdx);
        if(joint.dof() > 0 && joint.dof() != 6)
        {
          auto dofIdx = ctl.robot().mb().jointPosInDof(jIdx) - dofOffset;
          if(dofIdx >= 0 && dofIdx + joint.dof() <= dimW.size())
          {
            dimW.segment(dofIdx, joint.dof()).setConstant(0.01);
          }
        }
      }
    }
    posture->dimWeight(dimW);
  }

  // Anchor retract spot to nail XY (no cumulative XY drift over multiple hits) and real impact Z
  ctl.retract_impact_point = ctl.realRobot().frame(ctl.params_.hammer_head_frame).position().translation();
  Eigen::Vector3d anchor(ctl.params_.trajectory.nail_target_position.x(),
                         ctl.params_.trajectory.nail_target_position.y(),
                         ctl.retract_impact_point.z());
  Eigen::Vector3d get_away_target = anchor + ctl.params_.retract.retract_offset;

  // Maintain the swing's strike orientation smoothly so the hammer keeps pointing out (not sideways)
  const Eigen::Matrix3d retract_rot =
      ctl.has_last_swing_orientation_ ? ctl.last_swing_strike_orientation_ : ctl.strike_orientation();
  sva::PTransformd target_transform(retract_rot, get_away_target);

  double target_k = ctl.params_.retract.transform_task_stiffness;
  double target_d = (ctl.params_.retract.transform_task_damping > 0.0)
                        ? ctl.params_.retract.transform_task_damping
                        : 2.0 * std::sqrt(target_k);

  transform_task_ = std::make_shared<mc_tasks::TransformTask>(
      ctl.robot().frame(ctl.params_.hammer_head_frame),
      target_k,
      ctl.params_.retract.transform_task_weight);

  double ori_w = std::clamp(ctl.params_.retract.orientation_dim_weight, 0.0, 1.0);
  Eigen::Vector6d dimW;
  dimW << ori_w, ori_w, ori_w, 1.0, 1.0, 1.0;
  transform_task_->dimWeight(dimW);
  transform_task_->target(target_transform);
  transform_task_->refVelB(sva::MotionVecd::Zero());
  transform_task_->refAccel(sva::MotionVecd::Zero());

  if(ctl.enable_retract_compliancy && ctl.params_.retract.use_v_plus_ref_vel)
  {
    // Option A: Predicted post-impact generalized velocity v+ as left-arm joint-space refVel
    auto pred = computePredictedPostImpactVelocity(ctl, ctl.params_.retract.v_plus_c_res);
    if(pred.valid)
    {
      v_plus_mode_active_ = true;
      ctl.retract_v_plus_vn_minus = pred.v_n_minus;
      ctl.retract_v_plus_vn_plus = pred.v_n_plus;
      ctl.retract_v_plus_active_scale = 1.0;

      const double vp_damping = std::max(1.0, ctl.params_.retract.v_plus_damping);
      // Primary: Cartesian K=0 velocity task guaranteeing vx=0, vy=0, omega=0, vz=+v_n+
      // refVelB expects velocity in the Hammer_head body frame (R_BW * v_world).
      v_plus_cart_vel_world_ = pred.v_n_plus * ctl.nail_normal_vector_world_frame.normalized();
      const Eigen::Vector3d v_plus_body =
          ctl.robot().frame(ctl.params_.hammer_head_frame).position().rotation() * v_plus_cart_vel_world_;
      transform_task_->setGains(0.0, vp_damping);
      transform_task_->refVelB(sva::MotionVecd(Eigen::Vector3d::Zero(), v_plus_body));
      ctl.solver().addTask(transform_task_);
      transform_task_added_ = true;
      ctl.retract_active_stiffness = 0.0;
      ctl.retract_active_damping = vp_damping;

      // Nullspace: dynamically consistent joint-space v+ bias at lower weight than transform_task_
      const double nullspace_weight =
          std::min(ctl.params_.retract.v_plus_weight, 0.1 * ctl.params_.retract.transform_task_weight);
      left_arm_vel_task_ = std::make_shared<mc_tasks::PostureTask>(
          ctl.solver(), ctl.robot().robotIndex(), 0.0, nullspace_weight);
      left_arm_vel_task_->name("HammerRetractLeftArmVel");
      left_arm_vel_task_->selectActiveJoints(ctl.solver(), ctl.left_arm_joints_);
      left_arm_vel_task_->setGains(0.0, vp_damping);

      const auto & rob = ctl.robot();
      const auto & mb = rob.mb();
      const Eigen::Index ref_size = left_arm_vel_task_->refVel().size();
      const int dofOffset = (ref_size == mb.nrDof()) ? 0 : mb.joint(0).dof();
      v_plus_ref_vel_ = Eigen::VectorXd::Zero(ref_size);

      for(const auto & jname : ctl.left_arm_joints_)
      {
        if(!rob.hasJoint(jname)) continue;
        int jIdx = static_cast<int>(rob.jointIndexByName(jname));
        const auto & joint = mb.joint(jIdx);
        if(joint.dof() != 1) continue;

        int fullDof = mb.jointPosInDof(jIdx);
        int refIdx = fullDof - dofOffset;
        if(fullDof >= 0 && fullDof < pred.v_plus.size() && refIdx >= 0 && refIdx < ref_size)
        {
          double v_des = pred.v_plus(fullDof);
          double v_lo = -3.0;
          double v_hi = 3.0;
          if(static_cast<size_t>(jIdx) < rob.vl().size() && !rob.vl()[jIdx].empty()
             && static_cast<size_t>(jIdx) < rob.vu().size() && !rob.vu()[jIdx].empty())
          {
            v_lo = 0.8 * rob.vl()[jIdx][0];
            v_hi = 0.8 * rob.vu()[jIdx][0];
          }
          v_plus_ref_vel_(refIdx) = std::clamp(v_des, v_lo, v_hi);
        }
      }

      left_arm_vel_task_->refVel(v_plus_ref_vel_);
      left_arm_vel_task_->refAccel(Eigen::VectorXd::Zero(ref_size));
      ctl.solver().addTask(left_arm_vel_task_);

      mc_rtc::log::info(
          "[HammeringRetract] Option A v+ retract started (c_res={:.2f}, v_n-={:.3f} -> v_n+={:.3f} m/s, "
          "m_eff={:.2f} kg, D_v+={:.1f}, W_cart={:.0f}, W_null={:.0f}, T_v+={:.2f}s) -> spot [{:.4f}, {:.4f}, {:.4f}] (hit {}/{}).",
          ctl.params_.retract.v_plus_c_res, pred.v_n_minus, pred.v_n_plus, pred.m_eff,
          vp_damping, ctl.params_.retract.transform_task_weight, nullspace_weight, ctl.params_.retract.v_plus_duration,
          get_away_target.x(), get_away_target.y(), get_away_target.z(),
          ctl.number_of_hits, ctl.params_.impact.max_hits);
    }
    else
    {
      mc_rtc::log::warning("[HammeringRetract] Predicted v+ solve failed; falling back to Cartesian viscous retract.");
    }
  }

  if(!v_plus_mode_active_)
  {
    if(ctl.enable_retract_compliancy)
    {
      // Fallback: zero stiffness with pure viscous damping
      double init_k = 0.0;
      double init_d = std::max(1.0, ctl.params_.retract.initial_damping);
      transform_task_->setGains(init_k, init_d);
      ctl.retract_active_stiffness = init_k;
      ctl.retract_active_damping = init_d;
    }
    else
    {
      transform_task_->setGains(target_k, target_d);
      ctl.retract_active_stiffness = target_k;
      ctl.retract_active_damping = target_d;
    }

    ctl.solver().addTask(transform_task_);
    transform_task_added_ = true;

    mc_rtc::log::info(
        "[HammeringRetract] Compliant retract started (K: 0 -> {:.1f} over {:.2f}s) to retract spot [{:.4f}, {:.4f}, {:.4f}] "
        "(hit {}/{}).",
        ctl.params_.retract.transform_task_stiffness, ctl.params_.retract.compliant_ramp_duration,
        get_away_target.x(), get_away_target.y(), get_away_target.z(),
        ctl.number_of_hits, ctl.params_.impact.max_hits);
  }
}

bool HammeringRetract::run(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HammeringTask_Torque &>(ctl_);
  ctl.set_sag_compensation_active(false);
  double dt = ctl.solver().dt();
  total_time_elapsed_ += dt;

  double ramp_duration = ctl.params_.retract.compliant_ramp_duration;
  double target_k = ctl.params_.retract.transform_task_stiffness;
  double target_d = (ctl.params_.retract.transform_task_damping > 0.0)
                        ? ctl.params_.retract.transform_task_damping
                        : 2.0 * std::sqrt(target_k);

  if(ctl.enable_retract_compliancy && transform_task_ && ramp_duration > 0.0)
  {
    if(v_plus_mode_active_)
    {
      // Phase 1 (0 .. T_vp): Cartesian K=0 pure-normal velocity task (primary) + joint-space v+ (nullspace)
      // Phase 2 (T_vp ..): Remove left_arm_vel_task_, zero refVelB, and ramp transform_task_ K: 0 -> target_k
      double T_vp = std::max(0.05, ctl.params_.retract.v_plus_duration);
      double vp_damping = std::max(1.0, ctl.params_.retract.v_plus_damping);
      if(total_time_elapsed_ < T_vp)
      {
        double tau = std::clamp(total_time_elapsed_ / T_vp, 0.0, 1.0);
        double alpha_vp = 0.5 * (1.0 + std::cos(M_PI * tau));
        const Eigen::Vector3d v_plus_body =
            ctl.robot().frame(ctl.params_.hammer_head_frame).position().rotation() * (alpha_vp * v_plus_cart_vel_world_);
        transform_task_->setGains(0.0, vp_damping);
        transform_task_->refVelB(sva::MotionVecd(Eigen::Vector3d::Zero(), v_plus_body));
        if(left_arm_vel_task_)
        {
          left_arm_vel_task_->refVel(alpha_vp * v_plus_ref_vel_);
        }
        ctl.retract_v_plus_active_scale = alpha_vp;
        ctl.retract_active_stiffness = 0.0;
        ctl.retract_active_damping = vp_damping;
      }
      else
      {
        if(left_arm_vel_task_)
        {
          ctl.solver().removeTask(left_arm_vel_task_);
          left_arm_vel_task_.reset();
        }
        ctl.retract_v_plus_active_scale = 0.0;

        double theta = std::clamp((total_time_elapsed_ - T_vp) / ramp_duration, 0.0, 1.0);
        double s = 0.5 * (1.0 - std::cos(M_PI * theta));
        double current_stiffness = s * target_k;
        double current_damping = (1.0 - s) * vp_damping + s * target_d;
        transform_task_->setGains(current_stiffness, current_damping);
        transform_task_->refVelB(sva::MotionVecd::Zero());
        ctl.retract_active_stiffness = current_stiffness;
        ctl.retract_active_damping = current_damping;
      }
    }
    else
    {
      // Fallback Cartesian viscous brake + +Z contact unloading
      double theta = std::clamp(total_time_elapsed_ / ramp_duration, 0.0, 1.0);
      double s = 0.5 * (1.0 - std::cos(M_PI * theta));
      double current_stiffness = s * target_k;
      double init_d = std::max(1.0, ctl.params_.retract.initial_damping);
      double current_damping = init_d + s * (target_d - init_d);
      transform_task_->setGains(current_stiffness, current_damping);

      ctl.retract_active_stiffness = current_stiffness;
      ctl.retract_active_damping = current_damping;

      Eigen::Vector3d n = ctl.nail_normal_vector_world_frame.normalized();
      const sva::PTransformd X_0_cmd = ctl.robot().frame(ctl.params_.hammer_head_frame).position();
      Eigen::Vector3d cmd_pos = X_0_cmd.translation();
      Eigen::Vector3d real_pos = ctl.realRobot().frame(ctl.params_.hammer_head_frame).position().translation();
      double penetration = std::max(0.0, (real_pos - cmd_pos).dot(n));
      double lh_norm = ctl.realRobot().hasForceSensor("LeftHandForceSensor")
                           ? ctl.realRobot().forceSensor("LeftHandForceSensor").force().norm()
                           : 0.0;

      double v_unload_raw = 0.0;
      if(total_time_elapsed_ < 0.6 && (lh_norm > 40.0 || penetration > 0.002))
      {
        double f_excess = std::max(0.0, lh_norm - 40.0);
        v_unload_raw = std::clamp(0.002 * f_excess + 10.0 * penetration, 0.0, 0.50);
      }
      unload_vel_filtered_ = 0.5 * unload_vel_filtered_ + 0.5 * v_unload_raw;
      Eigen::Vector3d v_unload_body = X_0_cmd.rotation() * (unload_vel_filtered_ * n);
      transform_task_->refVelB(sva::MotionVecd(Eigen::Vector3d::Zero(), v_unload_body));
    }
  }

  double trans_err = (transform_task_ && transform_task_added_) ? transform_task_->eval().tail<3>().norm() : 1.0;
  double ee_vel = ctl.hammer_tip_actual_velocity_vector.norm();

  if(!reached_retract_ && total_time_elapsed_ >= std::min(0.3, ramp_duration * 0.25))
  {
    if((trans_err < 0.025 && ee_vel < 0.06) || total_time_elapsed_ >= ctl.params_.retract.timeout)
    {
      reached_retract_ = true;
    }
  }

  if(reached_retract_)
  {
    if(ctl.alignment_active_)
    {
      if(ctl.sequence_stop_requested_)
      {
        ctl.alignment_active_ = false;
        output("STOP");
        return true;
      }
      if(ctl.last_alignment_update_.converged)
      {
        ctl.alignment_active_ = false;
        mc_rtc::log::success("[HammeringRetract] Alignment converged after {} tap(s) (auto_strike={}).",
                             ctl.alignment_tap_index_, ctl.alignment_auto_strike_);
        output(ctl.alignment_auto_strike_ ? "ALIGNED_STRIKE" : "STOP");
        return true;
      }
      if(ctl.alignment_tap_index_ >= ctl.params_.alignment.max_probe_taps)
      {
        mc_rtc::log::warning("[HammeringRetract] Alignment reached max_probe_taps ({}). Stopping.",
                             ctl.params_.alignment.max_probe_taps);
        ctl.alignment_active_ = false;
        output("STOP");
        return true;
      }
      bool stable = (ctl.stabilizing_eval_norm < 0.25 && ctl.stabilizer_dcm_error_norm_ < 0.04 && ee_vel < 0.05);
      settle_timer_ = stable ? (settle_timer_ + dt) : 0.0;
      double hard_timeout = ctl.params_.retract.timeout + ctl.params_.retract.settle_duration + 2.0;
      if(settle_timer_ >= ctl.params_.retract.settle_duration || total_time_elapsed_ >= hard_timeout)
      {
        output("NEXT_PROBE");
        return true;
      }
      return false;
    }

    bool more_hits = (!ctl.sequence_stop_requested_ && ctl.number_of_hits < ctl.params_.impact.max_hits);
    if(!more_hits)
    {
      mc_rtc::log::info(
          "[HammeringRetract] Retract completed (trans_err={:.4f} m, elapsed={:.2f}s, hits={}/{}). Returning to initial.",
          trans_err, total_time_elapsed_, ctl.number_of_hits, ctl.params_.impact.max_hits);
      output("STOP");
      return true;
    }

    // For multi-hit, wait until LIPM stabilizer & hammer are settled before launching next hit from retract spot
    bool stable = (ctl.stabilizing_eval_norm < 0.25 && ctl.stabilizer_dcm_error_norm_ < 0.04 && ee_vel < 0.05);
    if(stable)
    {
      settle_timer_ += dt;
    }
    else
    {
      settle_timer_ = 0.0;
    }

    double hard_timeout = ctl.params_.retract.timeout + ctl.params_.retract.settle_duration + 2.0;
    if(settle_timer_ >= ctl.params_.retract.settle_duration || total_time_elapsed_ >= hard_timeout)
    {
      mc_rtc::log::info(
          "[HammeringRetract] Retract spot stable (trans_err={:.4f} m, stab={:.4f}, dcm_err={:.4f} m). "
          "Launching next hit ({}/{}) directly from retract spot!",
          trans_err, ctl.stabilizing_eval_norm, ctl.stabilizer_dcm_error_norm_,
          ctl.number_of_hits + 1, ctl.params_.impact.max_hits);
      output("NEXT_HIT");
      return true;
    }
  }

  return false;
}

void HammeringRetract::teardown(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HammeringTask_Torque &>(ctl_);
  ctl.set_sag_compensation_active(false);
  ctl.gui()->removeElement({}, ctl.params_.stop_hammering_button_name);

  if(left_arm_vel_task_)
  {
    ctl.solver().removeTask(left_arm_vel_task_);
    left_arm_vel_task_.reset();
  }

  if(transform_task_)
  {
    if(transform_task_added_)
    {
      ctl.solver().removeTask(transform_task_);
      transform_task_added_ = false;
    }
    transform_task_.reset();
  }

  auto posture = ctl.getPostureTask(ctl.robot().name());
  if(posture)
  {
    Eigen::VectorXd dimW = posture->dimWeight();
    dimW.setOnes();
    posture->dimWeight(dimW);
    posture->posture(ctl.robot().mbc().q);
  }

  ctl.retract_active_stiffness = 0.0;
  ctl.retract_active_damping = 0.0;
  ctl.retract_v_plus_active_scale = 0.0;
  v_plus_mode_active_ = false;
  mc_rtc::log::info("[HammeringRetract] Retract completed and task removed.");
}

EXPORT_SINGLE_STATE("HammeringRetract", HammeringRetract)

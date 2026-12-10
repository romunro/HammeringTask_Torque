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

  // 3. Bilateral support contact Jacobian J_c from active solver contacts
  std::set<std::string> unique_surfaces;
  for(const auto & c : ctl.solver().contacts())
  {
    if(c.r1Index() == rob.robotIndex() && c.r1Surface())
    {
      unique_surfaces.insert(c.r1Surface()->name());
    }
    else if(c.r2Index() == rob.robotIndex() && c.r2Surface())
    {
      unique_surfaces.insert(c.r2Surface()->name());
    }
  }

  std::vector<std::string> surfaces(unique_surfaces.begin(), unique_surfaces.end());
  Eigen::MatrixXd Z;
  if(!surfaces.empty())
  {
    Eigen::MatrixXd J_c = Eigen::MatrixXd::Zero(6 * static_cast<Eigen::Index>(surfaces.size()), N);
    for(size_t i = 0; i < surfaces.size(); ++i)
    {
      if(rob.hasSurface(surfaces[i]))
      {
        const auto & surf = rob.surface(surfaces[i]);
        rbd::Jacobian c_jac(mb, surf.bodyName());
        Eigen::MatrixXd J_full(6, N);
        c_jac.fullJacobian(mb, c_jac.jacobian(mb, mbc), J_full);
        J_c.middleRows(static_cast<Eigen::Index>(i) * 6, 6) = J_full;
      }
    }
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(J_c, Eigen::ComputeFullV);
    svd.setThreshold(1e-6);
    int rank = static_cast<int>(svd.rank());
    int nr = N - rank;
    if(nr <= 0)
    {
      return res;
    }
    Z = svd.matrixV().rightCols(nr);
  }
  else
  {
    Z = Eigen::MatrixXd::Identity(N, N);
  }

  // 4. Impact normal Jacobian J_n at hammer head frame
  const auto & frame = rob.frame(ctl.params_.hammer_head_frame);
  auto h_jac = frame.tvm_frame().rbdJacobian();
  Eigen::MatrixXd J_h(6, N);
  h_jac.fullJacobian(mb, h_jac.jacobian(mb, mbc), J_h);
  Eigen::Vector3d n = ctl.nail_normal_vector_world_frame.normalized();
  Eigen::RowVectorXd J_n = n.transpose() * J_h.bottomRows(3);

  res.v_n_minus = J_n.dot(v_minus);

  // Only apply upward rebound impulse if approaching the nail (v_n- < 0)
  if(res.v_n_minus >= -1e-4)
  {
    res.v_plus = Eigen::VectorXd::Zero(N);
    res.v_n_plus = 0.0;
    res.valid = true;
    return res;
  }

  // 5. Reduced-space impulse solve: Mc = Z^T M0 Z
  Eigen::MatrixXd Mc = Z.transpose() * M0 * Z;
  Eigen::VectorXd J_nc_T = Z.transpose() * J_n.transpose();

  Eigen::LLT<Eigen::MatrixXd> llt(Mc);
  Eigen::VectorXd w;
  if(llt.info() == Eigen::Success)
  {
    w = llt.solve(J_nc_T);
  }
  else
  {
    w = Mc.ldlt().solve(J_nc_T);
  }

  double inv_m_eff = J_nc_T.dot(w);
  if(inv_m_eff <= 1e-12 || !std::isfinite(inv_m_eff))
  {
    return res;
  }

  res.m_eff = 1.0 / inv_m_eff;
  double p_ext = -(1.0 + std::clamp(c_res, 0.0, 1.0)) * res.m_eff * res.v_n_minus;
  res.v_plus = v_minus + Z * (w * p_ext);
  res.v_n_plus = J_n.dot(res.v_plus);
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

      left_arm_vel_task_ = std::make_shared<mc_tasks::PostureTask>(
          ctl.solver(), ctl.robot().robotIndex(), 0.0, ctl.params_.retract.v_plus_weight);
      left_arm_vel_task_->name("HammerRetractLeftArmVel");
      left_arm_vel_task_->selectActiveJoints(ctl.solver(), ctl.left_arm_joints_);
      left_arm_vel_task_->setGains(0.0, std::max(1.0, ctl.params_.retract.v_plus_damping));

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

      // Defer adding transform_task_ until t >= v_plus_duration (TVM caches task weight at addTask).
      // At handoff, transform_task_ enters at full weight with K = 0.0 -> target_k (zero snap).
      transform_task_->setGains(0.0, target_d);
      ctl.retract_active_stiffness = 0.0;
      ctl.retract_active_damping = target_d;

      mc_rtc::log::info(
          "[HammeringRetract] Option A v+ retract started (c_res={:.2f}, v_n-={:.3f} -> v_n+={:.3f} m/s, "
          "m_eff={:.2f} kg, D_v+={:.1f}, W_v+={:.0f}, T_v+={:.2f}s) -> spot [{:.4f}, {:.4f}, {:.4f}] (hit {}/{}).",
          ctl.params_.retract.v_plus_c_res, pred.v_n_minus, pred.v_n_plus, pred.m_eff,
          ctl.params_.retract.v_plus_damping, ctl.params_.retract.v_plus_weight, ctl.params_.retract.v_plus_duration,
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
      // Phase 1 (0 .. T_vp): Track smoothly decaying predicted v+ on left-arm joints with K = 0
      // Phase 2 (T_vp ..): Remove left_arm_vel_task_ and add transform_task_ at full weight with K: 0 -> target_k
      double T_vp = std::max(0.05, ctl.params_.retract.v_plus_duration);
      if(total_time_elapsed_ < T_vp)
      {
        double tau = std::clamp(total_time_elapsed_ / T_vp, 0.0, 1.0);
        double alpha_vp = 0.5 * (1.0 + std::cos(M_PI * tau));
        if(left_arm_vel_task_)
        {
          left_arm_vel_task_->refVel(alpha_vp * v_plus_ref_vel_);
        }
        ctl.retract_v_plus_active_scale = alpha_vp;
        ctl.retract_active_stiffness = 0.0;
        ctl.retract_active_damping = ctl.params_.retract.v_plus_damping;
      }
      else
      {
        if(left_arm_vel_task_)
        {
          ctl.solver().removeTask(left_arm_vel_task_);
          left_arm_vel_task_.reset();
        }
        ctl.retract_v_plus_active_scale = 0.0;

        if(!transform_task_added_)
        {
          transform_task_->setGains(0.0, target_d);
          transform_task_->refVelB(sva::MotionVecd::Zero());
          ctl.solver().addTask(transform_task_);
          transform_task_added_ = true;
        }

        double theta = std::clamp((total_time_elapsed_ - T_vp) / ramp_duration, 0.0, 1.0);
        double s = 0.5 * (1.0 - std::cos(M_PI * theta));
        double current_stiffness = s * target_k;
        transform_task_->setGains(current_stiffness, target_d);
        transform_task_->refVelB(sva::MotionVecd::Zero());
        ctl.retract_active_stiffness = current_stiffness;
        ctl.retract_active_damping = target_d;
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

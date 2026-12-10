#include "HammeringTask_Torque.h"
#include <fmt/format.h>

void HammeringTask_Torque::add_logs()
{
  logger().addLogEntry("Hammer tip velocity controller", this, [this]() { return end_effector_velocity; });
  logger().addLogEntry("ImpulsiveTorquePredicted_Qptorque", this, [this]() { return tau_imp; });
  logger().addLogEntry("ImpulsiveTorquePredicted_Actual", this, [this]() { return tau_imp_act; });
  logger().addLogEntry("ImpulsiveTorquePredicted_derivative", this, [this]() { return tau_imp_derivate; });
  logger().addLogEntry("ImpulsiveTorquePredicted_derivative_qp", this, [this]() { return tau_imp_derivate_qp; });
  logger().addLogEntry("ImpulsiveTorquePredicted_derivative_actual", this, [this]() { return tau_imp_derivate_act; });
  logger().addLogEntry("ImpulsiveTorquePredicted_actual_numderivative", this, [this]() { return tau_imp_derivate_num; });
  logger().addLogEntry("ImpulsiveTorquePredicted_numderivative", this, [this]() { return tau_imp_derivate_num; });
  logger().addLogEntry("ImpulsiveTorquePredicted_low_limit_derivative", this, [this]() { return tau_imp_derivate_low_limit; });
  logger().addLogEntry("ImpulsiveTorquePredicted_high_limit_derivative", this, [this]() { return tau_imp_derivate_high_limit; });
  logger().addLogEntry("ImpulsiveTorquesimulated_speed", this, [this]() { return tau_imp_true_speed; });
  logger().addLogEntry("ImpulsiveTorquesimulated_force", this, [this]() { return tau_imp_true_force; });
  logger().addLogEntry("Effective mass [kg]", this, [this]() { return effective_mass; });
  logger().addLogEntry("Effective mass derivative", this, [this]() { return effective_mass_d; });
  logger().addLogEntry("Effective mass double derivative", this, [this]() { return effective_mass_dd; });
  logger().addLogEntry("Effective mass diff checker", this, [this]() { return eff_mass_diff_checker; });
  logger().addLogEntry("Hammer tip velocity [m/s]", this, [this]() { return hammer_tip_actual_velocity_vector; });
  logger().addLogEntry("Hammer tip reference bezier velocity [m/s]", this, [this]() { return hammer_tip_reference_velocity_vector; });
  logger().addLogEntry("Hammer tip position [m]", this, [this]() { return hammer_tip_actual_position_vector; });
  logger().addLogEntry("Hammer tip position real robot [m]", this, [this]() { return hammer_tip_actual_position_vector_realrobot; });
  logger().addLogEntry("floating base body sensor_position", this, [this]() { return floatingBaseSensor_ ? floatingBaseSensor_->position() : Eigen::Vector3d::Zero(); });
  logger().addLogEntry("floating base body sensor_orientation", this, [this]() { return floatingBaseSensor_ ? floatingBaseSensor_->orientation() : Eigen::Quaterniond::Identity(); });
  logger().addLogEntry("floating base body sensor_linearvelocity", this, [this]() { return floatingBaseSensor_ ? floatingBaseSensor_->linearVelocity() : Eigen::Vector3d::Zero(); });
  logger().addLogEntry("floating base body sensor_angularvelocity", this, [this]() { return floatingBaseSensor_ ? floatingBaseSensor_->angularVelocity() : Eigen::Vector3d::Zero(); });
  logger().addLogEntry("floating base body sensor_linearacceleration", this, [this]() { return floatingBaseSensor_ ? floatingBaseSensor_->linearAcceleration() : Eigen::Vector3d::Zero(); });
  logger().addLogEntry("floating base body sensor_angularacceleration", this, [this]() { return floatingBaseSensor_ ? floatingBaseSensor_->angularAcceleration() : Eigen::Vector3d::Zero(); });
  logger().addLogEntry("floating base observer error position", this, [this]() { return floating_base_position_observer_error; });
  logger().addLogEntry("Robot left hand force sensor", this, [this]() { return robot().forceSensor("LeftHandForceSensor").force(); });
  logger().addLogEntry("Hammer tip observer error position", this, [this]() { return hammer_tip_position_observer_error; });
  logger().addLogEntry("Projected momentum of hammer tip [kgm/s]", this, [this]() { return projected_momentum_of_hammer_tip; });
  logger().addLogEntry("bspline_active", this, [this]() { return 100 * bspline_active_; });
  logger().addLogEntry("Stabilizing_speed_norm", this, [this]() { return stabilizing_speed_norm; });
  logger().addLogEntry("Stabilizing_eval_norm", this, [this]() { return stabilizing_eval_norm; });
  logger().addLogEntry("Completed_trajectories", this, [this]() { return trajectories_executed; });
  logger().addLogEntry("Number of hits", this, [this]() { return number_of_hits; });

  logger().addLogEntry("posture_task_weight", this, [this]() {
    auto p = getPostureTask(robot().name());
    return p ? p->weight() : 0.0;
  });
  logger().addLogEntry("posture_task_stiffness", this, [this]() {
    auto p = getPostureTask(robot().name());
    return p ? p->stiffness() : 0.0;
  });

  // -------------------------------------------------------------------------
  // Grouped Constraints & Tasks logging:
  // DOF Indexing and Floating Base Considerations:
  // - MultiBody joint 0 is the 6-DOF floating base (DOFs 0..5).
  // - Actuated joints begin at MultiBody DOF index 6 (posInDof >= 6).
  // - Vectors sized robot().mb().nrDof() (e.g. tau_imp, tau_imp_act,
  //   tau_imp_derivate, limits().tl, limits().tu, qdm, etc.) include the 6 DOFs
  //   of the floating base at indices 0..5, so actuated joints are at index 'dof'.
  // - PostureTask dimWeight has dimension (nrDof - 6), so its index is dof - 6.
  // - robot().mbc().q, robot().mbc().alpha, robot().mbc().jointTorque, and
  //   robot().ql(), qu(), tl(), tu() are indexed by MultiBody joint index 'jIndex'.
  // -------------------------------------------------------------------------
  int floatingBaseDofs = robot().mb().nrJoints() > 0 ? robot().mb().joint(0).dof() : 0;

  for(size_t jIndex = 0; jIndex < robot().mb().nrJoints(); ++jIndex)
  {
    const auto & joint = robot().mb().joint(static_cast<int>(jIndex));
    if(joint.type() == rbd::Joint::Free) continue; // Skip floating base
    if(joint.dof() == 0) continue;                 // Skip fixed joints

    const auto & jname = joint.name();
    int dof = static_cast<int>(robot().mb().jointPosInDof(static_cast<int>(jIndex)));
    int dofIndex_posture = dof - floatingBaseDofs;

    // 1. Impulsive Torque Derivative Constraint Set (actual, qp, num, lower, upper)
    std::string p_imp_deriv = fmt::format("Constraints_ImpulsiveTorqueDerivative_{:02d}_{}", dof, jname);
    logger().addLogEntry(p_imp_deriv + "_actual", this, [this, dof]() {
      return (tau_imp_derivate_act.size() > dof) ? tau_imp_derivate_act(dof) : 0.0;
    });
    logger().addLogEntry(p_imp_deriv + "_qp", this, [this, dof]() {
      return (tau_imp_derivate_qp.size() > dof) ? tau_imp_derivate_qp(dof) : 0.0;
    });
    logger().addLogEntry(p_imp_deriv + "_num", this, [this, dof]() {
      return (tau_imp_derivate_num.size() > dof) ? tau_imp_derivate_num(dof) : 0.0;
    });
    logger().addLogEntry(p_imp_deriv + "_lower", this, [this, dof]() {
      return (tau_imp_derivate_low_limit.size() > dof) ? tau_imp_derivate_low_limit(dof) : 0.0;
    });
    logger().addLogEntry(p_imp_deriv + "_upper", this, [this, dof]() {
      return (tau_imp_derivate_high_limit.size() > dof) ? tau_imp_derivate_high_limit(dof) : 0.0;
    });

    // 2. Impulsive Torque Constraint Set (actual, QP command, lower limit, upper limit, simulated speed/force)
    std::string p_imp_tau = fmt::format("Constraints_ImpulsiveTorque_{:02d}_{}", dof, jname);
    logger().addLogEntry(p_imp_tau + "_actual", this, [this, dof]() {
      return (tau_imp_act.size() > dof) ? tau_imp_act(dof) : 0.0;
    });
    logger().addLogEntry(p_imp_tau + "_actual_abs", this, [this, dof]() {
      return (tau_imp_act.size() > dof) ? std::abs(tau_imp_act(dof)) : 0.0;
    });
    logger().addLogEntry(p_imp_tau + "_qp", this, [this, dof]() {
      return (tau_imp.size() > dof) ? tau_imp(dof) : 0.0;
    });
    logger().addLogEntry(p_imp_tau + "_qp_abs", this, [this, dof]() {
      return (tau_imp.size() > dof) ? std::abs(tau_imp(dof)) : 0.0;
    });
    logger().addLogEntry(p_imp_tau + "_lower", this, [this, dof]() {
      if(impulseConstraint && impulsive_constraint_flag && impulseConstraint->EffectiveLambda().size() > dof)
      {
        return impulseConstraint->TorqueLowerLimit()(dof);
      }
      return (robot().tvmRobot().limits().tl.size() > dof) ? (robot().tvmRobot().limits().tl(dof) * params_.impulse.limit_multiplier) : 0.0;
    });
    logger().addLogEntry(p_imp_tau + "_upper", this, [this, dof]() {
      if(impulseConstraint && impulsive_constraint_flag && impulseConstraint->EffectiveLambda().size() > dof)
      {
        return impulseConstraint->TorqueHigherLimit()(dof);
      }
      return (robot().tvmRobot().limits().tu.size() > dof) ? (robot().tvmRobot().limits().tu(dof) * params_.impulse.limit_multiplier) : 0.0;
    });
    logger().addLogEntry(p_imp_tau + "_sim_speed", this, [this, dof]() {
      return (tau_imp_true_speed.size() > dof) ? tau_imp_true_speed(dof) : 0.0;
    });
    logger().addLogEntry(p_imp_tau + "_sim_speed_abs", this, [this, dof]() {
      return (tau_imp_true_speed.size() > dof) ? std::abs(tau_imp_true_speed(dof)) : 0.0;
    });
    logger().addLogEntry(p_imp_tau + "_sim_force", this, [this, dof]() {
      return (tau_imp_true_force.size() > dof) ? tau_imp_true_force(dof) : 0.0;
    });
    logger().addLogEntry(p_imp_tau + "_sim_force_abs", this, [this, dof]() {
      return (tau_imp_true_force.size() > dof) ? std::abs(tau_imp_true_force(dof)) : 0.0;
    });

    // 2b. Analytical Peak Torque CBF Constraint entries (predicted, limit, margin)
    int actDof = dof - 6;
    if(actDof >= 0 && actDof < 35)
    {
      std::string p_peak_tau = fmt::format("Constraints_PeakTorque_{:02d}_{}", actDof, jname);
      logger().addLogEntry(p_peak_tau + "_predicted", this, [this, actDof]() {
        if(peakTorqueConstraint && peak_torque_cbf_active)
        {
          const auto & p = peakTorqueConstraint->predictedPeakTorques();
          return (p.size() > actDof) ? p(actDof) : 0.0;
        }
        return 0.0;
      });
      logger().addLogEntry(p_peak_tau + "_limit", this, [this, actDof]() {
        if(peakTorqueConstraint && peak_torque_cbf_active)
        {
          const auto & lim = peakTorqueConstraint->torqueLimits();
          return (lim.size() > actDof) ? lim(actDof) : 0.0;
        }
        return 0.0;
      });
      logger().addLogEntry(p_peak_tau + "_margin", this, [this, actDof]() {
        if(peakTorqueConstraint && peak_torque_cbf_active)
        {
          const auto & m = peakTorqueConstraint->cbfMargins();
          return (m.size() > actDof) ? m(actDof) : 0.0;
        }
        return 0.0;
      });
      logger().addLogEntry(p_peak_tau + "_rhs", this, [this, actDof]() {
        if(peakTorqueConstraint && peak_torque_cbf_active && peakTorqueConstraint->function())
        {
          const auto & r = peakTorqueConstraint->function()->rightHandSide();
          return (r.size() > actDof) ? r(actDof) : 0.0;
        }
        return 0.0;
      });
      logger().addLogEntry(p_peak_tau + "_lhs", this, [this, actDof]() {
        if(peakTorqueConstraint && peak_torque_cbf_active)
        {
          const auto & Jv = peakTorqueConstraint->jacobianV();
          const auto & aD = robot().tvmRobot().alphaD()->value();
          if(Jv.rows() > actDof && Jv.cols() == aD.size())
          {
            return Jv.row(actDof).dot(aD);
          }
        }
        return 0.0;
      });
      logger().addLogEntry(p_peak_tau + "_Jv_norm", this, [this, actDof]() {
        if(peakTorqueConstraint && peak_torque_cbf_active)
        {
          const auto & Jv = peakTorqueConstraint->jacobianV();
          return (Jv.rows() > actDof) ? Jv.row(actDof).norm() : 0.0;
        }
        return 0.0;
      });
    }

    // 3. Robot Joint Torque Limits Constraint Set (actual, lower, upper)
    std::string p_joint_tau = fmt::format("Constraints_JointTorque_{:02d}_{}", dof, jname);
    logger().addLogEntry(p_joint_tau + "_actual", this, [this, jIndex]() {
      const auto & jt = robot().mbc().jointTorque;
      return (jt.size() > jIndex && !jt[jIndex].empty()) ? jt[jIndex][0] : 0.0;
    });
    logger().addLogEntry(p_joint_tau + "_lower", this, [this, dof]() {
      return (robot().tvmRobot().limits().tl.size() > dof) ? robot().tvmRobot().limits().tl(dof) : 0.0;
    });
    logger().addLogEntry(p_joint_tau + "_upper", this, [this, dof]() {
      return (robot().tvmRobot().limits().tu.size() > dof) ? robot().tvmRobot().limits().tu(dof) : 0.0;
    });

    // 4. Robot Joint Velocity Limits Constraint Set (actual, command, lower, upper)
    std::string p_joint_vel = fmt::format("Constraints_JointVelocity_{:02d}_{}", dof, jname);
    logger().addLogEntry(p_joint_vel + "_actual", this, [this, dof]() {
      return (qdm.size() > dof) ? qdm(dof) : 0.0;
    });
    logger().addLogEntry(p_joint_vel + "_command", this, [this, dof]() {
      const auto & alpha = robot().tvmRobot().alpha()->value();
      return (alpha.size() > dof) ? alpha(dof) : 0.0;
    });
    logger().addLogEntry(p_joint_vel + "_lower", this, [this, dof]() {
      return (robot().tvmRobot().limits().vl.size() > dof) ? robot().tvmRobot().limits().vl(dof) : 0.0;
    });
    logger().addLogEntry(p_joint_vel + "_upper", this, [this, dof]() {
      return (robot().tvmRobot().limits().vu.size() > dof) ? robot().tvmRobot().limits().vu(dof) : 0.0;
    });

    // 5. Robot Joint Position Limits Constraint Set (actual, lower, upper)
    std::string p_joint_pos = fmt::format("Constraints_JointPosition_{:02d}_{}", dof, jname);
    logger().addLogEntry(p_joint_pos + "_actual", this, [this, jIndex]() {
      const auto & q = robot().mbc().q;
      return (q.size() > jIndex && !q[jIndex].empty()) ? q[jIndex][0] : 0.0;
    });
    logger().addLogEntry(p_joint_pos + "_lower", this, [this, jIndex]() {
      const auto & ql = robot().ql();
      return (ql.size() > jIndex && !ql[jIndex].empty()) ? ql[jIndex][0] : 0.0;
    });
    logger().addLogEntry(p_joint_pos + "_upper", this, [this, jIndex]() {
      const auto & qu = robot().qu();
      return (qu.size() > jIndex && !qu[jIndex].empty()) ? qu[jIndex][0] : 0.0;
    });

    // 6. Posture Task per joint Set (weight, stiffness, dimWeight)
    std::string p_posture = fmt::format("Tasks_Posture_{:02d}_{}", dof, jname);
    logger().addLogEntry(p_posture + "_weight", this, [this, dofIndex_posture]() {
      auto p = getPostureTask(robot().name());
      if(!p) return 0.0;
      const auto & dw = p->dimWeight();
      if(dofIndex_posture >= 0 && dofIndex_posture < dw.size())
      {
        return p->weight() * dw(dofIndex_posture);
      }
      return p->weight();
    });
    logger().addLogEntry(p_posture + "_stiffness", this, [this, dofIndex_posture]() {
      auto p = getPostureTask(robot().name());
      if(!p) return 0.0;
      const auto & dw = p->dimWeight();
      if(dofIndex_posture >= 0 && dofIndex_posture < dw.size() && dw(dofIndex_posture) <= 1e-6)
      {
        return 0.0;
      }
      return p->stiffness();
    });
    logger().addLogEntry(p_posture + "_dimWeight", this, [this, dofIndex_posture]() {
      auto p = getPostureTask(robot().name());
      if(!p) return 0.0;
      const auto & dw = p->dimWeight();
      if(dofIndex_posture >= 0 && dofIndex_posture < dw.size())
      {
        return dw(dofIndex_posture);
      }
      return 1.0;
    });

    // Legacy posture entries for backwards compatibility
    logger().addLogEntry("posture_weight_" + jname, this, [this, dofIndex_posture]() {
      auto p = getPostureTask(robot().name());
      if(!p) return 0.0;
      const auto & dw = p->dimWeight();
      if(dofIndex_posture >= 0 && dofIndex_posture < dw.size())
      {
        return p->weight() * dw(dofIndex_posture);
      }
      return p->weight();
    });
    logger().addLogEntry("posture_stiffness_" + jname, this, [this, dofIndex_posture]() {
      auto p = getPostureTask(robot().name());
      if(!p) return 0.0;
      const auto & dw = p->dimWeight();
      if(dofIndex_posture >= 0 && dofIndex_posture < dw.size() && dw(dofIndex_posture) <= 1e-6)
      {
        return 0.0;
      }
      return p->stiffness();
    });
    logger().addLogEntry("posture_dimWeight_" + jname, this, [this, dofIndex_posture]() {
      auto p = getPostureTask(robot().name());
      if(!p) return 0.0;
      const auto & dw = p->dimWeight();
      if(dofIndex_posture >= 0 && dofIndex_posture < dw.size())
      {
        return dw(dofIndex_posture);
      }
      return 1.0;
    });

    // 7. Joint Friction Torque (simulation friction & feedforward compensation)
    std::string p_friction = fmt::format("JointFriction_{:02d}_{}", dof, jname);
    logger().addLogEntry(p_friction, this, [this, jname]() {
      for(size_t k = 0; k < robot().refJointOrder().size() && k < sim_friction_torques_.size(); ++k)
      {
        if(robot().refJointOrder()[k] == jname)
        {
          return sim_friction_torques_[k];
        }
      }
      return 0.0;
    });
    logger().addLogEntry(p_friction + "_sim", this, [this, jname]() {
      for(size_t k = 0; k < robot().refJointOrder().size() && k < sim_friction_torques_.size(); ++k)
      {
        if(robot().refJointOrder()[k] == jname)
        {
          return sim_friction_torques_[k];
        }
      }
      return 0.0;
    });
    logger().addLogEntry(p_friction + "_comp", this, [this, jname]() {
      for(size_t k = 0; k < robot().refJointOrder().size() && k < joint_friction_torques_.size(); ++k)
      {
        if(robot().refJointOrder()[k] == jname)
        {
          return joint_friction_torques_[k];
        }
      }
      return 0.0;
    });
    // 8. Hardware Motor Current (from JointSensor)
    std::string p_curr = fmt::format("JointMotorCurrent_{:02d}_{}", dof, jname);
    logger().addLogEntry(p_curr, this, [this, jname]() {
      return realRobot().jointHasJointSensor(jname) ? realRobot().jointJointSensor(jname).motorCurrent() : 0.0;
    });
  }

  logger().addLogEntry("BertecForceSensor_connected", this, [this]() { return bertec_connected_ ? 1 : 0; });
  logger().addLogEntry("BertecForceSensor_wrench", this, [this]() { return bertec_wrench_; });
  logger().addLogEntry("BertecForceSensor_force", this, [this]() { return bertec_wrench_.force(); });
  logger().addLogEntry("BertecForceSensor_force_norm", this, [this]() { return bertec_wrench_.force().norm(); });
  logger().addLogEntry("HammeringSwing_exit_reason", this, [this]() { return swing_exit_reason_; });
  logger().addLogEntry("last_bertec_impact_z", this, [this]() { return last_bertec_impact_z_; });
  logger().addLogEntry("bertec_triggered_last_hit", this, [this]() { return bertec_triggered_last_hit_ ? 1 : 0; });
  logger().addLogEntry("last_impact_lh_force_norm", this, [this]() { return last_impact_lh_force_norm_; });
  logger().addLogEntry("last_impact_lh_force", this, [this]() { return last_impact_lh_force_vec_; });
  logger().addLogEntry("last_impact_bertec_force_norm", this, [this]() { return last_impact_bertec_force_norm_; });
  logger().addLogEntry("last_impact_bertec_force", this, [this]() { return last_impact_bertec_force_vec_; });
  logger().addLogEntry("nail_target_position", this, [this]() { return params_.trajectory.nail_target_position; });
  logger().addLogEntry("retract_active_stiffness", this, [this]() { return retract_active_stiffness; });
  logger().addLogEntry("retract_active_damping", this, [this]() { return retract_active_damping; });
  logger().addLogEntry("stabilizer_dcm_error_norm", this, [this]() { return stabilizer_dcm_error_norm_; });
  logger().addLogEntry("stabilizer_zmp_error_norm", this, [this]() { return stabilizer_zmp_error_norm_; });
  logger().addLogEntry("max_arm_tracking_error", this, [this]() { return max_arm_tracking_error_; });
  logger().addLogEntry("max_arm_motor_current", this, [this]() { return max_arm_motor_current_; });
  logger().addLogEntry("friction_compensation_enabled", this, [this]() { return enable_friction_compensation_; });
  logger().addLogEntry("peak_torque_cbf_active", this, [this]() { return peak_torque_cbf_active; });
  logger().addLogEntry("peak_torque_cbf_worker_solve_ms", this, [this]() {
    return (peakTorqueConstraint && peak_torque_cbf_active) ? peakTorqueConstraint->lastSolveTimeMs() : 0.0;
  });
  logger().addLogEntry("peak_torque_cbf_effective_horizon_ms", this, [this]() {
    return (peakTorqueConstraint && peak_torque_cbf_active) ? peakTorqueConstraint->lastEffectiveHorizon() * 1000.0 : 0.0;
  });
  logger().addLogEntry("peak_torque_cbf_omega_min", this, [this]() {
    return (peakTorqueConstraint && peak_torque_cbf_active) ? peakTorqueConstraint->lastOmegaMin() : 0.0;
  });
  logger().addLogEntry("peak_torque_cbf_T_sim_0_ms", this, [this]() {
    return (peakTorqueConstraint && peak_torque_cbf_active) ? peakTorqueConstraint->lastTSim0() * 1000.0 : 0.0;
  });
  logger().addLogEntry("peak_torque_cbf_buffer_seq", this, [this]() {
    return (peakTorqueConstraint && peak_torque_cbf_active) ? peakTorqueConstraint->updateSeq() : 0;
  });
  logger().addLogEntry("peak_torque_cbf_gamma", this, [this]() {
    return (peakTorqueConstraint && peakTorqueConstraint->function())
               ? peakTorqueConstraint->function()->gamma()
               : params_.peak_torque.gamma;
  });
  logger().addLogEntry("peak_torque_cbf_limit_multiplier", this, [this]() {
    return (peakTorqueConstraint && peakTorqueConstraint->function())
               ? peakTorqueConstraint->function()->limitMultiplier()
               : params_.peak_torque.torque_limit_multiplier;
  });
  logger().addLogEntry("peak_torque_cbf_min_slack", this, [this]() {
    if(peakTorqueConstraint && peak_torque_cbf_active && peakTorqueConstraint->function())
    {
      const auto & Jv = peakTorqueConstraint->jacobianV();
      const auto & r = peakTorqueConstraint->function()->rightHandSide();
      const auto & aD = robot().tvmRobot().alphaD()->value();
      if(Jv.rows() == r.size() && Jv.rows() > 0 && Jv.cols() == aD.size())
      {
        return (r - Jv * aD).minCoeff();
      }
    }
    return 0.0;
  });
  logger().addLogEntry("com_eval_norm", this, [&, this]() { return com_eval_norm; });
  logger().addLogEntry("pelvis_eval_norm", this, [&, this]() { return pelvis_eval_norm; });
  logger().addLogEntry("torso_eval_norm", this, [&, this]() { return torso_eval_norm; });
  logger().addLogEntry("contacts_eval_norm", this, [&, this]() { return contacts_eval_norm; });
  logger().addLogEntry("retract_v_plus_vn_minus", this, [this]() { return retract_v_plus_vn_minus; });
  logger().addLogEntry("retract_v_plus_vn_plus", this, [this]() { return retract_v_plus_vn_plus; });
  logger().addLogEntry("retract_v_plus_active_scale", this, [this]() { return retract_v_plus_active_scale; });
}


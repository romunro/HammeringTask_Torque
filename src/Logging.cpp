#include "HammeringTask_Torque.h"
#include <fmt/format.h>

void HammeringTask_Torque::add_logs()
{
  // -------------------------------------------------------------------------
  // 1. Sensors tab (Force sensors, NailForceSensor, FloatingBase, MotorCurrent)
  // -------------------------------------------------------------------------
  logger().addLogEntry("Sensors_LeftHandForceSensor_raw_force", this, [this]() {
    return robot().forceSensor("LeftHandForceSensor").force();
  });
  logger().addLogEntry("Sensors_LeftHandForceSensor_comp_force", this, [this]() { return lh_wrench_comp_.force(); });
  logger().addLogEntry("Sensors_LeftHandForceSensor_comp_couple", this, [this]() { return lh_wrench_comp_.couple(); });
  logger().addLogEntry("Sensors_LeftHandForceSensor_world_force_on_nail", this,
                       [this]() { return lh_wrench_world_on_nail_.force(); });
  logger().addLogEntry("Sensors_LeftHandForceSensor_world_wrench_on_nail", this,
                       [this]() { return lh_wrench_world_on_nail_; });
  logger().addLogEntry("Sensors_LeftHandForceSensor_inertial_force", this, [this]() { return lh_inertial_wrench_.force(); });

  logger().addLogEntry("Sensors_BertecForceSensor_connected", this, [this]() { return bertec_connected_ ? 1 : 0; });
  logger().addLogEntry("Sensors_BertecForceSensor_wrench", this, [this]() { return bertec_wrench_; });
  logger().addLogEntry("Sensors_BertecForceSensor_force", this, [this]() { return bertec_wrench_.force(); });
  logger().addLogEntry("Sensors_BertecForceSensor_force_norm", this, [this]() { return bertec_wrench_.force().norm(); });

  logger().addLogEntry("Sensors_NailForceSensor_connected", this, [this]() { return sim_nail_sensor_connected_ ? 1 : 0; });
  logger().addLogEntry("Sensors_NailForceSensor_wrench", this, [this]() { return sim_nail_wrench_; });
  logger().addLogEntry("Sensors_NailForceSensor_force", this, [this]() { return sim_nail_wrench_.force(); });
  logger().addLogEntry("Sensors_NailForceSensor_force_norm", this, [this]() { return sim_nail_wrench_.force().norm(); });

  logger().addLogEntry("Sensors_HammerImu_connected", this, [this]() { return hammer_imu_sample_.received ? 1 : 0; });
  logger().addLogEntry("Sensors_HammerImu_stale", this, [this]() { return hammer_imu_stale_ ? 1 : 0; });
  logger().addLogEntry("Sensors_HammerImu_age_ms", this, [this]() { return hammer_imu_age_ms_; });
  logger().addLogEntry("Sensors_HammerImu_seq", this, [this]() { return hammer_imu_sample_.seq; });
  logger().addLogEntry("Sensors_HammerImu_stamp", this, [this]() { return hammer_imu_sample_.stamp_sec; });
  logger().addLogEntry("Sensors_HammerImu_frame_id", this, [this]() -> const std::string & {
    return hammer_imu_sample_.frame_id;
  });
  logger().addLogEntry("Sensors_HammerImu_orientation", this, [this]() { return hammer_imu_sample_.orientation; });
  logger().addLogEntry("Sensors_HammerImu_angular_velocity", this, [this]() {
    return hammer_imu_sample_.angular_velocity;
  });
  logger().addLogEntry("Sensors_HammerImu_linear_acceleration", this, [this]() {
    return hammer_imu_sample_.linear_acceleration;
  });
  logger().addLogEntry("Sensors_HammerImu_linear_acceleration_norm", this, [this]() {
    return hammer_imu_sample_.linear_acceleration.norm();
  });

  logger().addLogEntry("Sensors_FloatingBase_position", this, [this]() {
    return floatingBaseSensor_ ? floatingBaseSensor_->position() : Eigen::Vector3d::Zero();
  });
  logger().addLogEntry("Sensors_FloatingBase_orientation", this, [this]() {
    return floatingBaseSensor_ ? floatingBaseSensor_->orientation() : Eigen::Quaterniond::Identity();
  });
  logger().addLogEntry("Sensors_FloatingBase_linear_velocity", this, [this]() {
    return floatingBaseSensor_ ? floatingBaseSensor_->linearVelocity() : Eigen::Vector3d::Zero();
  });
  logger().addLogEntry("Sensors_FloatingBase_angular_velocity", this, [this]() {
    return floatingBaseSensor_ ? floatingBaseSensor_->angularVelocity() : Eigen::Vector3d::Zero();
  });
  logger().addLogEntry("Sensors_FloatingBase_linear_acceleration", this, [this]() {
    return floatingBaseSensor_ ? floatingBaseSensor_->linearAcceleration() : Eigen::Vector3d::Zero();
  });
  logger().addLogEntry("Sensors_FloatingBase_angular_acceleration", this, [this]() {
    return floatingBaseSensor_ ? floatingBaseSensor_->angularAcceleration() : Eigen::Vector3d::Zero();
  });
  logger().addLogEntry("Sensors_FloatingBase_observer_error_position", this, [this]() {
    return floating_base_position_observer_error;
  });

  // -------------------------------------------------------------------------
  // 2. Hammer tab (Tip kinematics, B-spline, DOB, Impact, Alignment, Retract)
  // -------------------------------------------------------------------------
  logger().addLogEntry("Hammer_tip_position", this, [this]() { return hammer_tip_actual_position_vector; });
  logger().addLogEntry("Hammer_tip_position_real", this, [this]() { return hammer_tip_actual_position_vector_realrobot; });
  logger().addLogEntry("Hammer_tip_velocity", this, [this]() { return hammer_tip_actual_velocity_vector; });
  logger().addLogEntry("Hammer_tip_velocity_xy", this, [this]() -> Eigen::Vector2d {
    return hammer_tip_actual_velocity_vector.head<2>();
  });
  logger().addLogEntry("Hammer_tip_velocity_xy_norm", this, [this]() {
    return hammer_tip_actual_velocity_vector.head<2>().norm();
  });
  logger().addLogEntry("Hammer_tip_ref_velocity", this, [this]() { return hammer_tip_reference_velocity_vector; });
  logger().addLogEntry("Hammer_tip_observer_error_position", this, [this]() { return hammer_tip_position_observer_error; });
  logger().addLogEntry("Hammer_tip_hold_err_norm", this, [this]() {
    return (hammer_tip_actual_position_vector - hammer_tip_actual_position_vector_realrobot).norm();
  });

  logger().addLogEntry("Hammer_nominal_bspline_pos", this, [this]() { return nominal_bspline_pos_; });
  logger().addLogEntry("Hammer_control_target_pos", this, [this]() { return control_target_pos_; });
  logger().addLogEntry("Hammer_nominal_tracking_error", this, [this]() -> Eigen::Vector3d {
    return bspline_active_ ? Eigen::Vector3d(hammer_tip_actual_position_vector_realrobot - nominal_bspline_pos_)
                           : Eigen::Vector3d::Zero();
  });
  logger().addLogEntry("Hammer_nominal_tracking_error_xy_norm", this, [this]() -> double {
    if(!bspline_active_) return 0.0;
    const Eigen::Vector3d e = hammer_tip_actual_position_vector_realrobot - nominal_bspline_pos_;
    return std::hypot(e.x(), e.y());
  });
  logger().addLogEntry("Hammer_qp_droop", this, [this]() -> Eigen::Vector3d {
    return bspline_active_ ? Eigen::Vector3d(control_target_pos_ - hammer_tip_actual_position_vector)
                           : Eigen::Vector3d::Zero();
  });
  logger().addLogEntry("Hammer_outer_offset_active", this, [this]() { return outer_offset_active_ ? 1 : 0; });
  logger().addLogEntry("Hammer_outer_offset", this, [this]() { return outer_offset_; });
  logger().addLogEntry("Hammer_outer_offset_integral", this, [this]() { return outer_offset_integral_; });
  logger().addLogEntry("Hammer_outer_offset_e_filt", this, [this]() { return outer_offset_e_filt_; });

  logger().addLogEntry("Hammer_nail_target_position", this, [this]() { return params_.trajectory.nail_target_position; });
  logger().addLogEntry("Hammer_sim_true_nail_pos", this, [this]() { return sim_true_nail_pos_; });
  logger().addLogEntry("Hammer_swing_exit_reason", this, [this]() { return swing_exit_reason_; });
  logger().addLogEntry("Hammer_completed_trajectories", this, [this]() { return trajectories_executed; });
  logger().addLogEntry("Hammer_number_of_hits", this, [this]() { return number_of_hits; });
  logger().addLogEntry("Hammer_last_bertec_impact_z", this, [this]() { return last_bertec_impact_z_; });
  logger().addLogEntry("Hammer_bertec_triggered_last_hit", this, [this]() { return bertec_triggered_last_hit_ ? 1 : 0; });
  logger().addLogEntry("Hammer_last_impact_lh_force_norm", this, [this]() { return last_impact_lh_force_norm_; });
  logger().addLogEntry("Hammer_last_impact_lh_force", this, [this]() { return last_impact_lh_force_vec_; });
  logger().addLogEntry("Hammer_last_impact_bertec_force_norm", this, [this]() { return last_impact_bertec_force_norm_; });
  logger().addLogEntry("Hammer_last_impact_bertec_force", this, [this]() { return last_impact_bertec_force_vec_; });

  logger().addLogEntry("Hammer_alignment_tap_index", this, [this]() { return alignment_tap_index_; });
  logger().addLogEntry("Hammer_alignment_est_err_xy", this, [this]() { return last_alignment_est_.estimated_error_xy_world; });
  logger().addLogEntry("Hammer_alignment_head_moment_impulse", this, [this]() { return last_alignment_est_.J_m_head; });
  logger().addLogEntry("Hammer_alignment_tangential_ratio", this, [this]() { return last_alignment_est_.tangential_force_ratio; });
  logger().addLogEntry("Hammer_alignment_lambda_xz_over_zz", this, [this]() { return last_alignment_est_.lambda_xz_over_zz; });
  logger().addLogEntry("Hammer_alignment_lambda_yz_over_zz", this, [this]() { return last_alignment_est_.lambda_yz_over_zz; });
  logger().addLogEntry("Hammer_alignment_J_f_xy_inertia_pred", this, [this]() { return last_alignment_est_.J_f_xy_inertia_pred; });
  logger().addLogEntry("Hammer_alignment_J_f_xy_residual", this, [this]() { return last_alignment_est_.J_f_xy_residual; });
  logger().addLogEntry("Hammer_alignment_converged", this, [this]() { return last_alignment_update_.converged ? 1 : 0; });
  logger().addLogEntry("Hammer_alignment_sensor_source", this, [this]() { return last_alignment_est_.contact_source; });
  logger().addLogEntry("Hammer_alignment_sim_true_err_xy", this, [this]() {
    return sim_nail_bridge_.computeTrueErrorXY(params_.trajectory.nail_target_position, sim_true_nail_pos_);
  });

  logger().addLogEntry("Hammer_retract_active_stiffness", this, [this]() { return retract_active_stiffness; });
  logger().addLogEntry("Hammer_retract_active_damping", this, [this]() { return retract_active_damping; });
  logger().addLogEntry("Hammer_retract_v_plus_vn_minus", this, [this]() { return retract_v_plus_vn_minus; });
  logger().addLogEntry("Hammer_retract_v_plus_vn_plus", this, [this]() { return retract_v_plus_vn_plus; });
  logger().addLogEntry("Hammer_retract_v_plus_active_scale", this, [this]() { return retract_v_plus_active_scale; });

  logger().addLogEntry("Hammer_max_arm_tracking_error", this, [this]() { return max_arm_tracking_error_; });
  logger().addLogEntry("Hammer_friction_compensation_enabled", this, [this]() { return enable_friction_compensation_; });

  // Mobility Ellipsoid & v2 Impact-Pose Alignment telemetry (Stages 1-3 verification)
  logger().addLogEntry("Hammer_mobility_m_eff", this, [this]() { return mobility_metrics_.m_eff; });
  logger().addLogEntry("Hammer_mobility_recoil_angle_deg", this, [this]() { return mobility_metrics_.recoil_angle_deg; });
  logger().addLogEntry("Hammer_mobility_sin2_recoil", this, [this]() { return mobility_metrics_.sin2_recoil; });
  logger().addLogEntry("Hammer_mobility_xz_over_zz", this, [this]() { return mobility_metrics_.mob_xz_over_zz; });
  logger().addLogEntry("Hammer_mobility_yz_over_zz", this, [this]() { return mobility_metrics_.mob_yz_over_zz; });
  logger().addLogEntry("Hammer_mobility_min_wrist_margin_deg", this, [this]() { return mobility_metrics_.min_wrist_margin_deg; });
  logger().addLogEntry("Hammer_mobility_wrist_margin_LWRP_deg", this, [this]() { return mobility_metrics_.wrist_margins_deg[0]; });
  logger().addLogEntry("Hammer_mobility_wrist_margin_LWRR_deg", this, [this]() { return mobility_metrics_.wrist_margins_deg[1]; });
  logger().addLogEntry("Hammer_mobility_wrist_margin_LWRY_deg", this, [this]() { return mobility_metrics_.wrist_margins_deg[2]; });
  logger().addLogEntry("Hammer_mobility_wrist_margin_LHDY_deg", this, [this]() { return mobility_metrics_.wrist_margins_deg[3]; });
  logger().addLogEntry("Hammer_mobility_objective", this, [this]() { return mobility_metrics_.objective; });
  logger().addLogEntry("Hammer_mobility_j_lim", this, [this]() { return mobility_metrics_.j_lim; });
  logger().addLogEntry("Hammer_mobility_eigenvalues", this, [this]() { return mobility_metrics_.eigenvalues; });

  logger().addLogEntry("Hammer_mobility_q_star_valid", this, [this]() { return has_q_star_impact_ ? 1 : 0; });
  logger().addLogEntry("Hammer_mobility_q_star_active", this, [this]() -> const Eigen::VectorXd & { return q_star_active_; });
  logger().addLogEntry("Hammer_mobility_q_actual_active", this, [this]() { return active_joints_q_actual(); });
  logger().addLogEntry("Hammer_mobility_q_tracking_err_inf", this, [this]() { return compute_q_star_tracking_err_inf(); });
  logger().addLogEntry("Hammer_mobility_m_eff_star", this, [this]() { return mobility_star_metrics_.m_eff; });
  logger().addLogEntry("Hammer_mobility_recoil_angle_star_deg", this, [this]() { return mobility_star_metrics_.recoil_angle_deg; });
  logger().addLogEntry("Hammer_mobility_min_wrist_margin_star_deg", this, [this]() { return mobility_star_metrics_.min_wrist_margin_deg; });
  logger().addLogEntry("Hammer_mobility_objective_star", this, [this]() { return mobility_star_metrics_.objective; });
  logger().addLogEntry("Hammer_mobility_star_pos_err", this, [this]() { return mobility_star_pos_err_; });
  logger().addLogEntry("Hammer_mobility_star_ori_err_deg", this, [this]() { return mobility_star_ori_err_deg_; });
  logger().addLogEntry("Hammer_mobility_worker_solve_ms", this, [this]() { return mobility_worker_solve_ms_; });
  logger().addLogEntry("Hammer_mobility_worker_seq", this, [this]() { return mobility_worker_seq_; });
  logger().addLogEntry("Hammer_loop_dt_ms", this, [this]() { return loop_dt_ms_; });
  logger().addLogEntry("Hammer_loop_dt_max_ms", this, [this]() { return loop_dt_max_ms_; });

  // -------------------------------------------------------------------------
  // 3. Tasks tab (Hammering task, Effective Mass, Orientation, Posture, Stabilizer)
  // -------------------------------------------------------------------------
  logger().addLogEntry("Tasks_Hammering_bspline_active", this, [this]() { return 100 * bspline_active_; });
  logger().addLogEntry("Tasks_Hammering_effective_mass", this, [this]() { return effective_mass; });
  logger().addLogEntry("Tasks_Hammering_effective_mass_derivative", this, [this]() { return effective_mass_d; });
  logger().addLogEntry("Tasks_Hammering_projected_momentum", this, [this]() { return projected_momentum_of_hammer_tip; });
  logger().addLogEntry("Tasks_Hammering_vector_orientation_error", this, [this]() { return vector_orientation_error; });
  logger().addLogEntry("Tasks_Hammering_vector_orientation_active_weight", this, [this]() {
    return vector_orientation_active_weight_;
  });
  logger().addLogEntry("Tasks_Hammering_ee_jog_active", this, [this]() { return ee_jog_enabled_ ? 1 : 0; });
  logger().addLogEntry("Tasks_Hammering_ee_jog_hold_pose", this, [this]() { return ee_jog_hold_current_pose_ ? 1 : 0; });
  logger().addLogEntry("Tasks_Hammering_initial_return_ramp_active", this, [this]() {
    return initial_return_ramp_active_ ? 1 : 0;
  });

  logger().addLogEntry("Tasks_Posture_weight", this, [this]() {
    auto p = getPostureTask(robot().name());
    return p ? p->weight() : 0.0;
  });
  logger().addLogEntry("Tasks_Posture_stiffness", this, [this]() {
    auto p = getPostureTask(robot().name());
    return p ? p->stiffness() : 0.0;
  });

  logger().addLogEntry("Tasks_Stabilizer_com_target", this, [this]() {
    return stabilizerTask ? stabilizerTask->targetCoM() : Eigen::Vector3d::Zero();
  });
  logger().addLogEntry("Tasks_Stabilizer_speed_norm", this, [this]() { return stabilizing_speed_norm; });
  logger().addLogEntry("Tasks_Stabilizer_eval_norm", this, [this]() { return stabilizing_eval_norm; });
  logger().addLogEntry("Tasks_Stabilizer_dcm_error_norm", this, [this]() { return stabilizer_dcm_error_norm_; });
  logger().addLogEntry("Tasks_Stabilizer_zmp_error_norm", this, [this]() { return stabilizer_zmp_error_norm_; });

  // -------------------------------------------------------------------------
  // 4. Constraints tab (PeakTorqueCBF summary + per-joint Constraints/Tasks/Sensors)
  // -------------------------------------------------------------------------
  logger().addLogEntry("Constraints_PeakTorqueCBF_active", this, [this]() { return peak_torque_cbf_active; });
  logger().addLogEntry("Constraints_PeakTorqueCBF_worker_solve_ms", this, [this]() {
    return (peakTorqueConstraint && peak_torque_cbf_active) ? peakTorqueConstraint->lastSolveTimeMs() : 0.0;
  });
  logger().addLogEntry("Constraints_PeakTorqueCBF_effective_horizon_ms", this, [this]() {
    return (peakTorqueConstraint && peak_torque_cbf_active) ? peakTorqueConstraint->lastEffectiveHorizon() * 1000.0 : 0.0;
  });
  logger().addLogEntry("Constraints_PeakTorqueCBF_omega_min", this, [this]() {
    return (peakTorqueConstraint && peak_torque_cbf_active) ? peakTorqueConstraint->lastOmegaMin() : 0.0;
  });
  logger().addLogEntry("Constraints_PeakTorqueCBF_T_sim_0_ms", this, [this]() {
    return (peakTorqueConstraint && peak_torque_cbf_active) ? peakTorqueConstraint->lastTSim0() * 1000.0 : 0.0;
  });
  logger().addLogEntry("Constraints_PeakTorqueCBF_buffer_seq", this, [this]() {
    return (peakTorqueConstraint && peak_torque_cbf_active) ? peakTorqueConstraint->updateSeq() : 0;
  });
  logger().addLogEntry("Constraints_PeakTorqueCBF_gamma", this, [this]() {
    return (peakTorqueConstraint && peakTorqueConstraint->function())
               ? peakTorqueConstraint->function()->gamma()
               : params_.peak_torque.gamma;
  });
  logger().addLogEntry("Constraints_PeakTorqueCBF_limit_multiplier", this, [this]() {
    return (peakTorqueConstraint && peakTorqueConstraint->function())
               ? peakTorqueConstraint->function()->limitMultiplier()
               : params_.peak_torque.torque_limit_multiplier;
  });
  logger().addLogEntry("Constraints_PeakTorqueCBF_min_slack", this, [this]() {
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

  int floatingBaseDofs = robot().mb().nrJoints() > 0 ? robot().mb().joint(0).dof() : 0;

  for(size_t jIndex = 0; jIndex < robot().mb().nrJoints(); ++jIndex)
  {
    const auto & joint = robot().mb().joint(static_cast<int>(jIndex));
    if(joint.type() == rbd::Joint::Free) continue; // Skip floating base
    if(joint.dof() == 0) continue;                 // Skip fixed joints

    const auto & jname = joint.name();
    int dof = static_cast<int>(robot().mb().jointPosInDof(static_cast<int>(jIndex)));
    int dofIndex_posture = dof - floatingBaseDofs;

    // Impulsive Torque Derivative Constraint Set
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

    // Impulsive Torque Constraint Set (signed values only; no redundant _abs duplicates)
    std::string p_imp_tau = fmt::format("Constraints_ImpulsiveTorque_{:02d}_{}", dof, jname);
    logger().addLogEntry(p_imp_tau + "_actual", this, [this, dof]() {
      return (tau_imp_act.size() > dof) ? tau_imp_act(dof) : 0.0;
    });
    logger().addLogEntry(p_imp_tau + "_qp", this, [this, dof]() {
      return (tau_imp.size() > dof) ? tau_imp(dof) : 0.0;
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
    logger().addLogEntry(p_imp_tau + "_sim_force", this, [this, dof]() {
      return (tau_imp_true_force.size() > dof) ? tau_imp_true_force(dof) : 0.0;
    });

    // Analytical Peak Torque CBF Constraint entries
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

    // Joint Torque / Velocity / Position Limits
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

    // Posture Task per-joint weights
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

    // Joint Friction Torque (Hammer tab)
    int refIdx = -1;
    const auto & rjo = robot().refJointOrder();
    for(size_t k = 0; k < rjo.size(); ++k)
    {
      if(rjo[k] == jname)
      {
        refIdx = static_cast<int>(k);
        break;
      }
    }
    std::string p_friction = fmt::format("Hammer_JointFriction_{:02d}_{}", dof, jname);
    logger().addLogEntry(p_friction + "_sim", this, [this, refIdx]() {
      return (refIdx >= 0 && static_cast<size_t>(refIdx) < sim_friction_torques_.size())
                 ? sim_friction_torques_[static_cast<size_t>(refIdx)]
                 : 0.0;
    });
    logger().addLogEntry(p_friction + "_comp", this, [this, refIdx]() {
      return (refIdx >= 0 && static_cast<size_t>(refIdx) < joint_friction_torques_.size())
                 ? joint_friction_torques_[static_cast<size_t>(refIdx)]
                 : 0.0;
    });

    // Hardware Motor Current (Sensors tab)
    std::string p_curr = fmt::format("Sensors_JointMotorCurrent_{:02d}_{}", dof, jname);
    logger().addLogEntry(p_curr, this, [this, jname]() {
      return realRobot().jointHasJointSensor(jname) ? realRobot().jointJointSensor(jname).motorCurrent() : 0.0;
    });
  }
}

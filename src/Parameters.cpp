#include "Parameters.h"
#include "HammeringTask_Torque.h"
#include <mc_tasks/lipm_stabilizer/StabilizerTask.h>
#include <mc_tasks/OrientationTask.h>
#include <mc_tasks/CoMTask.h>
#include <filesystem>

void ControllerParams::load(const mc_rtc::Configuration & config)
{
  if(config.has("ControlMode")) config("ControlMode", control_mode);

  if(!config.has("global_controller_params"))
  {
    mc_rtc::log::warning("[Parameters] No global_controller_params found in YAML, using defaults.");
    return;
  }

  auto gp = config("global_controller_params");

  if(gp.has("timestep")) gp("timestep", timestep);

  if(gp.has("quality_of_life"))
  {
    auto qol = gp("quality_of_life");
    if(qol.has("bezier_curve_verbose_active")) qol("bezier_curve_verbose_active", bezier_curve_verbose);
    if(qol.has("jacobian_verbose_active")) qol("jacobian_verbose_active", jacobian_verbose);
  }

  if(gp.has("friction"))
  {
    auto f = gp("friction");
    if(f.has("enable")) f("enable", friction.enable);
    if(f.has("tau_c")) f("tau_c", friction.tau_c);
    if(f.has("f_v")) f("f_v", friction.f_v);
    if(f.has("v_th")) f("v_th", friction.v_th);
    if(f.has("use_ref_vel")) f("use_ref_vel", friction.use_ref_vel);
    if(f.has("joints")) f("joints", friction.joints);
  }

  if(gp.has("enable_friction_compensation"))
  {
    gp("enable_friction_compensation", enable_friction_compensation);
    friction.enable = enable_friction_compensation;
  }
  if(gp.has("enable_joint_friction_compensation"))
  {
    gp("enable_joint_friction_compensation", enable_friction_compensation);
    friction.enable = enable_friction_compensation;
  }

  if(gp.has("gui"))
  {
    auto g = gp("gui");
    if(g.has("stop_hammering_button_name")) g("stop_hammering_button_name", stop_hammering_button_name);
    if(g.has("linear_constraint_button_name")) g("linear_constraint_button_name", linear_constraint_button_name);
    if(g.has("plot_dt")) g("plot_dt", plot_dt);
    if(g.has("plot_joint")) g("plot_joint", plot_joint);
  }

  if(gp.has("frames"))
  {
    auto f = gp("frames");
    if(f.has("Hammer_Head_frame")) f("Hammer_Head_frame", hammer_head_frame);
    if(f.has("nail")) f("nail", nail_frame);
  }

  if(gp.has("impact_detection"))
  {
    auto m = gp("impact_detection");
    if(m.has("nail_impact_force_threshold")) m("nail_impact_force_threshold", impact.nail_force_threshold);
    if(m.has("sensor_impact_force_threshold")) m("sensor_impact_force_threshold", impact.sensor_force_threshold);
    if(m.has("bertec_impact_force_threshold")) m("bertec_impact_force_threshold", impact.bertec_force_threshold);
    if(m.has("update_z_from_bertec")) m("update_z_from_bertec", impact.update_z_from_bertec);
    if(m.has("bertec_z_offset")) m("bertec_z_offset", impact.bertec_z_offset);
    if(m.has("min_target_z")) m("min_target_z", impact.min_target_z);
    if(m.has("early_exit_max_distance")) m("early_exit_max_distance", impact.early_exit_max_distance);
    if(m.has("max_number_of_hits")) m("max_number_of_hits", impact.max_hits);
  }

  if(gp.has("hammer_imu"))
  {
    auto imu = gp("hammer_imu");
    if(imu.has("enable")) imu("enable", hammer_imu.enable);
    if(imu.has("topic")) imu("topic", hammer_imu.topic);
    if(imu.has("stale_timeout_ms")) imu("stale_timeout_ms", hammer_imu.stale_timeout_ms);
  }

  if(gp.has("safety"))
  {
    auto s = gp("safety");
    if(s.has("enable_tracking_error_guard")) s("enable_tracking_error_guard", safety.enable_tracking_error_guard);
    if(s.has("max_arm_tracking_error")) s("max_arm_tracking_error", safety.max_arm_tracking_error);
    if(s.has("max_arm_motor_current")) s("max_arm_motor_current", safety.max_arm_motor_current);
  }

  if(gp.has("hitting_constraint_paramater"))
  {
    auto hc = gp("hitting_constraint_paramater");
    if(hc.has("c_res")) hc("c_res", impulse.c_res);
    if(hc.has("lambda_high")) hc("lambda_high", impulse.lambda_high);
    if(hc.has("lambda_low")) hc("lambda_low", impulse.lambda_low);
    if(hc.has("delta_t")) hc("delta_t", impulse.delta_t);
    if(hc.has("impulsive_tau_limit_multiplier")) hc("impulsive_tau_limit_multiplier", impulse.limit_multiplier);
    if(hc.has("damping")) hc("damping", impulse.damping);
    if(hc.has("velocity_percentage")) hc("velocity_percentage", impulse.velocity_percentage);
    if(hc.has("Activation_height")) hc("Activation_height", impulse.activation_height);
    if(hc.has("tau_high_mulitplier")) hc("tau_high_mulitplier", impulse.tau_high_multiplier);
    if(hc.has("K")) hc("K", impulse.K);
    if(hc.has("infTorque")) hc("infTorque", impulse.infTorque);
    if(hc.has("filter_cutoff_frequency")) hc("filter_cutoff_frequency", impulse.filter_cutoff_frequency);
    if(hc.has("enable_impulse_calculation")) hc("enable_impulse_calculation", impulse.enable_calculation);
  }

  auto load_peak_torque = [this](const mc_rtc::Configuration & pt) {
    if(pt.has("enable")) pt("enable", peak_torque.enable);
    if(pt.has("gamma")) pt("gamma", peak_torque.gamma);
    if(pt.has("torque_limit_multiplier")) pt("torque_limit_multiplier", peak_torque.torque_limit_multiplier);
    if(pt.has("update_frequency")) pt("update_frequency", peak_torque.update_frequency);
    if(pt.has("friction"))
    {
      auto f = pt("friction");
      if(f.has("K")) f("K", peak_torque.K);
      if(f.has("B")) f("B", peak_torque.B);
      if(f.has("F_S")) f("F_S", peak_torque.F_S);
      if(f.has("F_C")) f("F_C", peak_torque.F_C);
      if(f.has("v_S")) f("v_S", peak_torque.v_S);
      if(f.has("D")) f("D", peak_torque.D);
    }
    if(pt.has("joint_friction"))
    {
      auto jf = pt("joint_friction");
      for(const auto & key : jf.keys())
      {
        auto item = jf(key);
        JointFrictionParams p;
        p.K = peak_torque.K;
        p.B = peak_torque.B;
        p.F_S = peak_torque.F_S;
        p.F_C = peak_torque.F_C;
        p.v_S = peak_torque.v_S;
        p.D = peak_torque.D;
        if(item.has("K")) item("K", p.K);
        if(item.has("B")) item("B", p.B);
        if(item.has("F_S")) item("F_S", p.F_S);
        if(item.has("F_C")) item("F_C", p.F_C);
        if(item.has("v_S")) item("v_S", p.v_S);
        if(item.has("D")) item("D", p.D);
        peak_torque.joint_friction[key] = p;
      }
    }
    if(pt.has("impact_limits"))
    {
      pt("impact_limits", peak_torque.impact_limits);
    }
  };

  if(gp.has("peak_torque_cbf"))
  {
    load_peak_torque(gp("peak_torque_cbf"));
  }
  if(config.has("peak_torque_cbf"))
  {
    load_peak_torque(config("peak_torque_cbf"));
  }
  for(const auto & rk : {std::string("hrp5_p"), std::string("HRP5P_hammer"), main_robot_name})
  {
    if(config.has(rk) && config(rk).has("peak_torque_cbf"))
    {
      load_peak_torque(config(rk)("peak_torque_cbf"));
    }
  }

  // Fallback to installed robot-module controller config if per-joint parameters are not yet populated
  if(peak_torque.joint_friction.empty() || peak_torque.impact_limits.empty())
  {
    std::vector<std::string> search_paths;
#ifdef MC_HAMMERING_CONFIG_DIR
    search_paths.push_back(std::string(MC_HAMMERING_CONFIG_DIR) + "/" + main_robot_name + ".yaml");
#endif
    for(const auto & sp : search_paths)
    {
      if(std::filesystem::exists(sp))
      {
        try
        {
          mc_rtc::Configuration rob_cfg(sp);
          if(rob_cfg.has("peak_torque_cbf"))
          {
            load_peak_torque(rob_cfg("peak_torque_cbf"));
            mc_rtc::log::info("[Parameters] Loaded robot-specific peak_torque_cbf from {} ({} joint_friction, {} impact_limits).",
                              sp, peak_torque.joint_friction.size(), peak_torque.impact_limits.size());
            break;
          }
        }
        catch(const std::exception & e)
        {
          mc_rtc::log::warning("[Parameters] Failed loading {}: {}", sp, e.what());
        }
      }
    }
  }

  std::string robot_key = "hrp5_p";
  if(config.has(robot_key) && config(robot_key).has("posture"))
  {
    auto post = config(robot_key)("posture");
    if(post.has("stiffness")) post("stiffness", posture.base_stiffness);
    if(post.has("weight")) post("weight", posture.base_weight);
    if(post.has("damping"))
    {
      post("damping", posture.base_damping);
    }
    else
    {
      posture.base_damping = 2.0 * std::sqrt(posture.base_stiffness);
    }
    if(post.has("return_to_posture_time")) post("return_to_posture_time", posture.return_ramp_duration);
    if(post.has("return_ramp_duration")) post("return_ramp_duration", posture.return_ramp_duration);
  }

  if(gp.has("stabilizer"))
  {
    auto stab = gp("stabilizer");
    if(stab.has("torso"))
    {
      if(stab("torso").has("stiffness")) stab("torso")("stiffness", stabilizer.torso_stiffness);
      if(stab("torso").has("weight")) stab("torso")("weight", stabilizer.torso_weight);
      if(stab("torso").has("pitch")) stab("torso")("pitch", stabilizer.torso_pitch);
      stabilizer.torso_damping = stab("torso").has("damping")
                                   ? static_cast<double>(stab("torso")("damping"))
                                   : 2.0 * std::sqrt(stabilizer.torso_stiffness);
    }
    if(stab.has("pelvis"))
    {
      if(stab("pelvis").has("stiffness")) stab("pelvis")("stiffness", stabilizer.pelvis_stiffness);
      if(stab("pelvis").has("weight")) stab("pelvis")("weight", stabilizer.pelvis_weight);
      stabilizer.pelvis_damping = stab("pelvis").has("damping")
                                    ? static_cast<double>(stab("pelvis")("damping"))
                                    : 2.0 * std::sqrt(stabilizer.pelvis_stiffness);
    }
    if(stab.has("dcm"))
    {
      if(stab("dcm").has("p")) stab("dcm")("p", stabilizer.dcm_p);
      if(stab("dcm").has("i")) stab("dcm")("i", stabilizer.dcm_i);
      if(stab("dcm").has("d")) stab("dcm")("d", stabilizer.dcm_d);
      if(stab("dcm").has("comd_error_gain")) stab("dcm")("comd_error_gain", stabilizer.comd_error_gain);
      if(stab("dcm").has("integrator_time_constant")) stab("dcm")("integrator_time_constant", stabilizer.dcm_integrator_time_constant);
      if(stab("dcm").has("derivator_time_constant")) stab("dcm")("derivator_time_constant", stabilizer.dcm_derivator_time_constant);
    }
    if(stab.has("com"))
    {
      if(stab("com").has("stiffness")) stab("com")("stiffness", stabilizer.com_stiffness);
      if(stab("com").has("damping"))
      {
        stab("com")("damping", stabilizer.com_damping);
      }
      else
      {
        stabilizer.com_damping = 2.0 * stabilizer.com_stiffness.cwiseSqrt();
      }
      if(stab("com").has("weight"))
      {
        auto w = stab("com")("weight");
        if(w.isArray())
        {
          std::vector<double> vw = w;
          if(vw.size() == 3)
          {
            stabilizer.com_dim_weight = Eigen::Vector3d(vw[0], vw[1], vw[2]);
            stabilizer.com_weight = stabilizer.com_dim_weight.maxCoeff();
            if(stabilizer.com_weight > 0) stabilizer.com_dim_weight /= stabilizer.com_weight;
          }
        }
        else
        {
          stabilizer.com_weight = static_cast<double>(w);
        }
      }
      if(stab("com").has("dimWeight")) stab("com")("dimWeight", stabilizer.com_dim_weight);
      if(stab("com").has("height"))
      {
        stab("com")("height", stabilizer.com_height);
        stabilizer.has_com_height = true;
      }
    }
    if(stab.has("contact"))
    {
      if(stab("contact").has("weight")) stab("contact")("weight", stabilizer.contact_weight);
      if(stab("contact").has("stiffness")) stab("contact")("stiffness", stabilizer.contact_stiffness);
      if(stab("contact").has("damping")) stab("contact")("damping", stabilizer.contact_damping);
      if(stab("contact").has("admittance")) stab("contact")("admittance", stabilizer.contact_admittance);
      if(stab("contact").has("df_admittance")) stab("contact")("df_admittance", stabilizer.df_admittance);
      if(stab("contact").has("df_damping")) stab("contact")("df_damping", stabilizer.df_damping);
    }
    if(stab.has("zmpcc"))
    {
      auto zmpcc = stab("zmpcc");
      if(zmpcc.has("com_admittance")) zmpcc("com_admittance", stabilizer.zmpcc_com_admittance);
      if(zmpcc.has("max_com_offset")) zmpcc("max_com_offset", stabilizer.zmpcc_max_com_offset);
      if(zmpcc.has("integrator_leak_rate")) zmpcc("integrator_leak_rate", stabilizer.zmpcc_integrator_leak_rate);
    }
  }

  if(gp.has("hitting_tasks_paramater"))
  {
    auto ht = gp("hitting_tasks_paramater");
    if(ht.has("nail_target_position")) ht("nail_target_position", trajectory.nail_target_position);
    else if(ht.has("hitting_target")) ht("hitting_target", trajectory.nail_target_position);

    if(ht.has("vector_orientation_task_weight")) ht("vector_orientation_task_weight", vector_orientation.weight);
    if(ht.has("vector_orientation_task_stiffness")) ht("vector_orientation_task_stiffness", vector_orientation.stiffness);
    if(ht.has("vector_orientation_task_damping")) ht("vector_orientation_task_damping", vector_orientation.damping);
    else vector_orientation.damping = 2.0 * std::sqrt(vector_orientation.stiffness);
    if(ht.has("vector_orientation_min_weight_ratio"))
      ht("vector_orientation_min_weight_ratio", vector_orientation.min_weight_ratio);
    if(ht.has("vector_orientation_weight_ramp_end_fraction"))
      ht("vector_orientation_weight_ramp_end_fraction", vector_orientation.weight_ramp_end_fraction);
    if(ht.has("vector_orientation_secondary_weight_ratio"))
      ht("vector_orientation_secondary_weight_ratio", vector_orientation.secondary_weight_ratio);

    double rx = 0.0, ry = 0.0, rz = 0.0, tx = 1.0, ty = 1.0, tz = 1.0;
    if(ht.has("bspline_dimweight_rx")) ht("bspline_dimweight_rx", rx);
    if(ht.has("bspline_dimweight_ry")) ht("bspline_dimweight_ry", ry);
    if(ht.has("bspline_dimweight_rz")) ht("bspline_dimweight_rz", rz);
    if(ht.has("bspline_dimweight_tx")) ht("bspline_dimweight_tx", tx);
    if(ht.has("bspline_dimweight_ty")) ht("bspline_dimweight_ty", ty);
    if(ht.has("bspline_dimweight_tz")) ht("bspline_dimweight_tz", tz);
    trajectory.dimweights << rx, ry, rz, tx, ty, tz;

    if(ht.has("bspline_duration")) ht("bspline_duration", trajectory.duration);
    if(ht.has("bspline_task_stiffness")) ht("bspline_task_stiffness", trajectory.stiffness);
    if(ht.has("bspline_task_damping")) ht("bspline_task_damping", trajectory.damping);
    else trajectory.damping = 2.0 * std::sqrt(trajectory.stiffness);

    if(ht.has("bspline_task_weight")) ht("bspline_task_weight", trajectory.weight);
    if(ht.has("bspline_waypoint_height")) ht("bspline_waypoint_height", trajectory.waypoint_height);

    // WS-2: vertical approach waypoint (backward-compatible defaults when absent)
    if(ht.has("approach_waypoint_height")) ht("approach_waypoint_height", trajectory.approach_waypoint_height);
    if(ht.has("enable_vertical_approach")) ht("enable_vertical_approach", trajectory.enable_vertical_approach);

    if(ht.has("curve_constraints"))
    {
      auto cc = ht("curve_constraints");
      if(cc.has("final_velocity")) cc("final_velocity", trajectory.final_velocity);
      else if(cc.has("magic_final_velocity")) cc("magic_final_velocity", trajectory.final_velocity);

      if(cc.has("init_velocity")) cc("init_velocity", trajectory.init_velocity);
      else if(cc.has("magic_init_velocity")) cc("magic_init_velocity", trajectory.init_velocity);
    }
  }

  // WS-4 / WS-5: force-based center-finding alignment parameters (optional block)
  if(gp.has("alignment"))
  {
    auto al = gp("alignment");
    if(al.has("enable")) al("enable", alignment.enable);
    if(al.has("probe_final_velocity_z")) al("probe_final_velocity_z", alignment.probe_final_velocity_z);
    if(al.has("probe_duration")) al("probe_duration", alignment.probe_duration);
    if(al.has("lh_contact_threshold")) al("lh_contact_threshold", alignment.lh_contact_threshold);
    if(al.has("bertec_contact_threshold")) al("bertec_contact_threshold", alignment.bertec_contact_threshold);
    if(al.has("baseline_window_ms")) al("baseline_window_ms", alignment.baseline_window_ms);
    if(al.has("impulse_window_ms")) al("impulse_window_ms", alignment.impulse_window_ms);
    if(al.has("learning_rate_xy")) al("learning_rate_xy", alignment.learning_rate_xy);
    if(al.has("max_step_xy")) al("max_step_xy", alignment.max_step_xy);
    if(al.has("max_total_correction_xy")) al("max_total_correction_xy", alignment.max_total_correction_xy);
    if(al.has("convergence_tol_xy")) al("convergence_tol_xy", alignment.convergence_tol_xy);
    if(al.has("convergence_moment_tol")) al("convergence_moment_tol", alignment.convergence_moment_tol);
    if(al.has("max_probe_taps")) al("max_probe_taps", alignment.max_probe_taps);
    if(al.has("sensor_mode")) al("sensor_mode", alignment.sensor_mode);
    if(al.has("sim_nail_sensor_name")) al("sim_nail_sensor_name", alignment.sim_nail_sensor_name);
    if(al.has("sim_target_offset")) al("sim_target_offset", alignment.sim_target_offset);
    if(al.has("tangential_ratio_threshold")) al("tangential_ratio_threshold", alignment.tangential_ratio_threshold);
    if(al.has("max_impact_lateral_vel")) al("max_impact_lateral_vel", alignment.max_impact_lateral_vel);
  }

  if(gp.has("outer_loop_offset"))
  {
    auto oo = gp("outer_loop_offset");
    if(oo.has("enable")) oo("enable", outer_offset.enable);
    if(oo.has("kp")) oo("kp", outer_offset.kp);
    if(oo.has("ki")) oo("ki", outer_offset.ki);
    if(oo.has("filter_tau")) oo("filter_tau", outer_offset.filter_tau);
    if(oo.has("max_rate")) oo("max_rate", outer_offset.max_rate);
    if(oo.has("max_offset_xy")) oo("max_offset_xy", outer_offset.max_offset_xy);
    if(oo.has("max_offset_z")) oo("max_offset_z", outer_offset.max_offset_z);
    if(oo.has("max_integral_ratio")) oo("max_integral_ratio", outer_offset.max_integral_ratio);
    if(oo.has("xy_only")) oo("xy_only", outer_offset.xy_only);
    if(oo.has("pre_impact_freeze_duration")) oo("pre_impact_freeze_duration", outer_offset.pre_impact_freeze_duration);
    if(oo.has("pre_impact_freeze_height")) oo("pre_impact_freeze_height", outer_offset.pre_impact_freeze_height);
  }

  if(gp.has("mass_maximization"))
  {
    auto mm = gp("mass_maximization");
    if(mm.has("weight")) mm("weight", posture.arm_nullspace_weight);
    if(mm.has("stiffness")) mm("stiffness", posture.arm_nullspace_stiffness);
    if(mm.has("damping")) mm("damping", posture.arm_nullspace_damping);
    else posture.arm_nullspace_damping = 2.0 * std::sqrt(posture.arm_nullspace_stiffness);

    if(mm.has("optimization_weight")) mm("optimization_weight", trajectory.effective_mass_maximization_weight);
  }

  if(gp.has("mobility_optimization"))
  {
    auto mo = gp("mobility_optimization");
    if(mo.has("step_gain")) mo("step_gain", mobility.step_gain);
    if(mo.has("w_m")) mo("w_m", mobility.w_m);
    if(mo.has("w_a")) mo("w_a", mobility.w_a);
    if(mo.has("w_lim")) mo("w_lim", mobility.w_lim);
    if(mo.has("w_reg")) mo("w_reg", mobility.w_reg);
    if(mo.has("lim_barrier_power")) mo("lim_barrier_power", mobility.lim_barrier_power);
    if(mo.has("wrist_margin_deg")) mo("wrist_margin_deg", mobility.wrist_margin_deg);
    if(mo.has("arm_margin_deg")) mo("arm_margin_deg", mobility.arm_margin_deg);
    if(mo.has("torso_margin_deg")) mo("torso_margin_deg", mobility.torso_margin_deg);
    if(mo.has("max_joint_vel")) mo("max_joint_vel", mobility.max_joint_vel);
    if(mo.has("update_rate_hz")) mo("update_rate_hz", mobility.update_rate_hz);
    if(mo.has("include_torso_joints")) mo("include_torso_joints", mobility.include_torso_joints);
    if(mo.has("use_impact_pose_posture")) mo("use_impact_pose_posture", mobility.use_impact_pose_posture);
    if(mo.has("ellipsoid_scale")) mo("ellipsoid_scale", mobility.ellipsoid_scale);
    if(mo.has("ellipsoid_max_radius")) mo("ellipsoid_max_radius", mobility.ellipsoid_max_radius);
    if(mo.has("show_ellipsoid")) mo("show_ellipsoid", mobility.show_ellipsoid);
  }

  // Load retract params from the FSM state configuration if available
  if(config.has("states") && config("states").has("Hammer::Retract"))
  {
    auto rConf = config("states")("Hammer::Retract");
    if(rConf.has("retract_offset")) rConf("retract_offset", retract.retract_offset);
    else if(rConf.has("post_impact_get_away_distance")) 
    {
      auto distConf = rConf("post_impact_get_away_distance");
      if(distConf.isArray()) {
        Eigen::Vector3d arr = distConf;
        retract.retract_offset = arr;
      }
      else {
        double dist = distConf;
        retract.retract_offset = {0.0, 0.0, dist};
      }
    }
    if(rConf.has("transform_task_stiffness")) rConf("transform_task_stiffness", retract.transform_task_stiffness);
    if(rConf.has("transform_task_damping")) rConf("transform_task_damping", retract.transform_task_damping);
    if(rConf.has("initial_damping")) rConf("initial_damping", retract.initial_damping);
    if(rConf.has("transform_task_weight")) rConf("transform_task_weight", retract.transform_task_weight);
    if(rConf.has("orientation_dim_weight")) rConf("orientation_dim_weight", retract.orientation_dim_weight);
    if(rConf.has("posture_task_stiffness")) rConf("posture_task_stiffness", retract.posture_task_stiffness);
    if(rConf.has("posture_task_weight")) rConf("posture_task_weight", retract.posture_task_weight);
    if(rConf.has("timeout")) rConf("timeout", retract.timeout);
    if(rConf.has("compliant_ramp_duration")) rConf("compliant_ramp_duration", retract.compliant_ramp_duration);
    if(rConf.has("settle_duration")) rConf("settle_duration", retract.settle_duration);
    if(rConf.has("use_v_plus_ref_vel")) rConf("use_v_plus_ref_vel", retract.use_v_plus_ref_vel);
    if(rConf.has("v_plus_c_res")) rConf("v_plus_c_res", retract.v_plus_c_res);
    if(rConf.has("v_plus_damping")) rConf("v_plus_damping", retract.v_plus_damping);
    if(rConf.has("v_plus_weight")) rConf("v_plus_weight", retract.v_plus_weight);
    if(rConf.has("v_plus_duration")) rConf("v_plus_duration", retract.v_plus_duration);
  }
}

void HammeringTask_Torque::load_parameters()
{
  params_.load(config_);
}

void HammeringTask_Torque::apply_parameters()
{
  auto postureTask = getPostureTask(robot().name());
  if(postureTask)
  {
    postureTask->stiffness(params_.posture.base_stiffness);
    postureTask->weight(params_.posture.base_weight);
    postureTask->damping(params_.posture.base_damping);
  }

  if(stabilizerTask)
  {
    stabilizerTask->torsoStiffness(params_.stabilizer.torso_stiffness);
    stabilizerTask->torsoWeight(params_.stabilizer.torso_weight);
    stabilizerTask->torsoPitch(params_.stabilizer.torso_pitch);

    stabilizerTask->pelvisStiffness(params_.stabilizer.pelvis_stiffness);
    stabilizerTask->pelvisWeight(params_.stabilizer.pelvis_weight);

    stabilizerTask->dcmGains(params_.stabilizer.dcm_p, params_.stabilizer.dcm_i, params_.stabilizer.dcm_d);
    stabilizerTask->comStiffness(params_.stabilizer.com_stiffness);
    stabilizerTask->comWeight(params_.stabilizer.com_weight);

    for(auto t : solver().tasks())
    {
      if(t->name() == stabilizerTask->name() + "_Tasks_torso")
      {
        auto ot = dynamic_cast<mc_tasks::OrientationTask*>(t);
        if(ot) ot->damping(params_.stabilizer.torso_damping);
      }
      else if(t->name() == stabilizerTask->name() + "_Tasks_pelvis")
      {
        auto ot = dynamic_cast<mc_tasks::OrientationTask*>(t);
        if(ot) ot->damping(params_.stabilizer.pelvis_damping);
      }
      else if(t->name() == stabilizerTask->name() + "_Tasks_com")
      {
        auto ct = dynamic_cast<mc_tasks::CoMTask*>(t);
        if(ct) ct->damping(params_.stabilizer.com_damping);
      }
    }

    stabilizerTask->contactWeight(params_.stabilizer.contact_weight);
    stabilizerTask->contactStiffness(params_.stabilizer.contact_stiffness);
    stabilizerTask->contactDamping(params_.stabilizer.contact_damping);
    stabilizerTask->copAdmittance(params_.stabilizer.contact_admittance);

    auto c = stabilizerTask->config();
    c.dfAdmittance = params_.stabilizer.df_admittance;
    c.dfDamping = params_.stabilizer.df_damping;
    c.torsoPitch = params_.stabilizer.torso_pitch;
    c.comDimWeight = params_.stabilizer.com_dim_weight;
    c.comdErrorGain = params_.stabilizer.comd_error_gain;
    c.dcmIntegratorTimeConstant = params_.stabilizer.dcm_integrator_time_constant;
    c.dcmDerivatorTimeConstant = params_.stabilizer.dcm_derivator_time_constant;
    c.zmpcc.comAdmittance = params_.stabilizer.zmpcc_com_admittance;
    c.zmpcc.maxCoMOffset = params_.stabilizer.zmpcc_max_com_offset;
    c.zmpcc.integratorLeakRate = params_.stabilizer.zmpcc_integrator_leak_rate;
    if(params_.stabilizer.has_com_height)
    {
      c.comHeight = params_.stabilizer.com_height;
    }
    stabilizerTask->configure(c);

    if(params_.stabilizer.has_com_height)
    {
      nominal_com_.z() = params_.stabilizer.com_height;
      stabilizerTask->staticTarget(nominal_com_);
      mc_rtc::log::info("[HammeringTask_Torque] Applied CoM height target: {}", params_.stabilizer.com_height);
    }
  }

  enable_friction_compensation_ = (params_.control_mode == "Torque") ? params_.friction.enable : false;
}

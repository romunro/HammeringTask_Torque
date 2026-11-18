#include "Parameters.h"
#include "HammeringTask_Torque.h"
#include <mc_tasks/OrientationTask.h>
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
    if(f.has("use_ref_vel")) f("use_ref_vel", friction.use_ref_vel);
    if(f.has("coulomb")) f("coulomb", friction.coulomb);
    if(f.has("viscous")) f("viscous", friction.viscous);
    if(f.has("velocity_threshold")) f("velocity_threshold", friction.velocity_threshold);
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
    if(m.has("max_number_of_hits")) m("max_number_of_hits", impact.max_hits);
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
  for(const auto & rk : {std::string("kinova_hammer"), std::string("kinova"), main_robot_name})
  {
    if(config.has(rk) && config(rk).has("peak_torque_cbf"))
    {
      load_peak_torque(config(rk)("peak_torque_cbf"));
    }
  }

  // Fallback to installed robot-specific configuration if per-joint parameters are not yet populated
  if(peak_torque.joint_friction.empty() || peak_torque.impact_limits.empty())
  {
    std::vector<std::string> search_paths = {
      "/home/ronan/Projects/install/lib/mc_controller/HammeringTask_Torque/kinova_hammer.yaml",
      "/home/ronan/Projects/src/mc_kinova/etc/controllers/HammeringTask_Torque/kinova_hammer.yaml"
    };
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
            mc_rtc::log::info("[Parameters] Successfully loaded robot-specific peak_torque_cbf from {}", sp);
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

  for(const auto & robot_key : {std::string("kinova"), std::string("kinova_hammer"), main_robot_name})
  {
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
      if(post.has("arm_nullspace_weight")) post("arm_nullspace_weight", posture.arm_nullspace_weight);
      if(post.has("arm_nullspace_stiffness")) post("arm_nullspace_stiffness", posture.arm_nullspace_stiffness);
      if(post.has("arm_nullspace_damping")) post("arm_nullspace_damping", posture.arm_nullspace_damping);
    }
  }

  if(gp.has("hitting_tasks_paramater"))
  {
    auto ht = gp("hitting_tasks_paramater");
    if(ht.has("arm_nullspace_weight")) ht("arm_nullspace_weight", posture.arm_nullspace_weight);
    if(ht.has("arm_nullspace_stiffness")) ht("arm_nullspace_stiffness", posture.arm_nullspace_stiffness);
    if(ht.has("arm_nullspace_damping")) ht("arm_nullspace_damping", posture.arm_nullspace_damping);
    if(ht.has("nail_target_position")) ht("nail_target_position", trajectory.nail_target_position);
    else if(ht.has("hitting_target")) ht("hitting_target", trajectory.nail_target_position);

    if(ht.has("vector_orientation_task_weight")) ht("vector_orientation_task_weight", vector_orientation.weight);
    if(ht.has("vector_orientation_task_stiffness")) ht("vector_orientation_task_stiffness", vector_orientation.stiffness);
    if(ht.has("vector_orientation_task_damping")) ht("vector_orientation_task_damping", vector_orientation.damping);
    else vector_orientation.damping = 2.0 * std::sqrt(vector_orientation.stiffness);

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

    if(ht.has("curve_constraints"))
    {
      auto cc = ht("curve_constraints");
      if(cc.has("final_velocity")) cc("final_velocity", trajectory.final_velocity);
      else if(cc.has("magic_final_velocity")) cc("magic_final_velocity", trajectory.final_velocity);

      if(cc.has("init_velocity")) cc("init_velocity", trajectory.init_velocity);
      else if(cc.has("magic_init_velocity")) cc("magic_init_velocity", trajectory.init_velocity);
    }
  }

  if(gp.has("mass_maximization"))
  {
    auto mm = gp("mass_maximization");
    if(mm.has("enable")) mm("enable", mass_maximization.enable);
    if(mm.has("weight"))
    {
      mm("weight", mass_maximization.weight);
      if(mass_maximization.enable)
      {
        posture.arm_nullspace_weight = mass_maximization.weight;
      }
    }
    if(mm.has("stiffness"))
    {
      mm("stiffness", mass_maximization.stiffness);
      if(mass_maximization.enable)
      {
        posture.arm_nullspace_stiffness = mass_maximization.stiffness;
      }
    }
    if(mm.has("damping"))
    {
      mm("damping", mass_maximization.damping);
      if(mass_maximization.enable)
      {
        posture.arm_nullspace_damping = mass_maximization.damping;
      }
    }
    else
    {
      mass_maximization.damping = 2.0 * std::sqrt(mass_maximization.stiffness);
    }

    if(mm.has("optimization_weight"))
    {
      mm("optimization_weight", mass_maximization.optimization_weight);
      trajectory.effective_mass_maximization_weight = mass_maximization.optimization_weight;
    }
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
    if(rConf.has("transform_task_stiffness"))
    {
      rConf("transform_task_stiffness", retract.transform_task_stiffness);
      retract.transform_task_damping = 2.0 * std::sqrt(retract.transform_task_stiffness);
    }
    if(rConf.has("transform_task_damping")) rConf("transform_task_damping", retract.transform_task_damping);
    if(rConf.has("transform_task_weight")) rConf("transform_task_weight", retract.transform_task_weight);
    if(rConf.has("posture_task_stiffness")) rConf("posture_task_stiffness", retract.posture_task_stiffness);
    if(rConf.has("posture_task_weight")) rConf("posture_task_weight", retract.posture_task_weight);
    if(rConf.has("timeout")) rConf("timeout", retract.timeout);
    if(rConf.has("compliant_dwell_t")) rConf("compliant_dwell_t", retract.compliant_dwell_t);
    if(rConf.has("enable_gravity_comp_bounce")) rConf("enable_gravity_comp_bounce", retract.enable_gravity_comp_bounce);
    if(rConf.has("enable_compliant_bounce")) rConf("enable_compliant_bounce", retract.enable_compliant_bounce);
    if(rConf.has("compliant_ramp_duration")) rConf("compliant_ramp_duration", retract.compliant_ramp_duration);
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

  enable_friction_compensation_ = params_.friction.enable;
  enable_retract_compliancy = params_.retract.enable_compliant_bounce;
  enable_gravity_comp_bounce_ = params_.retract.enable_gravity_comp_bounce;

  size_t n_joints = robot().refJointOrder().size();
  if(params_.friction.coulomb.size() < n_joints)
  {
    params_.friction.coulomb.resize(n_joints, 2.8);
  }
  if(params_.friction.viscous.size() < n_joints)
  {
    params_.friction.viscous.resize(n_joints, 2.416);
  }
  if(params_.friction.velocity_threshold.size() < n_joints)
  {
    params_.friction.velocity_threshold.resize(n_joints, 0.0349);
  }
}

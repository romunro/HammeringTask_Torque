#include "HammeringTask_Torque.h"

#include <mc_rtc/gui/NumberInput.h>
#include <mc_rtc/gui/IntegerInput.h>
#include <mc_rtc/gui/ArrayInput.h>
#include <mc_rtc/gui/ArrayLabel.h>
#include <mc_rtc/gui/ComboInput.h>
#include <mc_rtc/gui/Label.h>
#include <mc_rtc/gui/Checkbox.h>
#include <mc_rtc/gui/Transform.h>
#include <mc_rtc/gui/Arrow.h>
#include <mc_rtc/gui/Ellipsoid.h>
#include <mc_rtc/gui/plot.h>
#include <mc_rbdyn/rpy_utils.h>
#include <algorithm>
#include <cmath>

void HammeringTask_Torque::addToGUI()
{
  this->gui()->addElement({}, mc_rtc::gui::Button("Stop & Return to Initial", [this]() {
    sequence_stop_requested_ = true;
    return_to_initial_requested_ = true;
    alignment_active_ = false;
    alignment_auto_strike_ = false;
    if(ee_jog_enabled_)
    {
      enable_ee_jog(false);
    }
    ee_jog_hold_current_pose_ = false;
    mc_rtc::log::warning("[GUI] Stop & Return to Initial triggered!");
  }));

  this->gui()->addElement({"Hammering task"},
    mc_rtc::gui::Button("Export Impact Data (Task 1)", [this]() {
      export_impact_prediction_data();
    })
  );

  // 0. Debug visualizations
  this->gui()->addElement({"Hammering task", "Debug"},
    mc_rtc::gui::Transform("Hammer_head Frame (Control)",
      [this]() { return this->robot().frame(params_.hammer_head_frame).position(); }
    ),
    mc_rtc::gui::Transform("Hammer_head Frame (Real)",
      [this]() { return this->realRobot().frame(params_.hammer_head_frame).position(); }
    ),
    mc_rtc::gui::Arrow("Real Hammer Normal",
      mc_rtc::gui::ArrowConfig(mc_rtc::gui::Color(0.1, 0.4, 1.0)),
      [this]() -> Eigen::Vector3d {
        return this->realRobot().frame(params_.hammer_head_frame).position().translation();
      },
      [this]() -> Eigen::Vector3d {
        const auto X_real = this->realRobot().frame(params_.hammer_head_frame).position();
        const Eigen::Vector3d dir = (X_real.rotation().transpose() * normal_vector_to_align_in_hammerhead_frame).normalized();
        return X_real.translation() + 0.20 * dir;
      }
    ),
    mc_rtc::gui::Arrow("Target Hammer Normal @ Setpoint",
      mc_rtc::gui::ArrowConfig(mc_rtc::gui::Color(1.0, 0.15, 0.15)),
      [this]() -> Eigen::Vector3d {
        return bspline_active_ ? nominal_bspline_pos_ : params_.trajectory.nail_target_position;
      },
      [this]() -> Eigen::Vector3d {
        const Eigen::Vector3d origin = bspline_active_ ? nominal_bspline_pos_ : params_.trajectory.nail_target_position;
        const Eigen::Vector3d dir = (-nail_normal_vector_world_frame).normalized();
        return origin + 0.20 * dir;
      }
    ),
    mc_rtc::gui::Arrow("Tracking Error (Real -> Setpoint)",
      mc_rtc::gui::ArrowConfig(mc_rtc::gui::Color(1.0, 0.75, 0.0)),
      [this]() -> Eigen::Vector3d {
        return this->realRobot().frame(params_.hammer_head_frame).position().translation();
      },
      [this]() -> Eigen::Vector3d {
        const Eigen::Vector3d real_pos = this->realRobot().frame(params_.hammer_head_frame).position().translation();
        return bspline_active_ ? nominal_bspline_pos_ : real_pos;
      }
    ),
    mc_rtc::gui::Arrow("DOB Offset (Setpoint -> QP Target)",
      mc_rtc::gui::ArrowConfig(mc_rtc::gui::Color(0.1, 0.9, 0.3)),
      [this]() -> Eigen::Vector3d {
        const Eigen::Vector3d real_pos = this->realRobot().frame(params_.hammer_head_frame).position().translation();
        return bspline_active_ ? nominal_bspline_pos_ : real_pos;
      },
      [this]() -> Eigen::Vector3d {
        const Eigen::Vector3d real_pos = this->realRobot().frame(params_.hammer_head_frame).position().translation();
        return bspline_active_ ? control_target_pos_ : real_pos;
      }
    )
  );

  // 0b. Mobility Ellipsoid RViz/MuJoCo Debug Visualization & Telemetry
  this->gui()->addElement({"Hammering task", "Debug", "Mobility Ellipsoid"},
    mc_rtc::gui::Checkbox("Show Mobility Ellipsoid",
      [this]() { return debug_show_mobility_ellipsoid_; },
      [this]() { set_mobility_ellipsoid_visible(!debug_show_mobility_ellipsoid_); }),
    mc_rtc::gui::NumberInput("Ellipsoid Scale [m*kg]",
      [this]() { return params_.mobility.ellipsoid_scale; },
      [this](double s) { params_.mobility.ellipsoid_scale = std::clamp(s, 0.02, 2.0); }),
    mc_rtc::gui::NumberInput("Max Visual Radius [m]",
      [this]() { return params_.mobility.ellipsoid_max_radius; },
      [this](double r) { params_.mobility.ellipsoid_max_radius = std::clamp(r, 0.05, 0.60); }),
    mc_rtc::gui::Label("m_eff [kg]", [this]() { return mobility_metrics_.m_eff; }),
    mc_rtc::gui::Label("recoil_angle_deg", [this]() { return mobility_metrics_.recoil_angle_deg; }),
    mc_rtc::gui::Label("mob_xz_over_zz", [this]() { return mobility_metrics_.mob_xz_over_zz; }),
    mc_rtc::gui::Label("mob_yz_over_zz", [this]() { return mobility_metrics_.mob_yz_over_zz; }),
    mc_rtc::gui::Label("min_wrist_margin_deg", [this]() { return mobility_metrics_.min_wrist_margin_deg; }),
    mc_rtc::gui::Label("Objective J_v2(q)", [this]() { return mobility_metrics_.objective; }),
    mc_rtc::gui::Label("q* m_eff [kg]", [this]() { return mobility_star_metrics_.m_eff; }),
    mc_rtc::gui::Label("q* recoil_angle_deg", [this]() { return mobility_star_metrics_.recoil_angle_deg; }),
    mc_rtc::gui::Label("q* min_wrist_margin_deg", [this]() { return mobility_star_metrics_.min_wrist_margin_deg; }),
    mc_rtc::gui::Label("q* IK pos err [mm]", [this]() { return mobility_star_pos_err_ * 1000.0; }),
    mc_rtc::gui::Label("Worker Solve [ms]", [this]() { return mobility_worker_solve_ms_; }),
    mc_rtc::gui::Label("LoopDt / Max [ms]", [this]() {
      return fmt::format("{:.2f} / {:.2f}", loop_dt_ms_, loop_dt_max_ms_);
    })
  );
  if(params_.mobility.show_ellipsoid)
  {
    set_mobility_ellipsoid_visible(true);
  }

  // 1. Trajectory configuration
  this->gui()->addElement({"Hammering task", "Trajectory"},
    mc_rtc::gui::NumberInput("BSpline Duration [s]",
      [this]() { return params_.trajectory.duration; },
      [this](double d) { params_.trajectory.duration = std::max(0.1, d); }),
    mc_rtc::gui::ArrayInput("Final Velocity [x, y, z] (m/s)",
      [this]() { return params_.trajectory.final_velocity; },
      [this](const Eigen::Vector3d & v) { params_.trajectory.final_velocity = v; }),
    mc_rtc::gui::ArrayInput("Initial Velocity [x, y, z] (m/s)",
      [this]() { return params_.trajectory.init_velocity; },
      [this](const Eigen::Vector3d & v) { params_.trajectory.init_velocity = v; }),
    mc_rtc::gui::ArrayInput("Hitting Target [x, y, z] (m)",
      [this]() { return params_.trajectory.nail_target_position; },
      [this](const Eigen::Vector3d & target) { params_.trajectory.nail_target_position = target; }),
    mc_rtc::gui::NumberInput("Waypoint Height [m]",
      [this]() { return params_.trajectory.waypoint_height; },
      [this](double h) { params_.trajectory.waypoint_height = h; }),
    mc_rtc::gui::NumberInput("Task Stiffness",
      [this]() { return params_.trajectory.stiffness; },
      [this](double k) { params_.trajectory.stiffness = std::max(0.0, k); }),
    mc_rtc::gui::NumberInput("Task Damping",
      [this]() { return params_.trajectory.damping; },
      [this](double d) { params_.trajectory.damping = std::max(0.0, d); }),
    mc_rtc::gui::NumberInput("Task Weight",
      [this]() { return params_.trajectory.weight; },
      [this](double w) { params_.trajectory.weight = std::max(0.0, w); }),
    mc_rtc::gui::ArrayInput("Dimension Weights [rx, ry, rz, tx, ty, tz]",
      [this]() { return params_.trajectory.dimweights; },
      [this](const Eigen::Vector6d & dw) { params_.trajectory.dimweights = dw; }),
    mc_rtc::gui::NumberInput("Orientation Target Weight",
      [this]() { return params_.vector_orientation.weight; },
      [this](double w) { params_.vector_orientation.weight = std::max(0.0, w); }),
    mc_rtc::gui::NumberInput("Orientation Stiffness",
      [this]() { return params_.vector_orientation.stiffness; },
      [this](double s) { params_.vector_orientation.stiffness = std::max(0.0, s); }),
    mc_rtc::gui::NumberInput("Orientation Damping",
      [this]() { return params_.vector_orientation.damping; },
      [this](double d) { params_.vector_orientation.damping = std::max(0.0, d); }),
    mc_rtc::gui::NumberInput("Orientation Min Weight Ratio [0..1]",
      [this]() { return params_.vector_orientation.min_weight_ratio; },
      [this](double r) { params_.vector_orientation.min_weight_ratio = std::clamp(r, 0.0, 1.0); }),
    mc_rtc::gui::NumberInput("Orientation Ramp End Fraction [0.1..1]",
      [this]() { return params_.vector_orientation.weight_ramp_end_fraction; },
      [this](double f) { params_.vector_orientation.weight_ramp_end_fraction = std::clamp(f, 0.1, 1.0); }),
    mc_rtc::gui::NumberInput("Secondary Orientation Ratio [0..1]",
      [this]() { return params_.vector_orientation.secondary_weight_ratio; },
      [this](double r) { params_.vector_orientation.secondary_weight_ratio = std::clamp(r, 0.0, 1.0); })
  );

  // 1.2 End-Effector Tracker (Nail Finding & Positioning)
  this->gui()->addElement({"Hammering task", "End-Effector Tracker"},
    mc_rtc::gui::Checkbox("Enable 6-DOF End-Effector Tracker",
      [this]() { return ee_jog_enabled_; },
      [this]() { enable_ee_jog(!ee_jog_enabled_); }),
    mc_rtc::gui::Transform("EE Target Pose",
      [this]() -> const sva::PTransformd & {
        if(!ee_jog_enabled_)
        {
          const_cast<HammeringTask_Torque *>(this)->ee_jog_target_pose_ =
              this->robot().frame(params_.hammer_head_frame).position();
          const_cast<HammeringTask_Torque *>(this)->ee_jog_active_pose_ = ee_jog_target_pose_;
        }
        return ee_jog_target_pose_;
      },
      [this](const sva::PTransformd & tf) {
        if(!ee_jog_enabled_) enable_ee_jog(true);
        if(ee_jog_enabled_) ee_jog_target_pose_ = tf;
      }),
    mc_rtc::gui::ArrayLabel("Current Hammer Pos (Real) [m]", {"x", "y", "z"},
      [this]() -> Eigen::Vector3d {
        return this->realRobot().frame(params_.hammer_head_frame).position().translation();
      }),
    mc_rtc::gui::ArrayLabel("Current Target Pos [m]", {"x", "y", "z"},
      [this]() -> Eigen::Vector3d { return ee_jog_target_pose_.translation(); }),
    mc_rtc::gui::ArrayLabel("Current Target RPY [deg]", {"r", "p", "y"},
      [this]() -> Eigen::Vector3d {
        return mc_rbdyn::rpyFromMat(ee_jog_target_pose_.rotation()) * 180.0 / M_PI;
      }),

    // Position inputs & coarse/fine buttons
    mc_rtc::gui::NumberInput("Target X [m]",
      [this]() { return ee_jog_target_pose_.translation().x(); },
      [this](double v) { if(!ee_jog_enabled_) enable_ee_jog(true); if(ee_jog_enabled_) ee_jog_target_pose_.translation().x() = v; }),
    mc_rtc::gui::Button("X +2 cm", [this]() { if(!ee_jog_enabled_) enable_ee_jog(true); if(ee_jog_enabled_) ee_jog_target_pose_.translation().x() += 0.02; }),
    mc_rtc::gui::Button("X -2 cm", [this]() { if(!ee_jog_enabled_) enable_ee_jog(true); if(ee_jog_enabled_) ee_jog_target_pose_.translation().x() -= 0.02; }),
    mc_rtc::gui::Button("X +5 mm", [this]() { if(!ee_jog_enabled_) enable_ee_jog(true); if(ee_jog_enabled_) ee_jog_target_pose_.translation().x() += 0.005; }),
    mc_rtc::gui::Button("X -5 mm", [this]() { if(!ee_jog_enabled_) enable_ee_jog(true); if(ee_jog_enabled_) ee_jog_target_pose_.translation().x() -= 0.005; }),

    mc_rtc::gui::NumberInput("Target Y [m]",
      [this]() { return ee_jog_target_pose_.translation().y(); },
      [this](double v) { if(!ee_jog_enabled_) enable_ee_jog(true); if(ee_jog_enabled_) ee_jog_target_pose_.translation().y() = v; }),
    mc_rtc::gui::Button("Y +2 cm", [this]() { if(!ee_jog_enabled_) enable_ee_jog(true); if(ee_jog_enabled_) ee_jog_target_pose_.translation().y() += 0.02; }),
    mc_rtc::gui::Button("Y -2 cm", [this]() { if(!ee_jog_enabled_) enable_ee_jog(true); if(ee_jog_enabled_) ee_jog_target_pose_.translation().y() -= 0.02; }),
    mc_rtc::gui::Button("Y +5 mm", [this]() { if(!ee_jog_enabled_) enable_ee_jog(true); if(ee_jog_enabled_) ee_jog_target_pose_.translation().y() += 0.005; }),
    mc_rtc::gui::Button("Y -5 mm", [this]() { if(!ee_jog_enabled_) enable_ee_jog(true); if(ee_jog_enabled_) ee_jog_target_pose_.translation().y() -= 0.005; }),

    mc_rtc::gui::NumberInput("Target Z [m]",
      [this]() { return ee_jog_target_pose_.translation().z(); },
      [this](double v) { if(!ee_jog_enabled_) enable_ee_jog(true); if(ee_jog_enabled_) ee_jog_target_pose_.translation().z() = v; }),
    mc_rtc::gui::Button("Z +2 cm", [this]() { if(!ee_jog_enabled_) enable_ee_jog(true); if(ee_jog_enabled_) ee_jog_target_pose_.translation().z() += 0.02; }),
    mc_rtc::gui::Button("Z -2 cm", [this]() { if(!ee_jog_enabled_) enable_ee_jog(true); if(ee_jog_enabled_) ee_jog_target_pose_.translation().z() -= 0.02; }),
    mc_rtc::gui::Button("Z +5 mm", [this]() { if(!ee_jog_enabled_) enable_ee_jog(true); if(ee_jog_enabled_) ee_jog_target_pose_.translation().z() += 0.005; }),
    mc_rtc::gui::Button("Z -5 mm", [this]() { if(!ee_jog_enabled_) enable_ee_jog(true); if(ee_jog_enabled_) ee_jog_target_pose_.translation().z() -= 0.005; }),

    // Orientation inputs & buttons
    mc_rtc::gui::NumberInput("Target Roll [deg]",
      [this]() { return mc_rbdyn::rpyFromMat(ee_jog_target_pose_.rotation()).x() * 180.0 / M_PI; },
      [this](double deg) {
        if(!ee_jog_enabled_) enable_ee_jog(true);
        if(!ee_jog_enabled_) return;
        Eigen::Vector3d rpy = mc_rbdyn::rpyFromMat(ee_jog_target_pose_.rotation());
        rpy.x() = deg * M_PI / 180.0;
        ee_jog_target_pose_.rotation() = mc_rbdyn::rpyToMat(rpy);
      }),
    mc_rtc::gui::Button("Roll +5 deg", [this]() {
      if(!ee_jog_enabled_) enable_ee_jog(true);
      if(!ee_jog_enabled_) return;
      Eigen::Vector3d rpy = mc_rbdyn::rpyFromMat(ee_jog_target_pose_.rotation());
      rpy.x() += 5.0 * M_PI / 180.0;
      ee_jog_target_pose_.rotation() = mc_rbdyn::rpyToMat(rpy);
    }),
    mc_rtc::gui::Button("Roll -5 deg", [this]() {
      if(!ee_jog_enabled_) enable_ee_jog(true);
      if(!ee_jog_enabled_) return;
      Eigen::Vector3d rpy = mc_rbdyn::rpyFromMat(ee_jog_target_pose_.rotation());
      rpy.x() -= 5.0 * M_PI / 180.0;
      ee_jog_target_pose_.rotation() = mc_rbdyn::rpyToMat(rpy);
    }),

    mc_rtc::gui::NumberInput("Target Pitch [deg]",
      [this]() { return mc_rbdyn::rpyFromMat(ee_jog_target_pose_.rotation()).y() * 180.0 / M_PI; },
      [this](double deg) {
        if(!ee_jog_enabled_) enable_ee_jog(true);
        if(!ee_jog_enabled_) return;
        Eigen::Vector3d rpy = mc_rbdyn::rpyFromMat(ee_jog_target_pose_.rotation());
        rpy.y() = deg * M_PI / 180.0;
        ee_jog_target_pose_.rotation() = mc_rbdyn::rpyToMat(rpy);
      }),
    mc_rtc::gui::Button("Pitch +5 deg", [this]() {
      if(!ee_jog_enabled_) enable_ee_jog(true);
      if(!ee_jog_enabled_) return;
      Eigen::Vector3d rpy = mc_rbdyn::rpyFromMat(ee_jog_target_pose_.rotation());
      rpy.y() += 5.0 * M_PI / 180.0;
      ee_jog_target_pose_.rotation() = mc_rbdyn::rpyToMat(rpy);
    }),
    mc_rtc::gui::Button("Pitch -5 deg", [this]() {
      if(!ee_jog_enabled_) enable_ee_jog(true);
      if(!ee_jog_enabled_) return;
      Eigen::Vector3d rpy = mc_rbdyn::rpyFromMat(ee_jog_target_pose_.rotation());
      rpy.y() -= 5.0 * M_PI / 180.0;
      ee_jog_target_pose_.rotation() = mc_rbdyn::rpyToMat(rpy);
    }),

    mc_rtc::gui::NumberInput("Target Yaw [deg]",
      [this]() { return mc_rbdyn::rpyFromMat(ee_jog_target_pose_.rotation()).z() * 180.0 / M_PI; },
      [this](double deg) {
        if(!ee_jog_enabled_) enable_ee_jog(true);
        if(!ee_jog_enabled_) return;
        Eigen::Vector3d rpy = mc_rbdyn::rpyFromMat(ee_jog_target_pose_.rotation());
        rpy.z() = deg * M_PI / 180.0;
        ee_jog_target_pose_.rotation() = mc_rbdyn::rpyToMat(rpy);
      }),
    mc_rtc::gui::Button("Yaw +5 deg", [this]() {
      if(!ee_jog_enabled_) enable_ee_jog(true);
      if(!ee_jog_enabled_) return;
      Eigen::Vector3d rpy = mc_rbdyn::rpyFromMat(ee_jog_target_pose_.rotation());
      rpy.z() += 5.0 * M_PI / 180.0;
      ee_jog_target_pose_.rotation() = mc_rbdyn::rpyToMat(rpy);
    }),
    mc_rtc::gui::Button("Yaw -5 deg", [this]() {
      if(!ee_jog_enabled_) enable_ee_jog(true);
      if(!ee_jog_enabled_) return;
      Eigen::Vector3d rpy = mc_rbdyn::rpyFromMat(ee_jog_target_pose_.rotation());
      rpy.z() -= 5.0 * M_PI / 180.0;
      ee_jog_target_pose_.rotation() = mc_rbdyn::rpyToMat(rpy);
    }),

    // High-level positioning & nail-setting actions
    mc_rtc::gui::Button("Align Hammer Vertical (Strike Orientation)", [this]() {
      if(!ee_jog_enabled_) enable_ee_jog(true);
      if(!ee_jog_enabled_) return;
      ee_jog_target_pose_.rotation() = strike_orientation();
      ee_jog_target_pose_.translation().x() = 0.5;
      ee_jog_target_pose_.translation().y() = 0.6;
      mc_rtc::log::info(
          "[GUI] Aligning hammer head smoothly to vertical strike orientation (roll=90 deg) at [x=0.50, y=0.60, z={:.3f}].",
          ee_jog_target_pose_.translation().z());
    }),
    mc_rtc::gui::Button("Reset Tracker Target to Current Pose", [this]() {
      ee_jog_target_pose_ = robot().frame(params_.hammer_head_frame).position();
      ee_jog_active_pose_ = ee_jog_target_pose_;
      if(ee_jog_task_)
      {
        ee_jog_task_->target(ee_jog_active_pose_);
        ee_jog_task_->refVelB(sva::MotionVecd::Zero());
        ee_jog_task_->refAccel(sva::MotionVecd::Zero());
      }
      mc_rtc::log::info("[GUI] EE Tracker target reset to current hammer pose.");
    }),
    mc_rtc::gui::Button("Set Hitting Target [X, Y, Z] from Current Hammer Pose", [this]() {
      // Save realRobot() so nail_target_position matches the physical nail pose without sag offset
      Eigen::Vector3d pos = this->realRobot().frame(params_.hammer_head_frame).position().translation();
      params_.trajectory.nail_target_position = pos;
      mc_rtc::log::success("[GUI] Updated Hitting Target [X, Y, Z] from current real hammer pose: [{:.4f}, {:.4f}, {:.4f}]",
                           pos.x(), pos.y(), pos.z());
    }),
    mc_rtc::gui::Button("Move to Retract / Ready Spot Above Nail", [this]() {
      move_ee_to_retract_spot();
    }),
    mc_rtc::gui::Button("Smooth Return to Initial Posture", [this]() {
      request_smooth_return_to_initial();
    }),
    mc_rtc::gui::Button("Set Initial Posture from Current Pose", [this]() {
      saved_initial_posture_ = robot().mbc().q;
      mc_rtc::log::info("[GUI] Saved current joint configuration as initial return posture.");
    }),

    // Tracker gain & speed tuning
    mc_rtc::gui::NumberInput("Tracker Stiffness",
      [this]() { return ee_jog_stiffness_; },
      [this](double s) {
        ee_jog_stiffness_ = std::max(0.5, s);
        ee_jog_damping_ = 2.0 * std::sqrt(ee_jog_stiffness_);
        if(ee_jog_task_) { ee_jog_task_->stiffness(ee_jog_stiffness_); ee_jog_task_->damping(ee_jog_damping_); }
      }),
    mc_rtc::gui::NumberInput("Tracker Weight",
      [this]() { return ee_jog_weight_; },
      [this](double w) {
        ee_jog_weight_ = std::max(1.0, w);
        if(ee_jog_task_) ee_jog_task_->weight(ee_jog_weight_);
      }),
    mc_rtc::gui::NumberInput("Max Linear Speed [m/s]",
      [this]() { return ee_jog_max_linear_vel_; },
      [this](double v) { ee_jog_max_linear_vel_ = std::clamp(v, 0.01, 0.25); }),
    mc_rtc::gui::NumberInput("Max Angular Speed [deg/s]",
      [this]() { return ee_jog_max_angular_vel_ * 180.0 / M_PI; },
      [this](double v) { ee_jog_max_angular_vel_ = std::clamp(v, 1.0, 60.0) * M_PI / 180.0; })
  );

  // 1.4 Bertec Force Plate & Multi-Hit Controls
  this->gui()->addElement({"Hammering task", "Bertec & Multi-Hit"},
    mc_rtc::gui::Label("Bertec Connected", [this]() -> bool { return bertec_connected_; }),
    mc_rtc::gui::ArrayLabel("Live Bertec Force [N]", {"Fx", "Fy", "Fz"},
      [this]() -> Eigen::Vector3d { return bertec_wrench_.force(); }),
    mc_rtc::gui::Label("Live Bertec Force Norm [N]", [this]() { return bertec_wrench_.force().norm(); }),
    mc_rtc::gui::Label("Live LeftHand Force Norm [N]", [this]() {
      return realRobot().hasForceSensor("LeftHandForceSensor")
                 ? realRobot().forceSensor("LeftHandForceSensor").force().norm()
                 : 0.0;
    }),
    mc_rtc::gui::Button("Tare Bertec", [this]() {
      if(datastore().has("BertecForceSensor::tare"))
      {
        datastore().get<std::function<void()>>("BertecForceSensor::tare")();
        mc_rtc::log::info("[GUI] Requested BertecForceSensor tare.");
      }
      else
      {
        mc_rtc::log::warning("[GUI] BertecForceSensor::tare not available in datastore.");
      }
    }),
    mc_rtc::gui::IntegerInput("Number of Hits (max_hits)",
      [this]() { return params_.impact.max_hits; },
      [this](int n) { params_.impact.max_hits = std::max(1, n); }),
    mc_rtc::gui::NumberInput("Bertec Force Threshold [N]",
      [this]() { return params_.impact.bertec_force_threshold; },
      [this](double v) { params_.impact.bertec_force_threshold = std::max(1.0, v); }),
    mc_rtc::gui::NumberInput("LeftHand Force Threshold [N]",
      [this]() { return params_.impact.sensor_force_threshold; },
      [this](double v) { params_.impact.sensor_force_threshold = std::max(1.0, v); }),
    mc_rtc::gui::Checkbox("Update Target Z from Bertec",
      [this]() { return params_.impact.update_z_from_bertec; },
      [this]() { params_.impact.update_z_from_bertec = !params_.impact.update_z_from_bertec; }),
    mc_rtc::gui::NumberInput("Bertec Z Offset [m] (-ve = deeper)",
      [this]() { return params_.impact.bertec_z_offset; },
      [this](double v) { params_.impact.bertec_z_offset = v; }),
    mc_rtc::gui::NumberInput("Min Safe Target Z [m]",
      [this]() { return params_.impact.min_target_z; },
      [this](double v) { params_.impact.min_target_z = v; }),
    mc_rtc::gui::NumberInput("Early Exit Proximity Radius [m]",
      [this]() { return params_.impact.early_exit_max_distance; },
      [this](double v) { params_.impact.early_exit_max_distance = std::max(0.02, v); }),
    mc_rtc::gui::Checkbox("Sim: Mirror LeftHandForceSensor as Bertec",
      [this]() { return sim_bertec_from_hand_; },
      [this]() { sim_bertec_from_hand_ = !sim_bertec_from_hand_; }),
    mc_rtc::gui::Label("Last Exit Reason", [this]() { return swing_exit_reason_; }),
    mc_rtc::gui::Label("Last Impact LH Force Norm [N]", [this]() { return last_impact_lh_force_norm_; }),
    mc_rtc::gui::ArrayLabel("Last Impact LH Force [N]", {"Fx", "Fy", "Fz"},
      [this]() -> const Eigen::Vector3d & { return last_impact_lh_force_vec_; }),
    mc_rtc::gui::Label("Last Impact Bertec Force Norm [N]", [this]() { return last_impact_bertec_force_norm_; }),
    mc_rtc::gui::ArrayLabel("Last Impact Bertec Force [N]", {"Fx", "Fy", "Fz"},
      [this]() -> const Eigen::Vector3d & { return last_impact_bertec_force_vec_; }),
    mc_rtc::gui::Label("Last Bertec Impact Z [m]", [this]() { return last_bertec_impact_z_; }),
    mc_rtc::gui::Label("Bertec Triggered Last Hit", [this]() -> bool { return bertec_triggered_last_hit_; })
  );

  // 1.5 Global Posture Task
  this->gui()->addElement({"Hammering task", "Global Posture Task"},
    mc_rtc::gui::NumberInput("Stiffness",
      [this]() { return params_.posture.base_stiffness; },
      [this](double v) {
        params_.posture.base_stiffness = std::max(0.0, v);
        apply_parameters();
      }),
    mc_rtc::gui::NumberInput("Damping",
      [this]() { return params_.posture.base_damping; },
      [this](double v) {
        params_.posture.base_damping = std::max(0.0, v);
        apply_parameters();
      }),
    mc_rtc::gui::NumberInput("Weight",
      [this]() { return params_.posture.base_weight; },
      [this](double v) { params_.posture.base_weight = std::max(0.0, v); apply_parameters(); }),
    mc_rtc::gui::NumberInput("Return Ramp Duration [s]",
      [this]() { return params_.posture.return_ramp_duration; },
      [this](double v) { params_.posture.return_ramp_duration = std::max(0.0, v); })
  );

  // 1.6 LIPM Stabilizer tuning & telemetry
  this->gui()->addElement({"Hammering task", "Stabilizer"},
    mc_rtc::gui::Label("DCM Error Norm [m]", [this]() { return stabilizer_dcm_error_norm_; }),
    mc_rtc::gui::Label("ZMP Error Norm [m]", [this]() { return stabilizer_zmp_error_norm_; }),
    mc_rtc::gui::Label("Stabilizer Eval Norm", [this]() { return stabilizing_eval_norm; }),
    mc_rtc::gui::ArrayInput("CoP Admittance [Ax, Ay]", {"Ax", "Ay"},
      [this]() { return params_.stabilizer.contact_admittance; },
      [this](const Eigen::Vector2d & v) { params_.stabilizer.contact_admittance = v; apply_parameters(); }),
    mc_rtc::gui::ArrayInput("ZMPCC CoM Admittance [Ax, Ay]", {"Ax", "Ay"},
      [this]() { return params_.stabilizer.zmpcc_com_admittance; },
      [this](const Eigen::Vector2d & v) { params_.stabilizer.zmpcc_com_admittance = v; apply_parameters(); }),
    mc_rtc::gui::NumberInput("DF Admittance Z",
      [this]() { return params_.stabilizer.df_admittance.z(); },
      [this](double v) { params_.stabilizer.df_admittance.z() = std::max(0.0, v); apply_parameters(); }),
    mc_rtc::gui::ArrayInput("DCM P", {"Px", "Py"},
      [this]() { return params_.stabilizer.dcm_p; },
      [this](const Eigen::Vector2d & v) { params_.stabilizer.dcm_p = v; apply_parameters(); }),
    mc_rtc::gui::ArrayInput("DCM I", {"Ix", "Iy"},
      [this]() { return params_.stabilizer.dcm_i; },
      [this](const Eigen::Vector2d & v) { params_.stabilizer.dcm_i = v; apply_parameters(); }),
    mc_rtc::gui::ArrayInput("DCM D", {"Dx", "Dy"},
      [this]() { return params_.stabilizer.dcm_d; },
      [this](const Eigen::Vector2d & v) { params_.stabilizer.dcm_d = v; apply_parameters(); }),
    mc_rtc::gui::NumberInput("CoM Height [m]",
      [this]() { return params_.stabilizer.has_com_height ? params_.stabilizer.com_height : nominal_com_.z(); },
      [this](double v) {
        params_.stabilizer.com_height = v;
        params_.stabilizer.has_com_height = true;
        apply_parameters();
      }),
    mc_rtc::gui::NumberInput("Torso Pitch [rad]",
      [this]() { return params_.stabilizer.torso_pitch; },
      [this](double v) {
        params_.stabilizer.torso_pitch = v;
        apply_parameters();
      })
  );

  // 2. Impulse Constraint configuration
  this->gui()->addElement({"Hammering task", "Impulse Constraint"},
    mc_rtc::gui::Checkbox("Enable Impulse Calculation",
      [this]() { return params_.impulse.enable_calculation; },
      [this]() { params_.impulse.enable_calculation = !params_.impulse.enable_calculation; }),
    mc_rtc::gui::Checkbox(params_.linear_constraint_button_name,
      [this]() { return params_.impulse.linear_impulsive_torque_ctr_flag; },
      [this]() { params_.impulse.linear_impulsive_torque_ctr_flag = !params_.impulse.linear_impulsive_torque_ctr_flag; }),
    mc_rtc::gui::NumberInput("Restitution (c_res)",
      [this]() { return params_.impulse.c_res; },
      [this](double val) { params_.impulse.c_res = val; }),
    mc_rtc::gui::NumberInput("Time window dt [s]",
      [this]() { return params_.impulse.delta_t; },
      [this](double val) { params_.impulse.delta_t = val; }),
    mc_rtc::gui::NumberInput("Torque Limit Multiplier",
      [this]() { return params_.impulse.limit_multiplier; },
      [this](double val) { params_.impulse.limit_multiplier = val; }),
    mc_rtc::gui::NumberInput("Tau High Multiplier",
      [this]() { return params_.impulse.tau_high_multiplier; },
      [this](double val) { params_.impulse.tau_high_multiplier = val; }),
    mc_rtc::gui::NumberInput("Lambda High",
      [this]() { return params_.impulse.lambda_high; },
      [this](double val) { params_.impulse.lambda_high = val; }),
    mc_rtc::gui::NumberInput("Lambda Low",
      [this]() { return params_.impulse.lambda_low; },
      [this](double val) { params_.impulse.lambda_low = val; }),
    mc_rtc::gui::NumberInput("Distance Ratio (K)",
      [this]() { return params_.impulse.K; },
      [this](double val) { params_.impulse.K = val; }),
    mc_rtc::gui::NumberInput("Activation Height [m]",
      [this]() { return params_.impulse.activation_height; },
      [this](double val) { params_.impulse.activation_height = val; }),
    mc_rtc::gui::NumberInput("Impact Force Threshold [N]",
      [this]() { return params_.impact.sensor_force_threshold; },
      [this](double val) { params_.impact.sensor_force_threshold = val; })
  );

  // 2b. Peak Torque CBF Constraint configuration
  this->gui()->addElement({"Hammering task", "Peak Torque CBF"},
    mc_rtc::gui::Checkbox("Enable Analytical Peak Torque CBF",
      [this]() { return params_.peak_torque.enable; },
      [this]() {
        params_.peak_torque.enable = !params_.peak_torque.enable;
        if(!params_.peak_torque.enable)
        {
          params_.impulse.enable_calculation = true;
        }
      }),
    mc_rtc::gui::NumberInput("CBF Gamma (Convergence Rate)",
      [this]() { return params_.peak_torque.gamma; },
      [this](double val) {
        params_.peak_torque.gamma = val;
        if(peakTorqueConstraint && peakTorqueConstraint->function())
        {
          peakTorqueConstraint->function()->gamma(val);
        }
      }),
    mc_rtc::gui::NumberInput("Torque Limit Multiplier",
      [this]() { return params_.peak_torque.torque_limit_multiplier; },
      [this](double val) {
        params_.peak_torque.torque_limit_multiplier = val;
        if(peakTorqueConstraint && peakTorqueConstraint->function())
        {
          peakTorqueConstraint->function()->limitMultiplier(val);
        }
      }),
    mc_rtc::gui::NumberInput("Worker Frequency [Hz]",
      [this]() { return params_.peak_torque.update_frequency; },
      [this](double val) { params_.peak_torque.update_frequency = val; }),
    mc_rtc::gui::Label("Per-Joint Friction Entries", [this]() -> int {
      return static_cast<int>(params_.peak_torque.joint_friction.size());
    }),
    mc_rtc::gui::Label("CBF Active", [this]() -> bool { return peak_torque_cbf_active; }),
    mc_rtc::gui::Label("Worker Solve Time [ms]", [this]() -> double {
      return peakTorqueConstraint ? peakTorqueConstraint->lastSolveTimeMs() : 0.0;
    }),
    mc_rtc::gui::Label("Modal Horizon [ms]", [this]() -> double {
      return peakTorqueConstraint ? peakTorqueConstraint->lastEffectiveHorizon() * 1000.0 : 0.0;
    }),
    mc_rtc::gui::Label("Min Eigenfreq [rad/s]", [this]() -> double {
      return peakTorqueConstraint ? peakTorqueConstraint->lastOmegaMin() : 0.0;
    }),
    mc_rtc::gui::Label("Buffer Updates", [this]() -> uint64_t {
      return peakTorqueConstraint ? peakTorqueConstraint->updateSeq() : 0;
    })
  );

  // 3. Controller Status & Safety
  this->gui()->addElement({"Hammering task", "Status"},
    mc_rtc::gui::Label("Control Mode", [this]() { return params_.control_mode; }),
    mc_rtc::gui::Label("Impact detected", [this]() -> bool { return impact_detected; }),
    mc_rtc::gui::Label("Last exit reason", [this]() { return swing_exit_reason_; }),
    mc_rtc::gui::Label("Impulse constraint active", [this]() -> bool { return impulsive_constraint_flag; }),
    mc_rtc::gui::Label("Peak torque CBF active", [this]() -> bool { return peak_torque_cbf_active; }),
    mc_rtc::gui::Label("Completed trajectories", [this]() { return trajectories_executed; }),
    mc_rtc::gui::Label("Number of hits", [this]() { return number_of_hits; }),
    mc_rtc::gui::Label("Max Arm Tracking Error [rad]", [this]() { return max_arm_tracking_error_; }),
    mc_rtc::gui::Label("Max Arm Motor Current [A]", [this]() { return max_arm_motor_current_; }),
    mc_rtc::gui::Checkbox("Enable Tracking Error Guard",
      [this]() { return params_.safety.enable_tracking_error_guard; },
      [this]() { params_.safety.enable_tracking_error_guard = !params_.safety.enable_tracking_error_guard; }),
    mc_rtc::gui::NumberInput("Max Allowed Tracking Error [rad]",
      [this]() { return params_.safety.max_arm_tracking_error; },
      [this](double v) { params_.safety.max_arm_tracking_error = std::max(0.02, v); })
  );

  using Color = mc_rtc::gui::Color;
  using Style = mc_rtc::gui::plot::Style;

  auto get_plot_upper = [this](int dof) -> double {
    if(selected_plot_mode_ == "Derivative of Impulsive Torque")
    {
      return (tau_imp_derivate_high_limit.size() > dof) ? tau_imp_derivate_high_limit(dof) : 0.0;
    }
    if(impulseConstraint && impulseConstraint->TorqueHigherLimit().size() > dof)
    {
      return impulseConstraint->TorqueHigherLimit()(dof);
    }
    return robot().tvmRobot().limits().tu(dof) * params_.impulse.limit_multiplier;
  };

  auto get_plot_lower = [this](int dof) -> double {
    if(selected_plot_mode_ == "Derivative of Impulsive Torque")
    {
      return (tau_imp_derivate_low_limit.size() > dof) ? tau_imp_derivate_low_limit(dof) : 0.0;
    }
    if(impulseConstraint && impulseConstraint->TorqueLowerLimit().size() > dof)
    {
      return impulseConstraint->TorqueLowerLimit()(dof);
    }
    return robot().tvmRobot().limits().tl(dof) * params_.impulse.limit_multiplier;
  };

  auto get_plot_out = [this](int dof) -> double {
    if(selected_plot_mode_ == "Derivative of Impulsive Torque")
    {
      return (tau_imp_derivate.size() > dof) ? tau_imp_derivate(dof) : 0.0;
    }
    return (tau_imp_act.size() > dof) ? tau_imp_act(dof) : 0.0;
  };

  this->gui()->addElement({"Hammering task", "Friction Compensation"},
    mc_rtc::gui::Checkbox("Enable Friction Compensation (Torque mode only)",
      [this]() { return enable_friction_compensation_; },
      [this]() { enable_friction_compensation_ = !enable_friction_compensation_; }),
    mc_rtc::gui::NumberInput("Coulomb Friction tau_c [Nm]",
      [this]() { return params_.friction.tau_c; },
      [this](double v) { params_.friction.tau_c = std::max(0.0, v); }),
    mc_rtc::gui::NumberInput("Viscous Friction f_v [Nm/(rad/s)]",
      [this]() { return params_.friction.f_v; },
      [this](double v) { params_.friction.f_v = std::max(0.0, v); }),
    mc_rtc::gui::NumberInput("Velocity Threshold v_th [rad/s]",
      [this]() { return params_.friction.v_th; },
      [this](double v) { params_.friction.v_th = std::max(1e-4, v); }),
    mc_rtc::gui::Checkbox("Use Reference Velocity (Feedforward)",
      [this]() { return params_.friction.use_ref_vel; },
      [this]() { params_.friction.use_ref_vel = !params_.friction.use_ref_vel; })
  );

  // 5. Mass Maximization & Mobility Alignment configuration & telemetry
  this->gui()->addElement({"Hammering task", "Mass Maximization"},
    mc_rtc::gui::Checkbox("Use q*_impact Posture Target in Swing",
      [this]() { return params_.mobility.use_impact_pose_posture; },
      [this]() { params_.mobility.use_impact_pose_posture = !params_.mobility.use_impact_pose_posture; }),
    mc_rtc::gui::Checkbox("Pre-Swing Posture Alignment (Idle)",
      [this]() { return pre_swing_posture_align_enabled_; },
      [this]() { pre_swing_posture_align_enabled_ = !pre_swing_posture_align_enabled_; }),
    mc_rtc::gui::NumberInput("Step Gain alpha (Idle)",
      [this]() { return params_.mobility.step_gain; },
      [this](double w) { params_.mobility.step_gain = std::max(0.0, w); }),
    mc_rtc::gui::NumberInput("Weight w_m ((Lambda^-1_nn)^2)",
      [this]() { return params_.mobility.w_m; },
      [this](double w) { params_.mobility.w_m = std::max(0.0, w); }),
    mc_rtc::gui::NumberInput("Weight w_a (tan^2 recoil)",
      [this]() { return params_.mobility.w_a; },
      [this](double w) { params_.mobility.w_a = std::max(0.0, w); }),
    mc_rtc::gui::NumberInput("Weight w_lim (Deadzone Barrier)",
      [this]() { return params_.mobility.w_lim; },
      [this](double w) { params_.mobility.w_lim = std::max(0.0, w); }),
    mc_rtc::gui::NumberInput("Weight w_reg (Branch Regularization)",
      [this]() { return params_.mobility.w_reg; },
      [this](double w) { params_.mobility.w_reg = std::max(0.0, w); }),
    mc_rtc::gui::NumberInput("Barrier Power p (2 or 3)",
      [this]() { return static_cast<double>(params_.mobility.lim_barrier_power); },
      [this](double v) { params_.mobility.lim_barrier_power = (v >= 2.5) ? 3 : 2; }),
    mc_rtc::gui::NumberInput("Wrist Margin [deg]",
      [this]() { return params_.mobility.wrist_margin_deg; },
      [this](double v) { params_.mobility.wrist_margin_deg = std::clamp(v, 0.0, 45.0); }),
    mc_rtc::gui::NumberInput("Arm Margin [deg]",
      [this]() { return params_.mobility.arm_margin_deg; },
      [this](double v) { params_.mobility.arm_margin_deg = std::clamp(v, 0.0, 45.0); }),
    mc_rtc::gui::NumberInput("Max Joint Step Vel [rad/s]",
      [this]() { return params_.mobility.max_joint_vel; },
      [this](double v) { params_.mobility.max_joint_vel = std::clamp(v, 0.02, 2.0); }),
    mc_rtc::gui::NumberInput("Worker Update Rate [Hz]",
      [this]() { return params_.mobility.update_rate_hz; },
      [this](double v) { params_.mobility.update_rate_hz = std::clamp(v, 5.0, 50.0); }),
    mc_rtc::gui::Checkbox("Include Torso Joints (WP, WY)",
      [this]() { return params_.mobility.include_torso_joints; },
      [this]() { params_.mobility.include_torso_joints = !params_.mobility.include_torso_joints; }),
    mc_rtc::gui::NumberInput("Effective Mass Maximization Weight (Legacy)",
      [this]() { return params_.trajectory.effective_mass_maximization_weight; },
      [this](double w) { params_.trajectory.effective_mass_maximization_weight = std::max(0.0, w); }),
    mc_rtc::gui::NumberInput("Arm Nullspace Weight",
      [this]() { return params_.posture.arm_nullspace_weight; },
      [this](double w) { params_.posture.arm_nullspace_weight = std::max(1e-4, w); }),
    mc_rtc::gui::NumberInput("Arm Nullspace Stiffness",
      [this]() { return params_.posture.arm_nullspace_stiffness; },
      [this](double s) { params_.posture.arm_nullspace_stiffness = std::max(0.0, s); }),
    mc_rtc::gui::NumberInput("Arm Nullspace Damping",
      [this]() { return params_.posture.arm_nullspace_damping; },
      [this](double d) { params_.posture.arm_nullspace_damping = std::max(0.0, d); }),
    mc_rtc::gui::Label("Mobility m_eff [kg]", [this]() { return mobility_metrics_.m_eff; }),
    mc_rtc::gui::Label("Recoil Angle [deg]", [this]() { return mobility_metrics_.recoil_angle_deg; }),
    mc_rtc::gui::Label("Min Wrist Margin [deg]", [this]() { return mobility_metrics_.min_wrist_margin_deg; }),
    mc_rtc::gui::Label("Objective J_v2(q)", [this]() { return mobility_metrics_.objective; }),
    mc_rtc::gui::Label("q* Valid", [this]() { return has_q_star_impact_ ? "YES" : "NO"; }),
    mc_rtc::gui::Label("q* m_eff [kg]", [this]() { return mobility_star_metrics_.m_eff; }),
    mc_rtc::gui::Label("q* Recoil Angle [deg]", [this]() { return mobility_star_metrics_.recoil_angle_deg; }),
    mc_rtc::gui::Label("q* Min Wrist Margin [deg]", [this]() { return mobility_star_metrics_.min_wrist_margin_deg; }),
    mc_rtc::gui::Label("q* Tracking Err Inf [rad]", [this]() { return compute_q_star_tracking_err_inf(); }),
    mc_rtc::gui::Label("Effective Mass [kg]", [this]() { return effective_mass; }),
    mc_rtc::gui::Label("Effective Mass Derivative [kg/s]", [this]() { return effective_mass_d; }),
    mc_rtc::gui::Label("Projected Momentum [kg.m/s]", [this]() { return projected_momentum_of_hammer_tip; })
  );

  // 6. Retract Phase configuration
  this->gui()->addElement({"Hammering task", "Retract Phase"},
    mc_rtc::gui::Checkbox("Enable Compliant Retract (Zero-K Ramp)",
      [this]() { return enable_retract_compliancy; },
      [this]() { enable_retract_compliancy = !enable_retract_compliancy; }),
    mc_rtc::gui::Checkbox("Use Predicted v+ Joint RefVel (Option A)",
      [this]() { return params_.retract.use_v_plus_ref_vel; },
      [this]() { params_.retract.use_v_plus_ref_vel = !params_.retract.use_v_plus_ref_vel; }),
    mc_rtc::gui::NumberInput("v+ Restitution c_res",
      [this]() { return params_.retract.v_plus_c_res; },
      [this](double v) { params_.retract.v_plus_c_res = std::clamp(v, 0.0, 1.0); }),
    mc_rtc::gui::NumberInput("v+ Joint Damping",
      [this]() { return params_.retract.v_plus_damping; },
      [this](double v) { params_.retract.v_plus_damping = std::max(1.0, v); }),
    mc_rtc::gui::NumberInput("v+ Task Weight",
      [this]() { return params_.retract.v_plus_weight; },
      [this](double v) { params_.retract.v_plus_weight = std::max(1.0, v); }),
    mc_rtc::gui::NumberInput("v+ Decay/Handoff Duration [s]",
      [this]() { return params_.retract.v_plus_duration; },
      [this](double v) { params_.retract.v_plus_duration = std::clamp(v, 0.05, 1.5); }),
    mc_rtc::gui::Label("Last Impact v_n- [m/s]", [this]() { return retract_v_plus_vn_minus; }),
    mc_rtc::gui::Label("Predicted v_n+ [m/s]", [this]() { return retract_v_plus_vn_plus; }),
    mc_rtc::gui::Checkbox("Visualize Retract Target",
      [this]() { return params_.retract.show_target; },
      [this]() {
        params_.retract.show_target = !params_.retract.show_target;
        if(params_.retract.show_target)
        {
          this->gui()->addElement({"Hammering task", "Retract Phase"},
            mc_rtc::gui::Transform("targetpose_transform", [this]() {
              Eigen::Vector3d anchor(params_.trajectory.nail_target_position.x(),
                                     params_.trajectory.nail_target_position.y(),
                                     retract_impact_point.z());
              return sva::PTransformd(strike_orientation(), anchor + params_.retract.retract_offset);
            })
          );
        }
        else
        {
          this->gui()->removeElement({"Hammering task", "Retract Phase"}, "targetpose_transform");
        }
      }),
    mc_rtc::gui::NumberInput("Compliant Ramp Duration [s]",
      [this]() { return params_.retract.compliant_ramp_duration; },
      [this](double v) { params_.retract.compliant_ramp_duration = std::max(0.0, v); }),
    mc_rtc::gui::NumberInput("Initial Viscous Damping",
      [this]() { return params_.retract.initial_damping; },
      [this](double v) { params_.retract.initial_damping = std::max(0.5, v); }),
    mc_rtc::gui::NumberInput("Orientation DimWeight",
      [this]() { return params_.retract.orientation_dim_weight; },
      [this](double v) { params_.retract.orientation_dim_weight = std::clamp(v, 0.0, 1.0); }),
    mc_rtc::gui::NumberInput("Inter-Hit Settle Duration [s]",
      [this]() { return params_.retract.settle_duration; },
      [this](double v) { params_.retract.settle_duration = std::max(0.0, v); }),
    mc_rtc::gui::NumberInput("Timeout [s]",
      [this]() { return params_.retract.timeout; },
      [this](double v) { params_.retract.timeout = std::max(0.0, v); }),
    mc_rtc::gui::ArrayInput("Retract Offset (XYZ) [m]", {"x", "y", "z"},
      [this]() { return params_.retract.retract_offset; },
      [this](const Eigen::Vector3d & v) { params_.retract.retract_offset = v; }),
    mc_rtc::gui::NumberInput("Task Stiffness",
      [this]() { return params_.retract.transform_task_stiffness; },
      [this](double v) { params_.retract.transform_task_stiffness = std::max(0.0, v); }),
    mc_rtc::gui::Label("Target Damping (Auto)",
      [this]() { return 2.0 * std::sqrt(params_.retract.transform_task_stiffness); }),
    mc_rtc::gui::NumberInput("Task Weight",
      [this]() { return params_.retract.transform_task_weight; },
      [this](double v) { params_.retract.transform_task_weight = std::max(0.0, v); }),
    mc_rtc::gui::Label("Active Stiffness", [this]() { return retract_active_stiffness; }),
    mc_rtc::gui::Label("Active Damping", [this]() { return retract_active_damping; })
  );

  this->gui()->addElement({"Debug", "Hammer Geometry"},
    mc_rtc::gui::Checkbox("Visualize Hammer Holder & Head CYS",
      [this]() { return debug_show_hammer_frames_; },
      [this]() {
        debug_show_hammer_frames_ = !debug_show_hammer_frames_;
        if(debug_show_hammer_frames_)
        {
          if(robot().hasBody("Hammer"))
          {
            this->gui()->addElement({"Debug", "Hammer Geometry"},
              mc_rtc::gui::Transform("Hammer Holder CYS",
                [this]() { return realRobot().bodyPosW("Hammer"); }));
          }
          if(robot().hasFrame(params_.hammer_head_frame))
          {
            this->gui()->addElement({"Debug", "Hammer Geometry"},
              mc_rtc::gui::Transform("Hammer Head CYS",
                [this]() { return realRobot().frame(params_.hammer_head_frame).position(); }));
          }
        }
        else
        {
          this->gui()->removeElement({"Debug", "Hammer Geometry"}, "Hammer Holder CYS");
          this->gui()->removeElement({"Debug", "Hammer Geometry"}, "Hammer Head CYS");
        }
      }),
    mc_rtc::gui::ArrayLabel("Holder -> Head (Local Hammer frame) [mm]", {"x", "y", "z"},
      [this]() -> Eigen::Vector3d {
        if(!realRobot().hasBody("Hammer") || !realRobot().hasFrame(params_.hammer_head_frame))
          return Eigen::Vector3d::Zero();
        sva::PTransformd X_W_holder = realRobot().bodyPosW("Hammer");
        sva::PTransformd X_W_head = realRobot().frame(params_.hammer_head_frame).position();
        Eigen::Vector3d d_W = X_W_head.translation() - X_W_holder.translation();
        return (X_W_holder.rotation() * d_W) * 1e3;
      }),
    mc_rtc::gui::Label("Holder -> Head Distance [mm]",
      [this]() {
        if(!realRobot().hasBody("Hammer") || !realRobot().hasFrame(params_.hammer_head_frame)) return 0.0;
        return (realRobot().frame(params_.hammer_head_frame).position().translation()
                - realRobot().bodyPosW("Hammer").translation()).norm() * 1e3;
      })
  );

  // 7. Option C: Low-Bandwidth Outer-Loop Reference Offset
  this->gui()->addElement({"Hammering task", "Outer-Loop Offset (Option C)"},
    mc_rtc::gui::Checkbox("Enable Outer-Loop Offset",
      [this]() { return params_.outer_offset.enable; },
      [this]() {
        params_.outer_offset.enable = !params_.outer_offset.enable;
        if(!params_.outer_offset.enable) reset_outer_loop_offset(false);
      }),
    mc_rtc::gui::Checkbox("XY Only (Zero Z Offset)",
      [this]() { return params_.outer_offset.xy_only; },
      [this]() { params_.outer_offset.xy_only = !params_.outer_offset.xy_only; }),
    mc_rtc::gui::Label("State", [this]() { return outer_offset_active_ ? "ACTIVE (low-BW LPF)" : "FROZEN / IDLE"; }),
    mc_rtc::gui::NumberInput("Kp (on LPF error)",
      [this]() { return params_.outer_offset.kp; },
      [this](double v) { params_.outer_offset.kp = std::clamp(v, 0.0, 1.5); }),
    mc_rtc::gui::NumberInput("Ki (on LPF error) [1/s]",
      [this]() { return params_.outer_offset.ki; },
      [this](double v) { params_.outer_offset.ki = std::clamp(v, 0.0, 5.0); }),
    mc_rtc::gui::NumberInput("LPF Time Constant tau [s]",
      [this]() { return params_.outer_offset.filter_tau; },
      [this](double v) { params_.outer_offset.filter_tau = std::clamp(v, 0.02, 1.0); }),
    mc_rtc::gui::NumberInput("Max Slew Rate [m/s]",
      [this]() { return params_.outer_offset.max_rate; },
      [this](double v) { params_.outer_offset.max_rate = std::clamp(v, 0.005, 0.25); }),
    mc_rtc::gui::NumberInput("Max Offset XY [m]",
      [this]() { return params_.outer_offset.max_offset_xy; },
      [this](double v) { params_.outer_offset.max_offset_xy = std::clamp(v, 0.0, 0.05); }),
    mc_rtc::gui::NumberInput("Max Offset Z [m]",
      [this]() { return params_.outer_offset.max_offset_z; },
      [this](double v) { params_.outer_offset.max_offset_z = std::clamp(v, 0.0, 0.05); }),
    mc_rtc::gui::NumberInput("Pre-Impact Freeze Time [s]",
      [this]() { return params_.outer_offset.pre_impact_freeze_duration; },
      [this](double v) { params_.outer_offset.pre_impact_freeze_duration = std::clamp(v, 0.0, 0.5); }),
    mc_rtc::gui::NumberInput("Pre-Impact Freeze Height [m]",
      [this]() { return params_.outer_offset.pre_impact_freeze_height; },
      [this](double v) { params_.outer_offset.pre_impact_freeze_height = std::clamp(v, 0.0, 0.2); }),
    mc_rtc::gui::ArrayLabel("Filtered Error e_filt [mm]", {"x", "y", "z"},
      [this]() -> Eigen::Vector3d { return outer_offset_e_filt_ * 1e3; }),
    mc_rtc::gui::ArrayLabel("Integral Offset [mm]", {"x", "y", "z"},
      [this]() -> Eigen::Vector3d { return outer_offset_integral_ * 1e3; }),
    mc_rtc::gui::ArrayLabel("Applied Offset [mm]", {"x", "y", "z"},
      [this]() -> Eigen::Vector3d { return outer_offset_ * 1e3; })
  );

  this->gui()->addElement({"Force Sensors"},
    mc_rtc::gui::ArrayLabel("LH Raw Force [N]", {"fx", "fy", "fz"}, [this]() { return lh_wrench_raw_.force(); }),
    mc_rtc::gui::Label("LH Raw Force Norm [N]", [this]() { return lh_wrench_raw_.force().norm(); }),
    mc_rtc::gui::ArrayLabel("LH External Force [N]", {"fx", "fy", "fz"}, [this]() { return lh_wrench_comp_.force(); }),
    mc_rtc::gui::ArrayLabel("LH External Couple [Nm]", {"cx", "cy", "cz"}, [this]() { return lh_wrench_comp_.couple(); }),
    mc_rtc::gui::Label("LH External Force Norm [N]", [this]() { return lh_wrench_comp_.force().norm(); }),
    mc_rtc::gui::Label("LH Inertial Force Norm [N]", [this]() { return lh_inertial_wrench_.force().norm(); }),
    mc_rtc::gui::Checkbox("Enable LH Inertia Compensation",
      [this]() { return lh_inertia_comp_enabled_; },
      [this]() { lh_inertia_comp_enabled_ = !lh_inertia_comp_enabled_; }),
    mc_rtc::gui::Button("Tare LeftHand Force Sensor", [this]() { tare_lh_force_sensor(); }),
    mc_rtc::gui::Button("Reset LH Tare Offset", [this]() {
      lh_tare_offset_ = sva::ForceVecd::Zero();
      mc_rtc::log::info("[GUI] Reset LeftHandForceSensor tare offset to zero.");
    }),
    mc_rtc::gui::ArrayLabel("Nail/Bertec Force [N]", {"fx", "fy", "fz"}, [this]() { return bertec_wrench_.force(); }),
    mc_rtc::gui::ArrayLabel("Nail/Bertec Couple [Nm]", {"cx", "cy", "cz"}, [this]() { return bertec_wrench_.couple(); }),
    mc_rtc::gui::Label("Nail/Bertec Force Norm [N]", [this]() { return bertec_wrench_.force().norm(); }),
    mc_rtc::gui::Force("LH Compensated Force Visual",
      [this]() { return lh_wrench_comp_; },
      [this]() { return robot().frame(params_.hammer_head_frame).position(); })
  );

  this->gui()->addElement({"Alignment"},
    mc_rtc::gui::Label("Tap Index", [this]() { return alignment_tap_index_; }),
    mc_rtc::gui::Label("Contact Source", [this]() { return last_alignment_est_.contact_source; }),
    mc_rtc::gui::ArrayLabel("Est Error XY [m]", {"x", "y"},
      [this]() { return last_alignment_est_.estimated_error_xy_world; }),
    mc_rtc::gui::ArrayLabel("Head Moment Impulse [Nm*s]", {"mx", "my", "mz"},
      [this]() { return last_alignment_est_.J_m_head; }),
    mc_rtc::gui::Label("Tangential Force Ratio", [this]() { return last_alignment_est_.tangential_force_ratio; }),
    mc_rtc::gui::Label("Converged", [this]() { return last_alignment_update_.converged ? "YES" : "NO"; }),
    mc_rtc::gui::NumberInput("Learning Rate XY",
      [this]() { return params_.alignment.learning_rate_xy; },
      [this](double v) { params_.alignment.learning_rate_xy = std::clamp(v, 0.05, 1.0); }),
    mc_rtc::gui::NumberInput("Max Impact Lateral Vel [m/s]",
      [this]() { return params_.alignment.max_impact_lateral_vel; },
      [this](double v) { params_.alignment.max_impact_lateral_vel = std::clamp(v, 0.005, 0.50); }),
    mc_rtc::gui::ComboInput("Sensor Mode",
      std::vector<std::string>{"fused", "lh_only", "nail_only"},
      [this]() { return params_.alignment.sensor_mode; },
      [this](const std::string & m) { params_.alignment.sensor_mode = m; }),
    mc_rtc::gui::Button("Reset Alignment", [this]() {
      reset_alignment_state();
      mc_rtc::log::info("[GUI] Alignment estimator state reset.");
    })
  );

  this->gui()->addElement({"Plots"},
    mc_rtc::gui::ComboInput("Joint Selection",
      mass_maximization_active_joints,
      [this]() { return selected_plot_joint_; },
      [this](const std::string & j) { selected_plot_joint_ = j; }),
    mc_rtc::gui::ComboInput("Plot Mode",
      plot_modes_,
      [this]() { return selected_plot_mode_; },
      [this](const std::string & m) { selected_plot_mode_ = m; })
  );

  this->gui()->addPlot("Impulsive Torque Monitor",
    mc_rtc::gui::plot::X("t [s]", [this]() { return total_time_elapsed; }),
    mc_rtc::gui::plot::AxisConfiguration{"Torque [N.m] / Deriv [N.m/s]"},
    mc_rtc::gui::plot::Y("Upper Limit", [this, get_plot_upper]() { return get_plot_upper(this->get_dof(selected_plot_joint_)); }, Color::Red, Style::Dotted),
    mc_rtc::gui::plot::Y("Predicted Impulsive Torque", [this, get_plot_out]() { return get_plot_out(this->get_dof(selected_plot_joint_)); }, Color::Blue, Style::Solid),
    mc_rtc::gui::plot::Y("Lower Limit", [this, get_plot_lower]() { return get_plot_lower(this->get_dof(selected_plot_joint_)); }, Color::Red, Style::Dotted)
  );

  this->gui()->addPlot("Effective Mass Monitor",
    mc_rtc::gui::plot::X("t [s]", [this]() { return total_time_elapsed; }),
    mc_rtc::gui::plot::AxisConfiguration{"Effective Mass [kg]"},
    mc_rtc::gui::plot::Y("Effective Mass", [this]() { return effective_mass; }, Color::Blue, Style::Solid),
    mc_rtc::gui::plot::Y("Projected Momentum", [this]() { return projected_momentum_of_hammer_tip; }, Color::Green, Style::Solid)
  );
}

void HammeringTask_Torque::set_mobility_ellipsoid_visible(bool visible)
{
  if(visible == debug_show_mobility_ellipsoid_)
  {
    return;
  }
  debug_show_mobility_ellipsoid_ = visible;

  const std::vector<std::string> cat = {"Hammering task", "Debug", "Mobility Ellipsoid"};
  if(!visible)
  {
    this->gui()->removeElement(cat, "Mobility Ellipsoid");
    this->gui()->removeElement(cat, "Nail Normal (n)");
    this->gui()->removeElement(cat, "Predicted Recoil (Lambda^-1 n)");
    this->gui()->removeElement(cat, "Principal Axis 1");
    this->gui()->removeElement(cat, "Principal Axis 2");
    this->gui()->removeElement(cat, "Principal Axis 3");
    return;
  }

  // Latest metrics are already maintained asynchronously by mobility_worker_
  if(mobility_worker_)
  {
    mobility_metrics_ = mobility_worker_->latestOutput().current_metrics;
  }

  auto make_thin_arrow = [](const mc_rtc::gui::Color & col) {
    mc_rtc::gui::ArrowConfig cfg(col);
    cfg.shaft_diam = 0.0025;
    cfg.head_diam = 0.005;
    cfg.head_len = 0.008;
    return cfg;
  };

  mc_rtc::gui::ArrowConfig normal_cfg(mc_rtc::gui::Color(0.1, 0.4, 1.0));
  normal_cfg.shaft_diam = 0.005;
  normal_cfg.head_diam = 0.012;
  normal_cfg.head_len = 0.018;

  mc_rtc::gui::ArrowConfig recoil_cfg(mc_rtc::gui::Color(1.0, 0.35, 0.05));
  recoil_cfg.shaft_diam = 0.005;
  recoil_cfg.head_diam = 0.012;
  recoil_cfg.head_len = 0.018;

  const auto axis0_cfg = make_thin_arrow(mc_rtc::gui::Color(0.95, 0.25, 0.25));
  const auto axis1_cfg = make_thin_arrow(mc_rtc::gui::Color(0.25, 0.90, 0.30));
  const auto axis2_cfg = make_thin_arrow(mc_rtc::gui::Color(0.25, 0.85, 0.95));

  // Effective visual scale: clamp max displayed semi-axis radius so high anisotropy never obscures the scene
  auto effective_vis_scale = [this]() -> double {
    const double lambda_max = std::max(1e-6, mobility_metrics_.eigenvalues.maxCoeff());
    return std::min(params_.mobility.ellipsoid_scale, params_.mobility.ellipsoid_max_radius / lambda_max);
  };

  this->gui()->addElement(cat,
    // mc_rtc_rviz_panel maps Ellipsoid size directly to Marker::SPHERE scale (diameters),
    // so pass 2 * s_eff * lambdas so the recoil & principal axis arrows sit cleanly on the ellipsoid surface.
    mc_rtc::gui::Ellipsoid("Mobility Ellipsoid",
      [this, effective_vis_scale]() -> Eigen::Vector3d {
        return 2.0 * effective_vis_scale() * mobility_metrics_.eigenvalues.cwiseMax(1e-4);
      },
      [this]() -> sva::PTransformd {
        const Eigen::Vector3d p = this->robot().frame(params_.hammer_head_frame).position().translation();
        return sva::PTransformd(mobility_metrics_.eigenvectors.transpose(), p);
      },
      [this]() -> mc_rtc::gui::Color {
        if(mobility_metrics_.recoil_angle_deg < 15.0)
        {
          return mc_rtc::gui::Color(0.15, 0.85, 0.25, 0.45);
        }
        if(mobility_metrics_.recoil_angle_deg <= 25.0)
        {
          return mc_rtc::gui::Color(1.0, 0.55, 0.05, 0.45);
        }
        return mc_rtc::gui::Color(0.95, 0.15, 0.15, 0.45);
      }),
    mc_rtc::gui::Arrow("Nail Normal (n)", normal_cfg,
      [this]() -> Eigen::Vector3d {
        return this->robot().frame(params_.hammer_head_frame).position().translation();
      },
      [this]() -> Eigen::Vector3d {
        const Eigen::Vector3d p = this->robot().frame(params_.hammer_head_frame).position().translation();
        const Eigen::Vector3d n = (nail_normal_vector_world_frame.norm() > 1e-9)
                                      ? nail_normal_vector_world_frame.normalized()
                                      : Eigen::Vector3d::UnitZ();
        return p + 0.12 * n;
      }),
    mc_rtc::gui::Arrow("Predicted Recoil (Lambda^-1 n)", recoil_cfg,
      [this]() -> Eigen::Vector3d {
        return this->robot().frame(params_.hammer_head_frame).position().translation();
      },
      [this, effective_vis_scale]() -> Eigen::Vector3d {
        const Eigen::Vector3d p = this->robot().frame(params_.hammer_head_frame).position().translation();
        return p + effective_vis_scale() * mobility_metrics_.recoil_dir;
      }),
    mc_rtc::gui::Arrow("Principal Axis 1", axis0_cfg,
      [this, effective_vis_scale]() -> Eigen::Vector3d {
        const Eigen::Vector3d p = this->robot().frame(params_.hammer_head_frame).position().translation();
        const Eigen::Vector3d d = effective_vis_scale() * mobility_metrics_.eigenvalues(0) * mobility_metrics_.eigenvectors.col(0);
        return p - d;
      },
      [this, effective_vis_scale]() -> Eigen::Vector3d {
        const Eigen::Vector3d p = this->robot().frame(params_.hammer_head_frame).position().translation();
        const Eigen::Vector3d d = effective_vis_scale() * mobility_metrics_.eigenvalues(0) * mobility_metrics_.eigenvectors.col(0);
        return p + d;
      }),
    mc_rtc::gui::Arrow("Principal Axis 2", axis1_cfg,
      [this, effective_vis_scale]() -> Eigen::Vector3d {
        const Eigen::Vector3d p = this->robot().frame(params_.hammer_head_frame).position().translation();
        const Eigen::Vector3d d = effective_vis_scale() * mobility_metrics_.eigenvalues(1) * mobility_metrics_.eigenvectors.col(1);
        return p - d;
      },
      [this, effective_vis_scale]() -> Eigen::Vector3d {
        const Eigen::Vector3d p = this->robot().frame(params_.hammer_head_frame).position().translation();
        const Eigen::Vector3d d = effective_vis_scale() * mobility_metrics_.eigenvalues(1) * mobility_metrics_.eigenvectors.col(1);
        return p + d;
      }),
    mc_rtc::gui::Arrow("Principal Axis 3", axis2_cfg,
      [this, effective_vis_scale]() -> Eigen::Vector3d {
        const Eigen::Vector3d p = this->robot().frame(params_.hammer_head_frame).position().translation();
        const Eigen::Vector3d d = effective_vis_scale() * mobility_metrics_.eigenvalues(2) * mobility_metrics_.eigenvectors.col(2);
        return p - d;
      },
      [this, effective_vis_scale]() -> Eigen::Vector3d {
        const Eigen::Vector3d p = this->robot().frame(params_.hammer_head_frame).position().translation();
        const Eigen::Vector3d d = effective_vis_scale() * mobility_metrics_.eigenvalues(2) * mobility_metrics_.eigenvectors.col(2);
        return p + d;
      })
  );
}

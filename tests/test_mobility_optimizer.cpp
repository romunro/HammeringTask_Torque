#include "../src/mobility/MobilityOptimizerWorker.h"
#include <mc_rbdyn/RobotLoader.h>
#include <mc_rbdyn/Robots.h>
#include <RBDyn/FK.h>
#include <iostream>
#include <iomanip>
#include <cassert>
#include <chrono>
#include <cmath>
#include <thread>

int main(int argc, char ** argv)
{
  std::cout << "======================================================================" << std::endl;
  std::cout << "         TEST: MOBILITY ELLIPSOID ALIGNMENT v2 WORKER & SOLVER        " << std::endl;
  std::cout << "======================================================================" << std::endl;

  std::string robot_name = "HRP5P_hammer";
  if(argc > 1)
  {
    robot_name = argv[1];
  }

  mc_rbdyn::RobotModulePtr rm = nullptr;
  try
  {
    rm = mc_rbdyn::RobotLoader::get_robot_module(robot_name);
  }
  catch(const std::exception &)
  {
    rm = mc_rbdyn::RobotLoader::get_robot_module("hrp5_p");
  }
  assert(rm != nullptr && "Failed to load robot module!");
  auto robots = mc_rbdyn::loadRobot(*rm);
  auto & robot = robots->robot();

  const std::string hammer_frame =
      robot.hasFrame("Hammer_head") ? "Hammer_head" : robot.mb().body(robot.mb().nrBodies() - 1).name();
  const Eigen::Vector3d face_normal_local(1.0, 0.0, 0.0);
  const Eigen::Vector3d nail_normal(0.0, 0.0, 1.0);
  const std::vector<std::string> left_arm = {
      "LSC", "LSP", "LSR", "LSY", "LEP", "LWRY", "LWRR", "LWRP", "LHDY"};

  MobilityOptParams params;
  params.w_m = 1.0;
  params.w_a = 10.0;
  params.w_lim = 0.5;
  params.lim_barrier_power = 3;
  params.wrist_margin_deg = 25.0;
  params.arm_margin_deg = 15.0;
  params.update_rate_hz = 25.0;

  // -------------------------------------------------------------------------
  // Test 1: J_v2 objective & deadzone barrier properties (synchronous)
  // -------------------------------------------------------------------------
  {
    MobilityOptimizerWorker worker(robot, hammer_frame, face_normal_local, left_arm, params, /*start_thread=*/false);
    const auto m0 = worker.evaluateMetricsSync(robot.mbc().q, nail_normal, params);
    std::cout << "[Test 1] Initial metrics: m_eff=" << m0.m_eff
              << " kg, recoil_angle=" << m0.recoil_angle_deg
              << " deg, min_wrist_margin=" << m0.min_wrist_margin_deg
              << " deg, j_lim=" << m0.j_lim
              << ", J_v2=" << m0.objective << std::endl;
    assert(m0.m_eff > 0.0);
    assert(std::isfinite(m0.objective));

    // Verify deadzone barrier is strictly 0 when all active joints are at their midpoints
    auto q_mid = robot.mbc().q;
    for(const auto & jn : left_arm)
    {
      if(!robot.hasJoint(jn)) continue;
      const unsigned int jIdx = robot.jointIndexByName(jn);
      if(q_mid[jIdx].size() == 1)
      {
        q_mid[jIdx][0] = 0.5 * (robot.ql()[jIdx][0] + robot.qu()[jIdx][0]);
      }
    }
    const auto m_mid = worker.evaluateMetricsSync(q_mid, nail_normal, params);
    std::cout << "[Test 1] Midpoint j_lim=" << m_mid.j_lim
              << ", min_wrist_margin=" << m_mid.min_wrist_margin_deg << " deg" << std::endl;
    assert(std::abs(m_mid.j_lim) < 1e-12 && "Deadzone barrier must be strictly 0 well inside margins!");

    // Verify deadzone barrier ramps steeply when LWRP approaches its upper limit (1 deg margin)
    auto q_near_lim = q_mid;
    if(robot.hasJoint("LWRP"))
    {
      const unsigned int jIdx = robot.jointIndexByName("LWRP");
      q_near_lim[jIdx][0] = robot.qu()[jIdx][0] - (1.0 * M_PI / 180.0);
      const auto m_lim = worker.evaluateMetricsSync(q_near_lim, nail_normal, params);
      std::cout << "[Test 1] Near-limit LWRP (1 deg margin): j_lim=" << m_lim.j_lim
                << ", min_wrist_margin=" << m_lim.min_wrist_margin_deg << " deg" << std::endl;
      assert(m_lim.j_lim > 0.5 && "Deadzone barrier must ramp steeply near wrist limit!");
      assert(m_lim.min_wrist_margin_deg < 2.0);
    }
  }

  // -------------------------------------------------------------------------
  // Test 2: Full 3D impact-pose optimization q*_impact (synchronous)
  // -------------------------------------------------------------------------
  {
    MobilityOptimizerWorker worker(robot, hammer_frame, face_normal_local, left_arm, params, /*start_thread=*/false);
    // Use a reachable low nail target in front-left of HRP-5P
    const Eigen::Vector3d cur_p = robot.frame(hammer_frame).position().translation();
    const Eigen::Vector3d nail_target(cur_p.x() + 0.05, cur_p.y(), std::min(cur_p.z() - 0.05, 0.95));

    // Pure IK baseline (0 optimization iterations) vs v2 nullspace optimization (40 iterations)
    const auto ik_only = worker.solveImpactPoseSync(robot.mbc().q, nail_target, nail_normal, params, 0);
    const auto opt_res = worker.solveImpactPoseSync(robot.mbc().q, nail_target, nail_normal, params, 40);

    std::cout << "[Test 2] Target nail: [" << nail_target.transpose() << "]" << std::endl;
    std::cout << "[Test 2] IK-only: pos_err=" << ik_only.impact_pos_err * 1000.0
              << " mm, ori_err=" << ik_only.impact_ori_err_deg
              << " deg, m_eff=" << ik_only.star_metrics.m_eff
              << " kg, recoil=" << ik_only.star_metrics.recoil_angle_deg
              << " deg, min_wrist_margin=" << ik_only.star_metrics.min_wrist_margin_deg
              << " deg, J_v2=" << ik_only.star_metrics.objective << std::endl;
    std::cout << "[Test 2] Opt-v2 : pos_err=" << opt_res.impact_pos_err * 1000.0
              << " mm, ori_err=" << opt_res.impact_ori_err_deg
              << " deg, m_eff=" << opt_res.star_metrics.m_eff
              << " kg, recoil=" << opt_res.star_metrics.recoil_angle_deg
              << " deg, min_wrist_margin=" << opt_res.star_metrics.min_wrist_margin_deg
              << " deg, J_v2=" << opt_res.star_metrics.objective
              << ", solve_ms=" << opt_res.solve_time_ms << std::endl;

    assert(opt_res.has_q_star && "q*_impact should converge to reachable nail target!");
    assert(opt_res.impact_pos_err < 0.005 && "Impact position error should be < 5 mm!");
    assert(opt_res.impact_ori_err_deg < 1.0 && "Impact face flatness error should be < 1 deg!");
    assert(opt_res.star_metrics.objective <= ik_only.star_metrics.objective + 1e-6 &&
           "v2 optimization must not worsen J_v2!");
  }

  // -------------------------------------------------------------------------
  // Test 3: Dedicated worker thread RT non-blocking latency (< 0.5 ms on RT)
  // -------------------------------------------------------------------------
  {
    MobilityOptimizerWorker worker(robot, hammer_frame, face_normal_local, left_arm, params, /*start_thread=*/true);
    const Eigen::Vector3d cur_p = robot.frame(hammer_frame).position().translation();
    const Eigen::Vector3d nail_target(cur_p.x() + 0.05, cur_p.y(), std::min(cur_p.z() - 0.05, 0.95));

    double max_rt_us = 0.0;
    for(int tick = 0; tick < 60; ++tick)
    {
      const auto t0 = std::chrono::steady_clock::now();
      const auto & out = worker.latestOutput();
      (void)out.current_metrics.m_eff;
      worker.submitInput(robot.mbc().q, nail_target, nail_normal, params, /*optimize=*/true, /*grad=*/true);
      const auto t1 = std::chrono::steady_clock::now();
      const double us = std::chrono::duration<double, std::micro>(t1 - t0).count();
      if(us > max_rt_us) max_rt_us = us;
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    const auto & final_out = worker.latestOutput();
    std::cout << "[Test 3] Async worker: seq=" << final_out.seq
              << ", has_q_star=" << final_out.has_q_star
              << ", worker_solve_ms=" << final_out.solve_time_ms
              << ", max_RT_submit_read_us=" << max_rt_us << " us" << std::endl;
    assert(final_out.seq >= 2 && "Worker thread must publish asynchronous updates!");
    assert(final_out.has_q_star && "Worker thread must converge q*_impact!");
    assert(max_rt_us < 2000.0 && "RT submit+read must be non-blocking (< 2 ms worst-case)!");
  }

  // -------------------------------------------------------------------------
  // Test 4: Diagnostic sweep at [0.60, 0.40, 0.90] (scale-invariant + w_reg + torso)
  // -------------------------------------------------------------------------
  {
    const Eigen::Vector3d sim_nail(0.600, 0.400, 0.900);
    std::cout << "\n[Test 4] Diagnostic sweep at nail = [" << sim_nail.transpose() << "]" << std::endl;
    struct SweepCase
    {
      const char * label;
      double w_m;
      double w_a;
      double w_lim;
      double w_reg;
      double wrist_margin;
      bool torso;
      int iters;
    };
    const std::vector<SweepCase> cases = {
        {"IK-only (arm)", 0.0, 0.0, 0.0, 0.0, 25.0, false, 0},
        {"Pure align (w_m=0,w_a=10,reg=0,arm)", 0.0, 10.0, 0.5, 0.0, 25.0, false, 120},
        {"Align+reg (w_m=0,w_a=10,reg=0.05,arm)", 0.0, 10.0, 0.5, 0.05, 25.0, false, 120},
        {"Align+reg (w_m=0,w_a=10,reg=0.20,arm)", 0.0, 10.0, 0.5, 0.20, 25.0, false, 120},
        {"Align+mass+reg (w_m=0.2,w_a=10,reg=0.10,arm)", 0.2, 10.0, 0.5, 0.10, 25.0, false, 120},
        {"Align+mass+reg (w_m=1.0,w_a=10,reg=0.10,arm)", 1.0, 10.0, 0.5, 0.10, 25.0, false, 120},
        {"Align+lowLim (w_m=0,w_a=10,reg=0.05,wm=15,arm)", 0.0, 10.0, 0.5, 0.05, 15.0, false, 120},
        {"Pure align (w_m=0,w_a=10,reg=0,torso)", 0.0, 10.0, 0.5, 0.0, 25.0, true, 120},
        {"Align+reg (w_m=0,w_a=10,reg=0.05,torso)", 0.0, 10.0, 0.5, 0.05, 25.0, true, 120},
        {"Align+reg (w_m=0,w_a=10,reg=0.20,torso)", 0.0, 10.0, 0.5, 0.20, 25.0, true, 120},
        {"Align+mass+reg (w_m=0.2,w_a=10,reg=0.10,torso)", 0.2, 10.0, 0.5, 0.10, 25.0, true, 120},
        {"Kinematic floor (w_m=0,w_a=10,lim=0,reg=0,arm)", 0.0, 10.0, 0.0, 0.0, 25.0, false, 150},
        {"Kinematic floor (w_m=0,w_a=10,lim=0,reg=0,torso)", 0.0, 10.0, 0.0, 0.0, 25.0, true, 150},
    };
    for(const auto & sc : cases)
    {
      MobilityOptParams p = params;
      p.w_m = sc.w_m;
      p.w_a = sc.w_a;
      p.w_lim = sc.w_lim;
      p.w_reg = sc.w_reg;
      p.wrist_margin_deg = sc.wrist_margin;
      p.include_torso_joints = sc.torso;
      MobilityOptimizerWorker w(robot, hammer_frame, face_normal_local, left_arm, p, /*start_thread=*/false);
      const auto res = w.solveImpactPoseSync(robot.mbc().q, sim_nail, nail_normal, p, sc.iters);
      double max_dq_deg = 0.0;
      const auto aj = w.activeJoints(p);
      for(const auto & jn : aj)
      {
        const unsigned int jIdx = robot.jointIndexByName(jn);
        const double dq = std::abs(res.q_star_impact[jIdx][0] - robot.mbc().q[jIdx][0]) * 180.0 / M_PI;
        if(dq > max_dq_deg) max_dq_deg = dq;
      }
      auto qdeg = [&](const char * jn) {
        return res.q_star_impact[robot.jointIndexByName(jn)][0] * 180.0 / M_PI;
      };
      std::cout << std::fixed << std::setprecision(2)
                << "  " << std::left << std::setw(46) << sc.label << std::right
                << " | pos=" << std::setw(4) << res.impact_pos_err * 1000.0 << "mm"
                << " | m_eff=" << std::setw(4) << res.star_metrics.m_eff << "kg"
                << " | rec=" << std::setw(5) << res.star_metrics.recoil_angle_deg << "d"
                << " | wm=" << std::setw(5) << res.star_metrics.min_wrist_margin_deg << "d"
                << " | max_dq=" << std::setw(5) << max_dq_deg << "d"
                << " | LSY=" << std::setw(5) << std::setprecision(0) << qdeg("LSY")
                << " LWRY=" << std::setw(5) << qdeg("LWRY")
                << " LHDY=" << std::setw(5) << qdeg("LHDY") << std::endl;
    }
  }

  std::cout << "ALL MOBILITY OPTIMIZER v2 TESTS PASSED!" << std::endl;
  return 0;
}

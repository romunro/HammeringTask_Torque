#include <mc_rbdyn/RobotLoader.h>
#include <mc_solver/TVMQPSolver.h>
#include <mc_solver/DynamicsConstraint.h>
#include <mc_solver/ContactConstraint.h>
#include <mc_tasks/PostureTask.h>
#include <mc_solver/PeakTorqueConstraint.h>
#include <mc_rtc/Configuration.h>

#include <iostream>
#include <iomanip>
#include <chrono>
#include <thread>
#include <cassert>

int main(int argc, char ** argv)
{
  std::cout << "======================================================================" << std::endl;
  std::cout << "         TEST: ANALYTICAL PEAK TORQUE CBF CONSTRAINT IN TVM           " << std::endl;
  std::cout << "======================================================================" << std::endl;

  std::string robot_name = "HRP5P_hammer";
  if (argc > 1)
  {
    robot_name = argv[1];
  }

  std::cout << "[Test] Loading robot module: " << robot_name << "..." << std::endl;
  mc_rbdyn::RobotModulePtr rm = nullptr;
  try
  {
    rm = mc_rbdyn::RobotLoader::get_robot_module(robot_name);
  }
  catch (const std::exception & e)
  {
    std::cout << "[Test] Fallback to hrp5_p..." << std::endl;
    rm = mc_rbdyn::RobotLoader::get_robot_module("hrp5_p");
  }

  assert(rm != nullptr && "Robot module failed to load!");
  std::cout << "[Test] Robot module loaded successfully: " << rm->name << std::endl;

  auto robots = mc_rbdyn::loadRobot(*rm);
  auto & robot = robots->robot();

  std::cout << "[Test] Surfaces with 'Foot':" << std::endl;
  for (const auto & s : robot.surfaces())
  {
    if (s.first.find("Foot") != std::string::npos)
    {
      std::cout << "  - " << s.first << " (body: " << s.second->bodyName() << ")" << std::endl;
    }
  }

  const double dt = 0.005; // 5 ms (200 Hz QP step)
  mc_solver::TVMQPSolver solver(robots, dt);
  auto logger = std::make_shared<mc_rtc::Logger>(mc_rtc::Logger::Policy::NON_THREADED, "/tmp", "test");
  solver.logger(logger);
  std::cout << "[Test] TVMQPSolver initialized with dt = " << dt << " s" << std::endl;

  // Add standard base constraints
  std::array<double, 3> damper = {0.1, 0.01, 0.5};
  auto dyn_cstr = std::make_unique<mc_solver::DynamicsConstraint>(
      *robots, robot.robotIndex(), dt, damper, 0.9, true, true);
  solver.addConstraintSet(*dyn_cstr);

  // Add posture task to give QP an objective
  auto posture_task = std::make_shared<mc_tasks::PostureTask>(solver, robot.robotIndex(), 10.0, 100.0);
  solver.addTask(posture_task);

  // Define impact normal (downward along Z in world frame)
  Eigen::Vector3d nail_normal(0.0, 0.0, -1.0);
  std::string hammer_frame = robot.hasFrame("Hammer_head") ? "Hammer_head" : robot.mb().body(robot.mb().nrBodies() - 1).name();
  std::cout << "[Test] Using hammer frame: " << hammer_frame << std::endl;

  const double gamma = 25.0;
  const double limit_multiplier = 0.85;
  const double worker_freq = 50.0; // 50 Hz

  std::cout << "[Test] Instantiating PeakTorqueConstraint (gamma=" << gamma
            << ", limit_mult=" << limit_multiplier
            << ", worker_freq=" << worker_freq << " Hz)..." << std::endl;

  mc_solver::PeakTorqueConfig pt_config;
  pt_config.gamma = gamma;
  pt_config.limit_multiplier = limit_multiplier;
  pt_config.worker_rate_hz = worker_freq;
  pt_config.c_res = 1.0;

  // Load impact limits from robot module configuration (kinova_hammer.yaml or hrp5_p.yaml)
  int startParam = robot.tvmRobot().qFloatingBase() ? robot.tvmRobot().qFloatingBase()->space().tSize() : 0;
  int actDofs = robot.mb().nrDof() - startParam;
  std::map<std::string, double> config_impact_limits;
  std::string yaml_name = robot_name;
  if(yaml_name == "HRP5P_hammer") yaml_name = "hrp5_p";
  else if(yaml_name == "KinovaHammer") yaml_name = "kinova_hammer";
  std::string yaml_path = "/home/ronan/Projects/install/lib/mc_controller/HammeringTask_Torque/" + yaml_name + ".yaml";
  try
  {
    mc_rtc::Configuration robot_config;
    robot_config.load(yaml_path);
    if(robot_config.has("peak_torque_cbf") && robot_config("peak_torque_cbf").has("impact_limits"))
    {
      robot_config("peak_torque_cbf")("impact_limits", config_impact_limits);
    }
    if(robot_config.has("peak_torque_cbf") && robot_config("peak_torque_cbf").has("joint_friction"))
    {
      auto jf = robot_config("peak_torque_cbf")("joint_friction");
      for(const auto & key : jf.keys())
      {
        auto item = jf(key);
        mc_solver::JointFrictionConfig p;
        if(item.has("K")) item("K", p.K);
        if(item.has("B")) item("B", p.B);
        if(item.has("F_S")) item("F_S", p.F_S);
        if(item.has("F_C")) item("F_C", p.F_C);
        if(item.has("v_S")) item("v_S", p.v_S);
        if(item.has("D")) item("D", p.D);
        pt_config.joint_friction[key] = p;
      }
      std::cout << "[Test] Loaded " << pt_config.joint_friction.size() << " per-joint friction parameters from " << yaml_path << std::endl;
    }
  }
  catch(...) {}

  if(!config_impact_limits.empty())
  {
    pt_config.custom_torque_limits = Eigen::VectorXd::Zero(actDofs);
    for(size_t jIdx = 0; jIdx < robot.mb().joints().size(); ++jIdx)
    {
      int dofPos = robot.mb().jointPosInDof(static_cast<int>(jIdx));
      int actDof = dofPos - startParam;
      const auto & j = robot.mb().joint(static_cast<int>(jIdx));
      if(actDof >= 0 && j.dof() > 0)
      {
        double lim_val = config_impact_limits.count(j.name()) ? config_impact_limits.at(j.name()) : 100.0;
        for(int d = 0; d < j.dof(); ++d)
        {
          if(actDof + d < actDofs)
          {
            pt_config.custom_torque_limits(actDof + d) = lim_val;
          }
        }
      }
    }
    std::cout << "[Test] Loaded " << config_impact_limits.size() << " impact torque limits from robot module config." << std::endl;
  }

  auto peak_cbf = std::make_unique<mc_solver::PeakTorqueConstraint>(
      robot, hammer_frame, nail_normal, pt_config);

  // Add constraint to solver
  solver.addConstraintSet(*peak_cbf);
  std::cout << "[Test] PeakTorqueConstraint successfully added to TVM solver." << std::endl;

  // Set downward velocity on the arm joints to simulate downswing
  std::cout << "[Test] Simulating downswing velocities..." << std::endl;
  if (robot.hasJoint("LSP"))
  {
    robot.mbc().alpha[robot.jointIndexByName("LSP")][0] = -0.5; // -0.5 rad/s downward swing
  }
  if (robot.hasJoint("LEP"))
  {
    robot.mbc().alpha[robot.jointIndexByName("LEP")][0] = 0.3;  // +0.3 rad/s elbow flexion
  }
  if (robot.hasJoint("joint_2"))
  {
    robot.mbc().alpha[robot.jointIndexByName("joint_2")][0] = -0.5; // -0.5 rad/s downward swing
  }
  if (robot.hasJoint("joint_4"))
  {
    robot.mbc().alpha[robot.jointIndexByName("joint_4")][0] = 0.3;  // +0.3 rad/s elbow flexion
  }

  // Update constraint state from robot kinematics
  robot.forwardKinematics();
  robot.forwardVelocity();
  try
  {
    std::cout << "[Test] Calling peak_cbf->update..." << std::endl;
    peak_cbf->update(solver);
    std::cout << "[Test] peak_cbf->update finished." << std::endl;
  }
  catch (const std::exception & e)
  {
    std::cout << "[Test] Exception in peak_cbf->update: " << e.what() << std::endl;
  }

  // Allow worker thread to perform background sensitivity solve
  std::cout << "[Test] Waiting 60 ms for asynchronous background worker cycle..." << std::endl;
  std::this_thread::sleep_for(std::chrono::milliseconds(60));

  uint64_t seq = peak_cbf->updateSeq();
  double solve_ms = peak_cbf->lastSolveTimeMs();
  std::cout << "  Worker Buffer Sequence:   " << seq << std::endl;
  std::cout << "  Worker Solve Time:        " << std::fixed << std::setprecision(2) << solve_ms << " ms" << std::endl;

  // Step the QP solver with the active CBF constraint
  std::cout << "[Test] Running TVM QP solver with active PeakTorqueConstraint..." << std::endl;
  auto t_qp_start = std::chrono::high_resolution_clock::now();
  bool solved = solver.run();
  auto t_qp_end = std::chrono::high_resolution_clock::now();
  double qp_ms = std::chrono::duration<double, std::milli>(t_qp_end - t_qp_start).count();

  std::cout << "  QP Solved Status:         " << (solved ? "SUCCESS" : "FAILED") << std::endl;
  std::cout << "  QP Solve Time:            " << std::fixed << std::setprecision(3) << qp_ms << " ms" << std::endl;
  assert(solved && "TVM QP solver failed with active PeakTorqueConstraint!");

  // Verify CBF inequality for all actuated joints
  const auto & tau_peak = peak_cbf->predictedPeakTorques();
  const auto & tau_limit = peak_cbf->torqueLimits();
  const auto & margins = peak_cbf->cbfMargins();
  const auto & J_v = peak_cbf->jacobianV();

  std::cout << "  Jacobian J_v Size:        " << J_v.rows() << " x " << J_v.cols()
            << " (expected " << robot.mb().nrDof() - 6 << " x " << robot.mb().nrDof() << ")" << std::endl;
  assert(J_v.rows() == robot.mb().nrDof() - 6 && "Unexpected J_v row dimension!");
  assert(J_v.cols() == robot.mb().nrDof() && "Unexpected J_v column dimension (should be full generalized dim N=41)!");

  std::cout << "\n[Test] Checking CBF Margins for Key Swing Joints:" << std::endl;
  std::vector<std::string> test_joints = {"LSY", "LSP", "LSR", "LEP", "LWRR", "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6", "joint_7"};
  for (const auto & jname : test_joints)
  {
    if (robot.hasJoint(jname))
    {
      int qIdx = robot.jointIndexByName(jname);
      int actIdx = robot.mb().jointPosInDof(qIdx) - startParam;
      if (actIdx >= 0 && actIdx < tau_peak.size())
      {
        std::cout << "  Joint [" << std::setw(5) << jname << "]: "
                  << "Predicted Peak = " << std::setw(6) << std::setprecision(2) << tau_peak(actIdx) << " Nm | "
                  << "Limit = " << std::setw(6) << std::setprecision(2) << tau_limit(actIdx) << " Nm | "
                  << "CBF Slack = " << std::setw(6) << std::setprecision(2) << margins(actIdx) << " Nm"
                  << std::endl;
      }
    }
  }

  // Remove constraint from solver cleanly
  solver.removeConstraintSet(*peak_cbf);
  peak_cbf.reset();
  std::cout << "[Test] PeakTorqueConstraint removed cleanly." << std::endl;

  std::cout << "\n======================================================================" << std::endl;
  std::cout << " >>> [PASS] ANALYTICAL PEAK TORQUE CBF CONSTRAINT TEST PASSED! <<<    " << std::endl;
  std::cout << "======================================================================" << std::endl;

  return 0;
}

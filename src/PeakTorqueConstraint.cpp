#include "PeakTorqueConstraint.h"
#include <mc_tvm/RobotFrame.h>
#include <RBDyn/Jacobian.h>
#include <RBDyn/FA.h>
#include <fstream>
#include <chrono>

namespace mc_solver
{

PeakTorqueConstraint::PeakTorqueConstraint(
    const mc_rbdyn::Robot & robot,
    const std::string & hammer_frame,
    const Eigen::Vector3d & nail_normal,
    double gamma,
    double limit_multiplier,
    double worker_rate_hz,
    double c_res,
    const std::string & friction_cfg_path)
  : robot_(robot),
    hammer_frame_(hammer_frame),
    nail_normal_(nail_normal.normalized()),
    gamma_(gamma),
    limit_multiplier_(limit_multiplier),
    worker_rate_hz_(worker_rate_hz),
    c_res_(c_res)
{
  total_dofs_ = robot_.mb().nrDof();
  startParam_ = robot_.tvmRobot().qFloatingBase()->space().tSize();
  actuated_dofs_ = total_dofs_ - startParam_;

  // Extract actuated joint names and rotor inertias J_m = Ir * kr^2
  actuated_joint_names_.resize(actuated_dofs_);
  J_m_ = Eigen::VectorXd::Zero(actuated_dofs_);

  const auto & mb = robot_.mb();
  for (int jIdx = 1; jIdx < mb.nrJoints(); ++jIdx)
  {
    const auto & j = mb.joint(jIdx);
    for (int d = 0; d < j.dof(); ++d)
    {
      int fullDof = mb.jointPosInDof(jIdx) + d;
      int actDof = fullDof - startParam_;
      if (actDof >= 0 && actDof < actuated_dofs_)
      {
        actuated_joint_names_[actDof] = (j.dof() == 1) ? j.name() : (j.name() + "_" + std::to_string(d));

        double Ir = j.rotorInertia();
        double kr = j.gearRatio();
        double J_refl = (kr > 0.0) ? (Ir * kr * kr) : Ir;
        J_m_(actDof) = (J_refl > 0.0) ? J_refl : 0.05;
      }
    }
  }

  // Allocate double buffer
  buffers_ = std::make_shared<std::array<mc_tvm::PeakTorqueBuffer, 2>>();
  read_idx_ = std::make_shared<std::atomic<int>>(0);

  // Default initialize buffers
  for (auto & b : *buffers_)
  {
    b.J_v = Eigen::MatrixXd::Zero(actuated_dofs_, actuated_dofs_);
    b.tau_r_peak = Eigen::VectorXd::Zero(actuated_dofs_);
    b.seq = 0;
  }

  // Create TVM LinearFunction
  fn_ = std::make_shared<mc_tvm::PeakTorqueFunction>(
      robot_, gamma_, limit_multiplier_, buffers_, read_idx_);

  // Initialize model reduction engine
  reducer_ = std::make_unique<impact_model::ModelReduction>();

  // Initialize friction configuration
  std::string cfg_to_load = friction_cfg_path;
  if (cfg_to_load.empty() || !std::ifstream(cfg_to_load).good())
  {
    std::string fallback = "/home/ronan/Projects/side_projects/impact_model/config/default_friction_params.json";
    if (std::ifstream(fallback).good())
    {
      cfg_to_load = fallback;
    }
  }

  if (!cfg_to_load.empty() && std::ifstream(cfg_to_load).good())
  {
    friction_cfg_ = impact_model::FrictionConfig::load(cfg_to_load);
    mc_rtc::log::info("[PeakTorqueConstraint] Loaded friction config from {}", cfg_to_load);
  }
  else
  {
    mc_rtc::log::warning("[PeakTorqueConstraint] Friction config not found, using default stick-slip friction parameters.");
  }

  startWorker();
}

PeakTorqueConstraint::~PeakTorqueConstraint()
{
  stopWorker();
}

void PeakTorqueConstraint::addToSolverImpl(mc_solver::QPSolver & solver)
{
  if (solver.backend() != mc_solver::QPSolver::Backend::TVM)
  {
    mc_rtc::log::error_and_throw("[PeakTorqueConstraint] PeakTorqueConstraint only supports TVM solver backend.");
  }

  auto & tvm_solver = static_cast<mc_solver::TVMQPSolver &>(solver);
  auto & problem = tvm_solver.problem();

  mc_rtc::log::info("[PeakTorqueConstraint] Adding PeakTorqueFunction to TVM QP problem (PriorityLevel 0)...");
  auto c = problem.add(fn_ <= 0.0, tvm::task_dynamics::None(), {tvm::requirements::PriorityLevel(0)});
  constraints_.push_back(c);
}

void PeakTorqueConstraint::removeFromSolverImpl(mc_solver::QPSolver & solver)
{
  auto & tvm_solver = static_cast<mc_solver::TVMQPSolver &>(solver);
  auto & problem = tvm_solver.problem();

  for (auto & c : constraints_)
  {
    problem.remove(*c);
  }
  constraints_.clear();
  mc_rtc::log::info("[PeakTorqueConstraint] Removed PeakTorqueFunction from TVM QP problem.");
}

void PeakTorqueConstraint::update(mc_solver::QPSolver &)
{
  const auto & mb = robot_.mb();
  const auto & mbc = robot_.mbc();

  WorkerInput in;
  in.v_pre.resize(total_dofs_);
  in.q0.resize(actuated_dofs_);

  // 1. Floating base velocity (angular, linear)
  const auto & b_vel = mbc.bodyVelW[0];
  in.v_pre.segment<3>(0) = b_vel.angular();
  in.v_pre.segment<3>(3) = b_vel.linear();

  // 2. Actuated joint velocities and positions
  for (int jIdx = 1; jIdx < mb.nrJoints(); ++jIdx)
  {
    const auto & j = mb.joint(jIdx);
    for (int d = 0; d < j.dof(); ++d)
    {
      int fullDof = mb.jointPosInDof(jIdx) + d;
      int actDof = fullDof - startParam_;
      if (actDof >= 0 && actDof < actuated_dofs_)
      {
        if (mbc.alpha[jIdx].size() > static_cast<size_t>(d))
        {
          in.v_pre(fullDof) = mbc.alpha[jIdx][d];
        }
        if (mbc.q[jIdx].size() > static_cast<size_t>(d))
        {
          in.q0(actDof) = mbc.q[jIdx][d];
        }
      }
    }
  }

  // 3. Mass matrix computed directly from multibody configuration
  rbd::ForwardDynamics fd(robot_.mb());
  fd.computeH(robot_.mb(), robot_.mbc());
  in.M_robot = fd.H();

  // 4. Bilateral foot contact Jacobians (LeftFoot, RightFoot)
  std::vector<std::string> contact_surfaces = {"LeftFoot", "RightFoot"};
  in.J_c = Eigen::MatrixXd::Zero(6 * contact_surfaces.size(), total_dofs_);
  for (size_t i = 0; i < contact_surfaces.size(); ++i)
  {
    if (robot_.hasSurface(contact_surfaces[i]))
    {
      const auto & surf = robot_.surface(contact_surfaces[i]);
      rbd::Jacobian c_jac(mb, surf.bodyName());
      Eigen::MatrixXd J_full(6, total_dofs_);
      c_jac.fullJacobian(mb, c_jac.jacobian(mb, mbc), J_full);
      in.J_c.middleRows(i * 6, 6) = J_full;
    }
  }

  // 5. Impact normal Jacobian
  if (robot_.hasFrame(hammer_frame_))
  {
    const auto & frame = robot_.frame(hammer_frame_);
    auto hammer_jac = frame.tvm_frame().rbdJacobian();
    Eigen::MatrixXd J_h(6, total_dofs_);
    hammer_jac.fullJacobian(mb, hammer_jac.jacobian(mb, mbc), J_h);
    Eigen::MatrixXd J_lin = J_h.bottomRows(3);
    in.J_n = nail_normal_.transpose() * J_lin;
  }
  else
  {
    in.J_n = Eigen::VectorXd::Zero(total_dofs_);
  }

  in.nail_normal = nail_normal_;
  in.c_res = c_res_;
  in.has_data = true;

  // Snapshot publish for worker
  {
    std::lock_guard<std::mutex> lock(input_mutex_);
    input_snapshot_ = std::move(in);
  }
  cv_.notify_one();
}

void PeakTorqueConstraint::startWorker()
{
  if (worker_running_) return;

  worker_running_ = true;
  worker_thread_ = std::thread(&PeakTorqueConstraint::workerLoop, this);
  mc_rtc::log::info("[PeakTorqueConstraint] Started asynchronous sensitivity worker thread at {:.1f} Hz.",
                    worker_rate_hz_);
}

void PeakTorqueConstraint::stopWorker()
{
  if (!worker_running_) return;

  worker_running_ = false;
  cv_.notify_all();
  if (worker_thread_.joinable())
  {
    worker_thread_.join();
  }
  mc_rtc::log::info("[PeakTorqueConstraint] Stopped asynchronous sensitivity worker thread.");
}

void PeakTorqueConstraint::workerLoop()
{
  while (worker_running_)
  {
    auto t_start = std::chrono::steady_clock::now();

    WorkerInput in;
    {
      std::lock_guard<std::mutex> lock(input_mutex_);
      in = input_snapshot_;
    }

    if (in.has_data && in.v_pre.size() == total_dofs_ && in.M_robot.rows() == total_dofs_ && in.J_c.rows() > 0)
    {
      mc_rtc::log::info("[PeakTorqueConstraint] Worker running sensitivity solve: J_c rows={}, J_n norm={:.3f}, v_pre norm={:.3f}",
                        in.J_c.rows(), in.J_n.norm(), in.v_pre.norm());
      try
      {
        auto t_solve_start = std::chrono::high_resolution_clock::now();

        // 1. Populate ImpactData
        impact_model::ImpactData data;
        data.total_dofs = total_dofs_;
        data.actuated_dofs = actuated_dofs_;
        data.robot_name = robot_.name();
        data.joint_names = actuated_joint_names_;
        data.M_robot = in.M_robot;
        data.J_c = in.J_c;
        data.J_m = J_m_;
        data.v_pre = in.v_pre;
        data.q0 = in.q0;
        data.nail_normal = in.nail_normal;
        data.c_res = in.c_res;
        data.v_normal_pre = in.J_n.dot(in.v_pre);
        data.J_imp = in.J_n;

        // 2. Rigid bilateral collision impulse solve for post-impact velocity
        Eigen::Index N = total_dofs_;
        Eigen::Index m = in.J_c.rows();
        Eigen::MatrixXd A_imp = Eigen::MatrixXd::Zero(N + m + 1, N + m + 1);
        A_imp.block(0, 0, N, N) = in.M_robot;
        A_imp.block(0, N, N, m) = in.J_c.transpose();
        A_imp.block(0, N + m, N, 1) = in.J_n;
        A_imp.block(N, 0, m, N) = in.J_c;
        A_imp.block(N + m, 0, 1, N) = in.J_n.transpose();

        Eigen::VectorXd b_imp = Eigen::VectorXd::Zero(N + m + 1);
        b_imp(N + m) = -(1.0 + in.c_res) * data.v_normal_pre;

        Eigen::VectorXd sol = A_imp.colPivHouseholderQr().solve(b_imp);
        data.v_post = in.v_pre + sol.head(N);

        // 3. Model reduction & sensitivity solve
        auto red = reducer_->reduce(data);
        impact_model::PeakTorqueSensitivity sens_solver(data, red, friction_cfg_);
        auto sens = sens_solver.compute_sensitivities(0.05);

        auto t_solve_end = std::chrono::high_resolution_clock::now();
        double ms = std::chrono::duration<double, std::milli>(t_solve_end - t_solve_start).count();
        last_solve_time_ms_.store(ms, std::memory_order_relaxed);

        // 4. Publish to double-buffer lock-free
        int cur_read = read_idx_->load(std::memory_order_relaxed);
        int next_write = 1 - cur_read;
        (*buffers_)[next_write].J_v = sens.dTauMax_dvpre;
        (*buffers_)[next_write].tau_r_peak = sens.tau_r_peak;
        (*buffers_)[next_write].seq++;
        read_idx_->store(next_write, std::memory_order_release);
      }
      catch (const std::exception & e)
      {
        mc_rtc::log::warning("[PeakTorqueConstraint] Worker exception: {}", e.what());
      }
    }

    auto t_elapsed = std::chrono::steady_clock::now() - t_start;
    auto target_period = std::chrono::duration<double>(1.0 / worker_rate_hz_);
    auto sleep_dur = target_period - t_elapsed;
    if (sleep_dur > std::chrono::milliseconds(1))
    {
      std::unique_lock<std::mutex> lock(cv_mutex_);
      cv_.wait_for(lock, sleep_dur, [this]() { return !worker_running_; });
    }
  }
}

uint64_t PeakTorqueConstraint::updateSeq() const
{
  int idx = read_idx_->load(std::memory_order_acquire);
  return (*buffers_)[idx].seq;
}

const Eigen::VectorXd & PeakTorqueConstraint::predictedPeakTorques() const
{
  return fn_->predictedPeakTorques();
}

const Eigen::VectorXd & PeakTorqueConstraint::torqueLimits() const
{
  return fn_->torqueLimits();
}

const Eigen::VectorXd & PeakTorqueConstraint::cbfMargins() const
{
  return fn_->cbfMargins();
}

const Eigen::MatrixXd & PeakTorqueConstraint::jacobianV() const
{
  return fn_->jacobianV();
}

} // namespace mc_solver

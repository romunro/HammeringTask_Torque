#pragma once

#include "PeakTorqueFunction.h"

#include <mc_solver/ConstraintSet.h>
#include <mc_solver/TVMQPSolver.h>
#include <mc_rbdyn/Robot.h>
#include <mc_rtc/logging.h>

#include <ImpactData.h>
#include <ModelReduction.h>
#include <FrictionModel.h>
#include <PeakTorqueSensitivity.h>

#include <thread>
#include <atomic>
#include <mutex>
#include <condition_variable>
#include <vector>
#include <string>
#include <memory>

namespace mc_solver
{

/**
 * @brief Asynchronous Multi-Rate ConstraintSet enforcing analytical peak torque CBF.
 *
 * Runs an asynchronous background worker thread evaluating PeakTorqueSensitivity at 50-100 Hz.
 * The 1 kHz TVM QP evaluates the acceleration constraint lock-free via double-buffering.
 */
class PeakTorqueConstraint : public ConstraintSet
{
public:
  PeakTorqueConstraint(
      const mc_rbdyn::Robot & robot,
      const std::string & hammer_frame,
      const Eigen::Vector3d & nail_normal,
      double gamma = 25.0,
      double limit_multiplier = 0.85,
      double worker_rate_hz = 50.0,
      double c_res = 1.0,
      const std::string & friction_cfg_path = "");

  ~PeakTorqueConstraint() override;

  // TVM ConstraintSet lifecycle hooks
  void addToSolverImpl(mc_solver::QPSolver & solver) override;
  void removeFromSolverImpl(mc_solver::QPSolver & solver) override;
  void update(mc_solver::QPSolver & solver) override;

  // Worker lifecycle management
  void startWorker();
  void stopWorker();

  // Telemetry getters
  const mc_tvm::PeakTorqueFunctionPtr & function() const { return fn_; }
  double workerRateHz() const { return worker_rate_hz_; }
  double lastSolveTimeMs() const { return last_solve_time_ms_.load(std::memory_order_relaxed); }
  uint64_t updateSeq() const;

  const Eigen::VectorXd & predictedPeakTorques() const;
  const Eigen::VectorXd & torqueLimits() const;
  const Eigen::VectorXd & cbfMargins() const;
  const Eigen::MatrixXd & jacobianV() const;

private:
  void workerLoop();

  const mc_rbdyn::Robot & robot_;
  std::string hammer_frame_;
  Eigen::Vector3d nail_normal_;
  double gamma_ = 25.0;
  double limit_multiplier_ = 0.85;
  double worker_rate_hz_ = 50.0;
  double c_res_ = 1.0;

  // Actuated DOFs and joint names
  int total_dofs_ = 41;
  int actuated_dofs_ = 35;
  int startParam_ = 6;
  std::vector<std::string> actuated_joint_names_;
  Eigen::VectorXd J_m_;

  // TVM function and constraint
  mc_tvm::PeakTorqueFunctionPtr fn_;
  std::vector<tvm::TaskWithRequirementsPtr> constraints_;

  // Lock-free double buffer
  std::shared_ptr<std::array<mc_tvm::PeakTorqueBuffer, 2>> buffers_;
  std::shared_ptr<std::atomic<int>> read_idx_;

  // Worker thread and communication
  struct WorkerInput
  {
    Eigen::VectorXd v_pre = Eigen::VectorXd::Zero(41);
    Eigen::VectorXd q0 = Eigen::VectorXd::Zero(35);
    Eigen::MatrixXd M_robot = Eigen::MatrixXd::Identity(41, 41);
    Eigen::MatrixXd J_c;
    Eigen::VectorXd J_n = Eigen::VectorXd::Zero(41);
    Eigen::Vector3d nail_normal = Eigen::Vector3d::UnitZ();
    double c_res = 1.0;
    bool has_data = false;
  };

  WorkerInput input_snapshot_;
  std::mutex input_mutex_;

  std::thread worker_thread_;
  std::atomic<bool> worker_running_{false};
  std::mutex cv_mutex_;
  std::condition_variable cv_;
  std::atomic<double> last_solve_time_ms_{0.0};

  // Sensitivity solver components
  impact_model::FrictionConfig friction_cfg_;
  std::unique_ptr<impact_model::ModelReduction> reducer_;
};

} // namespace mc_solver

#pragma once

#include "Parameters.h"
#include <mc_rbdyn/Robot.h>
#include <RBDyn/MultiBody.h>
#include <RBDyn/MultiBodyConfig.h>
#include <RBDyn/Jacobian.h>
#include <RBDyn/FD.h>
#include <Eigen/Core>
#include <array>
#include <atomic>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

struct MobilityMetrics
{
  Eigen::Matrix3d lambda_inv = Eigen::Matrix3d::Zero();
  Eigen::Vector3d eigenvalues = Eigen::Vector3d::Zero();
  Eigen::Matrix3d eigenvectors = Eigen::Matrix3d::Identity(); // columns u_k, det(U) = +1
  Eigen::Vector3d recoil_dir = Eigen::Vector3d::Zero();       // Lambda^{-1} * n
  double m_eff = 0.0;
  double lambda_nn = 0.0;                                     // n^T Lambda^{-1} n
  double perp_norm2 = 0.0;                                    // ||P_perp Lambda^{-1} n||^2
  double sin2_recoil = 0.0;
  double recoil_angle_deg = 0.0;
  double mob_xz_over_zz = 0.0;
  double mob_yz_over_zz = 0.0;
  double j_lim = 0.0;                                         // Deadzone barrier J_{lim,v2}
  double min_wrist_margin_deg = 0.0;                          // Min actual margin over LWRP, LWRR, LWRY, LHDY
  std::array<double, 4> wrist_margins_deg = {0.0, 0.0, 0.0, 0.0};
  double objective = 0.0;                                     // J_{v2}(q)
};

struct MobilityWorkerOutput
{
  MobilityMetrics current_metrics;
  Eigen::VectorXd projected_grad_current; // nrDof, non-zero on active joints, projected through N_task

  bool has_q_star = false;
  std::vector<std::vector<double>> q_star_impact;
  Eigen::VectorXd q_star_active;
  MobilityMetrics star_metrics;
  double impact_pos_err = 0.0;
  double impact_ori_err_deg = 0.0;

  double solve_time_ms = 0.0;
  uint64_t seq = 0;
};

/**
 * @brief Dedicated background worker for v2 mobility ellipsoid metrics, nullspace-projected
 *        gradients, and full 3D impact-pose posture optimization q*_impact.
 *
 * Follows the mc_rtc PeakTorqueConstraint offload architecture:
 * - Runs on a dedicated thread demoted to SCHED_OTHER with RT CPU + SMT siblings excluded.
 * - Operates exclusively on an isolated cloned rbd::MultiBody / MultiBodyConfig.
 * - Exchanges state via try_to_lock input snapshots and a lock-free double-buffered output
 *   so the real-time loop reads the latest result in O(1) time with zero jitter.
 */
class MobilityOptimizerWorker
{
public:
  MobilityOptimizerWorker(const mc_rbdyn::Robot & robot,
                          const std::string & hammer_head_frame,
                          const Eigen::Vector3d & hammer_face_normal_local,
                          const std::vector<std::string> & left_arm_joints,
                          const MobilityOptParams & init_params,
                          bool start_thread = true);
  ~MobilityOptimizerWorker();

  MobilityOptimizerWorker(const MobilityOptimizerWorker &) = delete;
  MobilityOptimizerWorker & operator=(const MobilityOptimizerWorker &) = delete;

  void start();
  void stop();

  /**
   * @brief Non-blocking RT hint to exclude the RT CPU and its HyperThreading (SMT) siblings.
   * Safe to call from the RT loop on tick 0 (when the worker was spawned before hrpEC pinned CPU affinity).
   */
  void excludeRtCpu(int rt_cpu);

  /**
   * @brief Non-blocking RT submission of current robot state & impact target.
   * Uses try_to_lock so the RT thread never waits on the worker.
   */
  void submitInput(const std::vector<std::vector<double>> & q_current,
                   const Eigen::Vector3d & target_pos,
                   const Eigen::Vector3d & nail_normal,
                   const MobilityOptParams & params,
                   bool optimize_impact_pose,
                   bool compute_current_grad);

  /**
   * @brief O(1) lock-free read of the latest published worker output.
   */
  const MobilityWorkerOutput & latestOutput() const
  {
    return buffers_[read_idx_.load(std::memory_order_acquire)];
  }

  /**
   * @brief Synchronous evaluation helpers (safe to call when worker thread is stopped, e.g. in unit tests).
   */
  MobilityMetrics evaluateMetricsSync(const std::vector<std::vector<double>> & q,
                                      const Eigen::Vector3d & nail_normal,
                                      const MobilityOptParams & params);

  double evaluateObjectiveV2Sync(const std::vector<std::vector<double>> & q,
                                 const Eigen::Vector3d & nail_normal,
                                 const MobilityOptParams & params);

  MobilityWorkerOutput solveImpactPoseSync(const std::vector<std::vector<double>> & q_init,
                                           const Eigen::Vector3d & target_pos,
                                           const Eigen::Vector3d & nail_normal,
                                           const MobilityOptParams & params,
                                           int max_opt_iters = 40);

  std::vector<std::string> activeJoints(const MobilityOptParams & params) const;

private:
  struct WorkerInput
  {
    std::vector<std::vector<double>> q_current;
    Eigen::Vector3d target_pos = Eigen::Vector3d::Zero();
    Eigen::Vector3d nail_normal = Eigen::Vector3d::UnitZ();
    MobilityOptParams params;
    bool optimize_impact_pose = true;
    bool compute_current_grad = false;
    bool has_data = false;
  };

  struct ActiveJointInfo
  {
    std::string name;
    int j_idx = -1;
    int dof_idx = -1;
    double ql = 0.0;
    double qu = 0.0;
    double margin_rad = 0.0;
  };

  void workerLoop();

  std::vector<ActiveJointInfo> buildActiveJointInfo(const MobilityOptParams & params) const;
  Eigen::Matrix3d computeHammerMobility(const rbd::MultiBodyConfig & mbc);
  double computeJointLimitBarrierV2(const rbd::MultiBodyConfig & mbc,
                                    const std::vector<ActiveJointInfo> & active,
                                    int power) const;
  double computeBranchRegularization(const rbd::MultiBodyConfig & mbc,
                                     const std::vector<ActiveJointInfo> & active) const;
  MobilityMetrics computeMetricsInternal(const rbd::MultiBodyConfig & mbc,
                                         const Eigen::Vector3d & n_world,
                                         const MobilityOptParams & params,
                                         const std::vector<ActiveJointInfo> & active);
  double computeObjectiveV2Internal(const rbd::MultiBodyConfig & mbc,
                                    const Eigen::Vector3d & n_world,
                                    const MobilityOptParams & params,
                                    const std::vector<ActiveJointInfo> & active);

  // Computes 5D task Jacobian J_task = [Jv_A; B_perp * Jw_A] (5 x n_a),
  // task residual e_task (5), and orthonormal tangent basis B_perp (2 x 3)
  void computeHammerPoseAndTask(const rbd::MultiBodyConfig & mbc,
                                const Eigen::Vector3d & target_pos,
                                const Eigen::Vector3d & desired_face_normal_world,
                                const std::vector<ActiveJointInfo> & active,
                                Eigen::MatrixXd & J_task,
                                Eigen::Matrix<double, 5, 1> & e_task,
                                Eigen::Vector3d & p_head,
                                Eigen::Vector3d & a_head);

  Eigen::MatrixXd computeNullspaceProjector(const Eigen::MatrixXd & J_task,
                                            Eigen::MatrixXd * J_pinv_out = nullptr) const;

  Eigen::VectorXd computeActiveGradientFD(rbd::MultiBodyConfig & mbc,
                                          const Eigen::Vector3d & n_world,
                                          const MobilityOptParams & params,
                                          const std::vector<ActiveJointInfo> & active);

  void runImpactOptimizationStep(const std::vector<std::vector<double>> & q_current,
                                 const Eigen::Vector3d & target_pos,
                                 const Eigen::Vector3d & nail_normal,
                                 const MobilityOptParams & params,
                                 int max_opt_iters,
                                 MobilityWorkerOutput & out);

  // Isolated cloned robot kinematics & dynamics (never shared with live RT robot)
  rbd::MultiBody mb_;
  rbd::MultiBodyConfig mbc_template_;
  rbd::MultiBodyConfig mbc_work_;
  std::vector<std::vector<double>> ql_;
  std::vector<std::vector<double>> qu_;
  std::unordered_map<std::string, int> joint_name_to_idx_;
  std::vector<std::string> left_arm_joints_;
  Eigen::VectorXd J_m_fallback_diag_; // Only adds fallback 0.05 where RBDyn computeH() has 0 rotor inertia

  std::string hammer_body_name_;
  int hammer_body_idx_ = -1;
  sva::PTransformd X_b_head_ = sva::PTransformd::Identity();
  Eigen::Vector3d hammer_face_normal_local_ = Eigen::Vector3d::UnitX();

  std::unique_ptr<rbd::Jacobian> hammer_jac_;
  std::unique_ptr<rbd::Jacobian> left_foot_jac_;
  std::unique_ptr<rbd::Jacobian> right_foot_jac_;
  std::unique_ptr<rbd::ForwardDynamics> fd_;

  // Persistent warm-start state inside worker thread
  bool has_warm_q_star_ = false;
  std::vector<std::vector<double>> warm_q_star_;
  Eigen::Vector3d last_opt_target_pos_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d last_opt_nail_normal_ = Eigen::Vector3d::UnitZ();
  double last_opt_w_m_ = -1.0;
  double last_opt_w_a_ = -1.0;
  double last_opt_w_lim_ = -1.0;
  double last_opt_w_reg_ = -1.0;
  double last_opt_wrist_margin_ = -1.0;
  bool last_opt_include_torso_ = false;
  bool warm_converged_ = false;

  // Lock-free double-buffered output
  std::array<MobilityWorkerOutput, 2> buffers_;
  std::atomic<int> read_idx_{0};

  // Input snapshot & worker thread sync
  WorkerInput input_snapshot_;
  bool has_new_input_ = false;
  std::mutex input_mutex_;
  std::condition_variable cv_;
  std::thread worker_thread_;
  std::atomic<bool> worker_running_{false};
  std::atomic<int> rt_cpu_to_exclude_{-1};
};

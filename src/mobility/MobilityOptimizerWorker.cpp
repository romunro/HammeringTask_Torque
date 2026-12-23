#include "MobilityOptimizerWorker.h"
#include <mc_rtc/logging.h>
#include <RBDyn/FK.h>
#include <Eigen/Dense>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <limits>
#include <sstream>

#ifdef __linux__
#include <pthread.h>
#include <sched.h>
#include <unistd.h>
#endif

namespace
{

bool isWristJoint(const std::string & jn)
{
  return jn == "LWRP" || jn == "LWRR" || jn == "LWRY" || jn == "LHDY";
}

bool isTorsoJoint(const std::string & jn)
{
  return jn == "WP" || jn == "WY";
}

#ifdef __linux__
void demoteAndExcludeRtCpu(int explicit_rt_cpu)
{
  sched_param sch{};
  sch.sched_priority = 0;
  ::pthread_setschedparam(::pthread_self(), SCHED_OTHER, &sch);

  const long ncpus = ::sysconf(_SC_NPROCESSORS_ONLN);
  if(ncpus <= 1)
  {
    return;
  }

  cpu_set_t excluded_set;
  CPU_ZERO(&excluded_set);
  long rt_cpu = explicit_rt_cpu;
  std::string siblings_str;

  if(rt_cpu < 0)
  {
    cpu_set_t current_set;
    CPU_ZERO(&current_set);
    if(::pthread_getaffinity_np(::pthread_self(), sizeof(cpu_set_t), &current_set) == 0 &&
       CPU_COUNT(&current_set) == 1)
    {
      for(long cpu = 0; cpu < ncpus && cpu < CPU_SETSIZE; ++cpu)
      {
        if(CPU_ISSET(cpu, &current_set))
        {
          rt_cpu = cpu;
          break;
        }
      }
    }
  }

  if(rt_cpu >= 0 && rt_cpu < CPU_SETSIZE)
  {
    CPU_SET(rt_cpu, &excluded_set);
    std::ifstream sib_file("/sys/devices/system/cpu/cpu" + std::to_string(rt_cpu) +
                           "/topology/thread_siblings_list");
    if(std::getline(sib_file, siblings_str))
    {
      std::stringstream ss(siblings_str);
      std::string token;
      while(std::getline(ss, token, ','))
      {
        auto dash = token.find('-');
        try
        {
          if(dash != std::string::npos)
          {
            long a = std::stol(token.substr(0, dash));
            long b = std::stol(token.substr(dash + 1));
            for(long c = a; c <= b && c < CPU_SETSIZE; ++c)
            {
              if(c >= 0) CPU_SET(c, &excluded_set);
            }
          }
          else if(!token.empty())
          {
            long c = std::stol(token);
            if(c >= 0 && c < CPU_SETSIZE) CPU_SET(c, &excluded_set);
          }
        }
        catch(...)
        {
        }
      }
    }
  }

  cpu_set_t new_set;
  CPU_ZERO(&new_set);
  for(long cpu = 0; cpu < ncpus && cpu < CPU_SETSIZE; ++cpu)
  {
    if(CPU_ISSET(cpu, &excluded_set)) continue;
    CPU_SET(cpu, &new_set);
  }
  if(CPU_COUNT(&new_set) == 0 && rt_cpu >= 0)
  {
    for(long cpu = 0; cpu < ncpus && cpu < CPU_SETSIZE; ++cpu)
    {
      if(cpu != rt_cpu) CPU_SET(cpu, &new_set);
    }
  }
  if(CPU_COUNT(&new_set) > 0)
  {
    ::pthread_setaffinity_np(::pthread_self(), sizeof(cpu_set_t), &new_set);
    if(rt_cpu >= 0)
    {
      mc_rtc::log::info(
          "[MobilityOptimizerWorker] Worker demoted to SCHED_OTHER (excluded RT CPU {} + SMT siblings [{}], "
          "allowed {} of {} CPUs).",
          rt_cpu, siblings_str.empty() ? std::to_string(rt_cpu) : siblings_str,
          CPU_COUNT(&new_set), ncpus);
    }
  }
}
#endif

} // namespace

MobilityOptimizerWorker::MobilityOptimizerWorker(const mc_rbdyn::Robot & robot,
                                                 const std::string & hammer_head_frame,
                                                 const Eigen::Vector3d & hammer_face_normal_local,
                                                 const std::vector<std::string> & left_arm_joints,
                                                 const MobilityOptParams & init_params,
                                                 bool start_thread)
  : mb_(robot.mb()),
    mbc_template_(robot.mbc()),
    mbc_work_(robot.mbc()),
    ql_(robot.ql()),
    qu_(robot.qu()),
    left_arm_joints_(left_arm_joints),
    hammer_face_normal_local_(hammer_face_normal_local.normalized())
{
  for(int jIdx = 0; jIdx < mb_.nrJoints(); ++jIdx)
  {
    joint_name_to_idx_[mb_.joint(jIdx).name()] = jIdx;
  }

  // Only add fallback rotor inertia (0.05) on actuated DOFs where RBDyn::ForwardDynamics::computeH()
  // does not already embed Ir * kr^2.
  const int nrDof = mb_.nrDof();
  const int startParam = mb_.nrJoints() > 0 ? mb_.joint(0).dof() : 0;
  J_m_fallback_diag_ = Eigen::VectorXd::Zero(nrDof);
  for(int jIdx = 0; jIdx < mb_.nrJoints(); ++jIdx)
  {
    const auto & j = mb_.joint(jIdx);
    const int dofPos = mb_.jointPosInDof(jIdx);
    if(dofPos >= startParam && j.dof() > 0)
    {
      const double Ir = j.rotorInertia();
      const double kr = j.gearRatio();
      const double J_embedded = (j.dof() == 1 && kr != 0.0 && Ir > 0.0) ? (Ir * kr * kr) : 0.0;
      if(J_embedded <= 0.0)
      {
        const double fallback = (Ir > 0.0) ? Ir : 0.05;
        for(int d = 0; d < j.dof(); ++d)
        {
          if(dofPos + d < nrDof)
          {
            J_m_fallback_diag_(dofPos + d) = fallback;
          }
        }
      }
    }
  }

  // Resolve hammer head body + frame offset (supports both body frames and offset frames)
  if(robot.hasFrame(hammer_head_frame))
  {
    const auto & frame = robot.frame(hammer_head_frame);
    hammer_body_name_ = frame.body();
    X_b_head_ = frame.X_b_f();
  }
  else
  {
    hammer_body_name_ = hammer_head_frame;
    X_b_head_ = sva::PTransformd::Identity();
  }
  hammer_body_idx_ = mb_.bodyIndexByName(hammer_body_name_);
  hammer_jac_ = std::make_unique<rbd::Jacobian>(mb_, hammer_body_name_, X_b_head_.translation());

  if(robot.hasSurface("LeftFoot"))
  {
    left_foot_jac_ = std::make_unique<rbd::Jacobian>(mb_, robot.surface("LeftFoot").bodyName());
  }
  if(robot.hasSurface("RightFoot"))
  {
    right_foot_jac_ = std::make_unique<rbd::Jacobian>(mb_, robot.surface("RightFoot").bodyName());
  }
  fd_ = std::make_unique<rbd::ForwardDynamics>(mb_);

  // Initialize double-buffered outputs with valid initial metrics
  const auto active = buildActiveJointInfo(init_params);
  rbd::forwardKinematics(mb_, mbc_work_);
  MobilityMetrics init_metrics = computeMetricsInternal(mbc_work_, Eigen::Vector3d::UnitZ(), init_params, active);
  for(auto & buf : buffers_)
  {
    buf.current_metrics = init_metrics;
    buf.projected_grad_current = Eigen::VectorXd::Zero(nrDof);
    buf.has_q_star = false;
    buf.q_star_impact = mbc_work_.q;
    buf.q_star_active = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(active.size()));
    buf.star_metrics = init_metrics;
    buf.seq = 0;
  }

  if(start_thread)
  {
    start();
  }
}

MobilityOptimizerWorker::~MobilityOptimizerWorker()
{
  stop();
}

void MobilityOptimizerWorker::start()
{
  if(worker_running_.load(std::memory_order_acquire))
  {
    return;
  }
  worker_running_.store(true, std::memory_order_release);
  worker_thread_ = std::thread(&MobilityOptimizerWorker::workerLoop, this);
  mc_rtc::log::info("[MobilityOptimizerWorker] Started dedicated mobility optimization worker thread.");
}

void MobilityOptimizerWorker::stop()
{
  if(!worker_running_.load(std::memory_order_acquire))
  {
    return;
  }
  {
    std::lock_guard<std::mutex> lock(input_mutex_);
    worker_running_.store(false, std::memory_order_release);
  }
  cv_.notify_all();
  if(worker_thread_.joinable())
  {
    worker_thread_.join();
  }
  mc_rtc::log::info("[MobilityOptimizerWorker] Stopped mobility optimization worker thread.");
}

void MobilityOptimizerWorker::submitInput(const std::vector<std::vector<double>> & q_current,
                                          const Eigen::Vector3d & target_pos,
                                          const Eigen::Vector3d & nail_normal,
                                          const MobilityOptParams & params,
                                          bool optimize_impact_pose,
                                          bool compute_current_grad)
{
  // Strictly non-blocking on the RT thread
  std::unique_lock<std::mutex> lock(input_mutex_, std::try_to_lock);
  if(!lock.owns_lock())
  {
    return;
  }
  input_snapshot_.q_current = q_current;
  input_snapshot_.target_pos = target_pos;
  input_snapshot_.nail_normal = (nail_normal.norm() > 1e-9) ? nail_normal.normalized() : Eigen::Vector3d::UnitZ();
  input_snapshot_.params = params;
  input_snapshot_.optimize_impact_pose = optimize_impact_pose;
  input_snapshot_.compute_current_grad = compute_current_grad;
  input_snapshot_.has_data = true;
  has_new_input_ = true;
  lock.unlock();
  cv_.notify_one();
}

std::vector<std::string> MobilityOptimizerWorker::activeJoints(const MobilityOptParams & params) const
{
  std::vector<std::string> joints = left_arm_joints_;
  if(params.include_torso_joints)
  {
    joints.emplace_back("WP");
    joints.emplace_back("WY");
  }
  return joints;
}

std::vector<MobilityOptimizerWorker::ActiveJointInfo> MobilityOptimizerWorker::buildActiveJointInfo(
    const MobilityOptParams & params) const
{
  const double wrist_margin_rad = std::max(0.0, params.wrist_margin_deg) * M_PI / 180.0;
  const double arm_margin_rad = std::max(0.0, params.arm_margin_deg) * M_PI / 180.0;
  const double torso_margin_rad = std::max(0.0, params.torso_margin_deg) * M_PI / 180.0;

  std::vector<ActiveJointInfo> out;
  const auto names = activeJoints(params);
  out.reserve(names.size());
  for(const auto & jname : names)
  {
    auto it = joint_name_to_idx_.find(jname);
    if(it == joint_name_to_idx_.end()) continue;
    const int jIdx = it->second;
    if(mb_.joint(jIdx).dof() != 1) continue;
    if(static_cast<size_t>(jIdx) >= ql_.size() || ql_[jIdx].empty() || qu_[jIdx].empty()) continue;

    ActiveJointInfo info;
    info.name = jname;
    info.j_idx = jIdx;
    info.dof_idx = mb_.jointPosInDof(jIdx);
    info.ql = ql_[jIdx][0];
    info.qu = qu_[jIdx][0];
    const double max_margin = 0.45 * std::max(0.0, info.qu - info.ql);
    if(isWristJoint(jname))
    {
      info.margin_rad = std::min(wrist_margin_rad, max_margin);
    }
    else if(isTorsoJoint(jname))
    {
      info.margin_rad = std::min(torso_margin_rad, max_margin);
    }
    else
    {
      info.margin_rad = std::min(arm_margin_rad, max_margin);
    }
    out.push_back(std::move(info));
  }
  return out;
}

Eigen::Matrix3d MobilityOptimizerWorker::computeHammerMobility(const rbd::MultiBodyConfig & mbc)
{
  const Eigen::Index N = mb_.nrDof();

  const auto & jac_compact = hammer_jac_->jacobian(mb_, mbc);
  Eigen::MatrixXd J_full(6, N);
  hammer_jac_->fullJacobian(mb_, jac_compact, J_full);
  const Eigen::MatrixXd Jv = J_full.bottomRows(3);

  fd_->computeH(mb_, mbc);
  Eigen::MatrixXd M_eff = fd_->H();
  M_eff.diagonal() += J_m_fallback_diag_;

  auto M_ldlt = M_eff.ldlt();
  const Eigen::MatrixXd Minv_JvT = M_ldlt.solve(Jv.transpose());
  Eigen::Matrix3d G = Jv * Minv_JvT;

  // Project into bilateral LeftFoot / RightFoot 6D contact nullspace:
  //   G = J_v Z (Z^T M_0 Z)^{-1} Z^T J_v^T = J_v M_0^{-1} J_v^T - B^T A^{-1} B
  const int n_feet = (left_foot_jac_ ? 1 : 0) + (right_foot_jac_ ? 1 : 0);
  if(n_feet > 0)
  {
    Eigen::MatrixXd J_c = Eigen::MatrixXd::Zero(6 * n_feet, N);
    Eigen::MatrixXd J_foot(6, N);
    int row = 0;
    if(left_foot_jac_)
    {
      left_foot_jac_->fullJacobian(mb_, left_foot_jac_->jacobian(mb_, mbc), J_foot);
      J_c.middleRows(row, 6) = J_foot;
      row += 6;
    }
    if(right_foot_jac_)
    {
      right_foot_jac_->fullJacobian(mb_, right_foot_jac_->jacobian(mb_, mbc), J_foot);
      J_c.middleRows(row, 6) = J_foot;
    }
    const Eigen::MatrixXd Minv_JcT = M_ldlt.solve(J_c.transpose());
    Eigen::MatrixXd A = J_c * Minv_JcT;
    A.diagonal().array() += 1e-9;
    const Eigen::MatrixXd B = J_c * Minv_JvT;
    G -= B.transpose() * A.ldlt().solve(B);
  }

  return 0.5 * (G + G.transpose());
}

double MobilityOptimizerWorker::computeJointLimitBarrierV2(const rbd::MultiBodyConfig & mbc,
                                                           const std::vector<ActiveJointInfo> & active,
                                                           int power) const
{
  const int p = std::clamp(power, 2, 3);
  double j_lim = 0.0;
  for(const auto & aj : active)
  {
    const double q_val = mbc.q[aj.j_idx][0];
    const double d = std::min(aj.qu - q_val, q_val - aj.ql);
    if(aj.margin_rad > 1e-6 && d < aj.margin_rad)
    {
      const double viol = 1.0 - d / aj.margin_rad;
      j_lim += (p == 3) ? (viol * viol * viol) : (viol * viol);
    }
  }
  return j_lim;
}

double MobilityOptimizerWorker::computeBranchRegularization(const rbd::MultiBodyConfig & mbc,
                                                            const std::vector<ActiveJointInfo> & active) const
{
  double j_reg = 0.0;
  for(const auto & aj : active)
  {
    const double dq = mbc.q[aj.j_idx][0] - mbc_template_.q[aj.j_idx][0];
    j_reg += dq * dq;
  }
  return j_reg;
}

MobilityMetrics MobilityOptimizerWorker::computeMetricsInternal(const rbd::MultiBodyConfig & mbc,
                                                                const Eigen::Vector3d & n_world,
                                                                const MobilityOptParams & params,
                                                                const std::vector<ActiveJointInfo> & active)
{
  MobilityMetrics out;
  const Eigen::Matrix3d G = computeHammerMobility(mbc);
  out.lambda_inv = G;

  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(G);
  if(es.info() == Eigen::Success)
  {
    out.eigenvalues = es.eigenvalues().cwiseMax(0.0);
    Eigen::Matrix3d U = es.eigenvectors();
    if(U.determinant() < 0.0)
    {
      U.col(2) = -U.col(2);
    }
    out.eigenvectors = U;
  }

  const Eigen::Vector3d n = (n_world.norm() > 1e-9) ? n_world.normalized() : Eigen::Vector3d::UnitZ();
  const Eigen::Vector3d r = G * n;
  out.recoil_dir = r;

  const double r_n = n.dot(r);
  out.lambda_nn = r_n;
  out.m_eff = (r_n > 1e-12) ? (1.0 / r_n) : 0.0;

  const Eigen::Vector3d r_perp = r - r_n * n;
  out.perp_norm2 = r_perp.squaredNorm();
  const double r_norm2 = r.squaredNorm();
  if(r_norm2 > 1e-18)
  {
    out.sin2_recoil = std::clamp(out.perp_norm2 / r_norm2, 0.0, 1.0);
    out.recoil_angle_deg = std::atan2(r_perp.norm(), std::abs(r_n)) * 180.0 / M_PI;
  }

  if(std::abs(G(2, 2)) > 1e-12)
  {
    out.mob_xz_over_zz = G(0, 2) / G(2, 2);
    out.mob_yz_over_zz = G(1, 2) / G(2, 2);
  }

  out.j_lim = computeJointLimitBarrierV2(mbc, active, params.lim_barrier_power);

  // Actual joint-limit margins [deg] across LWRP, LWRR, LWRY, LHDY
  static const std::array<const char *, 4> kWristJoints = {"LWRP", "LWRR", "LWRY", "LHDY"};
  double min_margin_rad = std::numeric_limits<double>::infinity();
  for(size_t k = 0; k < kWristJoints.size(); ++k)
  {
    auto it = joint_name_to_idx_.find(kWristJoints[k]);
    if(it == joint_name_to_idx_.end()) continue;
    const int jIdx = it->second;
    if(mbc.q[jIdx].size() != 1) continue;
    const double q_val = mbc.q[jIdx][0];
    const double margin_rad = std::min(q_val - ql_[jIdx][0], qu_[jIdx][0] - q_val);
    out.wrist_margins_deg[k] = margin_rad * 180.0 / M_PI;
    min_margin_rad = std::min(min_margin_rad, margin_rad);
  }
  out.min_wrist_margin_deg = std::isfinite(min_margin_rad) ? (min_margin_rad * 180.0 / M_PI) : 0.0;

  // v2 scale-invariant objective:
  //   J_v2(q) = w_m * (Lambda^-1_nn)^2 + w_a * tan^2(theta_recoil) + w_lim * J_lim,v2(q) + w_reg * ||q_A - q_A,nom||^2
  // Using tan^2(theta_recoil) = ||P_perp Lambda^-1 n||^2 / (Lambda^-1_nn)^2 decouples alignment from m_eff.
  const double tan2_recoil = out.perp_norm2 / std::max(r_n * r_n, 1e-12);
  const double j_reg = computeBranchRegularization(mbc, active);
  out.objective = params.w_m * (r_n * r_n)
                  + params.w_a * tan2_recoil
                  + params.w_lim * out.j_lim
                  + params.w_reg * j_reg;
  return out;
}

double MobilityOptimizerWorker::computeObjectiveV2Internal(const rbd::MultiBodyConfig & mbc,
                                                           const Eigen::Vector3d & n_world,
                                                           const MobilityOptParams & params,
                                                           const std::vector<ActiveJointInfo> & active)
{
  const Eigen::Matrix3d G = computeHammerMobility(mbc);
  const Eigen::Vector3d n = (n_world.norm() > 1e-9) ? n_world.normalized() : Eigen::Vector3d::UnitZ();
  const Eigen::Vector3d r = G * n;
  const double r_n = n.dot(r);
  const Eigen::Vector3d r_perp = r - r_n * n;
  const double tan2_recoil = r_perp.squaredNorm() / std::max(r_n * r_n, 1e-12);
  const double j_lim = computeJointLimitBarrierV2(mbc, active, params.lim_barrier_power);
  const double j_reg = computeBranchRegularization(mbc, active);
  return params.w_m * (r_n * r_n)
         + params.w_a * tan2_recoil
         + params.w_lim * j_lim
         + params.w_reg * j_reg;
}

void MobilityOptimizerWorker::computeHammerPoseAndTask(const rbd::MultiBodyConfig & mbc,
                                                       const Eigen::Vector3d & target_pos,
                                                       const Eigen::Vector3d & desired_face_normal_world,
                                                       const std::vector<ActiveJointInfo> & active,
                                                       Eigen::MatrixXd & J_task,
                                                       Eigen::Matrix<double, 5, 1> & e_task,
                                                       Eigen::Vector3d & p_head,
                                                       Eigen::Vector3d & a_head)
{
  const sva::PTransformd X_0_head = X_b_head_ * mbc.bodyPosW[hammer_body_idx_];
  p_head = X_0_head.translation();
  a_head = (X_0_head.rotation().transpose() * hammer_face_normal_local_).normalized();

  const Eigen::Vector3d a_des =
      (desired_face_normal_world.norm() > 1e-9) ? desired_face_normal_world.normalized() : (-Eigen::Vector3d::UnitZ());

  // Orthonormal tangent basis B_perp (2x3) orthogonal to a_des (leaves twist around a_des free)
  const Eigen::Vector3d helper = (std::abs(a_des.x()) < 0.9) ? Eigen::Vector3d::UnitX() : Eigen::Vector3d::UnitY();
  const Eigen::Vector3d b1 = a_des.cross(helper).normalized();
  const Eigen::Vector3d b2 = a_des.cross(b1).normalized();
  Eigen::Matrix<double, 2, 3> B_perp;
  B_perp.row(0) = b1.transpose();
  B_perp.row(1) = b2.transpose();

  // World-frame angular rotation vector taking a_head -> a_des
  const double cos_th = std::clamp(a_head.dot(a_des), -1.0, 1.0);
  const Eigen::Vector3d cross = a_head.cross(a_des);
  const double sin_th = cross.norm();
  Eigen::Vector3d e_ori_3d = Eigen::Vector3d::Zero();
  if(sin_th > 1e-7)
  {
    e_ori_3d = cross * (std::atan2(sin_th, cos_th) / sin_th);
  }
  else if(cos_th < 0.0)
  {
    e_ori_3d = b1 * M_PI;
  }

  e_task.head<3>() = target_pos - p_head;
  e_task.tail<2>() = B_perp * e_ori_3d;

  const Eigen::Index N = mb_.nrDof();
  Eigen::MatrixXd J_full(6, N);
  hammer_jac_->fullJacobian(mb_, hammer_jac_->jacobian(mb_, mbc), J_full);

  const Eigen::Index na = static_cast<Eigen::Index>(active.size());
  J_task.resize(5, na);
  for(Eigen::Index k = 0; k < na; ++k)
  {
    const int dof = active[static_cast<size_t>(k)].dof_idx;
    J_task.block<3, 1>(0, k) = J_full.col(dof).tail<3>();
    J_task.block<2, 1>(3, k) = B_perp * J_full.col(dof).head<3>();
  }
}

Eigen::MatrixXd MobilityOptimizerWorker::computeNullspaceProjector(const Eigen::MatrixXd & J_task,
                                                                   Eigen::MatrixXd * J_pinv_out) const
{
  const Eigen::Index m = J_task.rows();
  const Eigen::Index n = J_task.cols();
  constexpr double lambda_dls = 1e-3;
  Eigen::MatrixXd JJt = J_task * J_task.transpose();
  JJt.diagonal().array() += lambda_dls * lambda_dls;
  const Eigen::MatrixXd J_pinv = J_task.transpose() * JJt.ldlt().solve(Eigen::MatrixXd::Identity(m, m));
  if(J_pinv_out)
  {
    *J_pinv_out = J_pinv;
  }
  return Eigen::MatrixXd::Identity(n, n) - J_pinv * J_task;
}

Eigen::VectorXd MobilityOptimizerWorker::computeActiveGradientFD(rbd::MultiBodyConfig & mbc,
                                                                 const Eigen::Vector3d & n_world,
                                                                 const MobilityOptParams & params,
                                                                 const std::vector<ActiveJointInfo> & active)
{
  constexpr double eps = 1e-5;
  const Eigen::Index na = static_cast<Eigen::Index>(active.size());
  Eigen::VectorXd grad = Eigen::VectorXd::Zero(na);

  const double J0 = computeObjectiveV2Internal(mbc, n_world, params, active);
  for(Eigen::Index k = 0; k < na; ++k)
  {
    const int jIdx = active[static_cast<size_t>(k)].j_idx;
    const double q_orig = mbc.q[jIdx][0];
    mbc.q[jIdx][0] = q_orig + eps;
    rbd::forwardKinematics(mb_, mbc);
    const double J_plus = computeObjectiveV2Internal(mbc, n_world, params, active);
    grad(k) = (J_plus - J0) / eps;
    mbc.q[jIdx][0] = q_orig;
  }
  rbd::forwardKinematics(mb_, mbc);
  return grad;
}

void MobilityOptimizerWorker::runImpactOptimizationStep(const std::vector<std::vector<double>> & q_current,
                                                        const Eigen::Vector3d & target_pos,
                                                        const Eigen::Vector3d & nail_normal,
                                                        const MobilityOptParams & params,
                                                        int max_opt_iters,
                                                        MobilityWorkerOutput & out)
{
  const auto active = buildActiveJointInfo(params);
  const Eigen::Index na = static_cast<Eigen::Index>(active.size());
  if(na == 0 || q_current.size() != mbc_work_.q.size())
  {
    out.has_q_star = false;
    return;
  }

  const Eigen::Vector3d n_world = (nail_normal.norm() > 1e-9) ? nail_normal.normalized() : Eigen::Vector3d::UnitZ();
  const Eigen::Vector3d a_des = -n_world;

  const bool weights_changed =
      std::abs(params.w_m - last_opt_w_m_) > 1e-9
      || std::abs(params.w_a - last_opt_w_a_) > 1e-9
      || std::abs(params.w_lim - last_opt_w_lim_) > 1e-9
      || std::abs(params.w_reg - last_opt_w_reg_) > 1e-9
      || std::abs(params.wrist_margin_deg - last_opt_wrist_margin_) > 1e-6;

  const bool params_changed =
      !has_warm_q_star_
      || warm_q_star_.size() != q_current.size()
      || (target_pos - last_opt_target_pos_).norm() > 1e-4
      || (n_world - last_opt_nail_normal_).norm() > 1e-4
      || weights_changed
      || (params.include_torso_joints != last_opt_include_torso_);

  const bool big_target_jump =
      !has_warm_q_star_
      || warm_q_star_.size() != q_current.size()
      || (target_pos - last_opt_target_pos_).norm() > 0.15
      || weights_changed
      || (params.include_torso_joints != last_opt_include_torso_);

  if(params_changed)
  {
    warm_converged_ = false;
    last_opt_target_pos_ = target_pos;
    last_opt_nail_normal_ = n_world;
    last_opt_w_m_ = params.w_m;
    last_opt_w_a_ = params.w_a;
    last_opt_w_lim_ = params.w_lim;
    last_opt_w_reg_ = params.w_reg;
    last_opt_wrist_margin_ = params.wrist_margin_deg;
    last_opt_include_torso_ = params.include_torso_joints;
  }

  // Always ground non-active joints (legs, floating base, right arm, head) to live q_current
  mbc_work_.q = q_current;
  if(!big_target_jump && has_warm_q_star_)
  {
    for(const auto & aj : active)
    {
      mbc_work_.q[aj.j_idx][0] = std::clamp(warm_q_star_[aj.j_idx][0], aj.ql + 1e-3, aj.qu - 1e-3);
    }
  }
  rbd::forwardKinematics(mb_, mbc_work_);

  auto clamp_active = [&](rbd::MultiBodyConfig & mbc) {
    for(const auto & aj : active)
    {
      const double lo = aj.ql + 1e-3;
      const double hi = aj.qu - 1e-3;
      if(lo < hi)
      {
        mbc.q[aj.j_idx][0] = std::clamp(mbc.q[aj.j_idx][0], lo, hi);
      }
      else
      {
        mbc.q[aj.j_idx][0] = std::clamp(mbc.q[aj.j_idx][0], aj.ql, aj.qu);
      }
    }
  };

  auto run_ik_projection = [&](rbd::MultiBodyConfig & mbc, int max_ik_iters) {
    Eigen::MatrixXd J_task;
    Eigen::Matrix<double, 5, 1> e_task;
    Eigen::Vector3d p_head, a_head;
    for(int it = 0; it < max_ik_iters; ++it)
    {
      computeHammerPoseAndTask(mbc, target_pos, a_des, active, J_task, e_task, p_head, a_head);
      const double pos_err = e_task.head<3>().norm();
      const double ori_err = std::acos(std::clamp(a_head.dot(a_des), -1.0, 1.0));
      if(pos_err < 5e-4 && ori_err < 2e-3)
      {
        break;
      }
      Eigen::MatrixXd J_pinv;
      computeNullspaceProjector(J_task, &J_pinv);
      Eigen::VectorXd dq = J_pinv * e_task;
      const double max_dq = dq.cwiseAbs().maxCoeff();
      if(max_dq > 0.15)
      {
        dq *= (0.15 / max_dq);
      }
      for(Eigen::Index k = 0; k < na; ++k)
      {
        mbc.q[active[static_cast<size_t>(k)].j_idx][0] += dq(k);
      }
      clamp_active(mbc);
      rbd::forwardKinematics(mb_, mbc);
    }
  };

  // Phase A: Project onto the exact 3D impact pose (target_pos, -nail_normal)
  run_ik_projection(mbc_work_, 25);

  // Phase B: Nullspace gradient descent on J_v2(q) with backtracking line search
  if(!warm_converged_ && max_opt_iters > 0)
  {
    double cur_J = computeObjectiveV2Internal(mbc_work_, n_world, params, active);
    rbd::MultiBodyConfig mbc_cand = mbc_work_;
    Eigen::MatrixXd J_task;
    Eigen::Matrix<double, 5, 1> e_task;
    Eigen::Vector3d p_head, a_head;

    for(int it = 0; it < max_opt_iters; ++it)
    {
      computeHammerPoseAndTask(mbc_work_, target_pos, a_des, active, J_task, e_task, p_head, a_head);
      Eigen::MatrixXd J_pinv;
      const Eigen::MatrixXd N_task = computeNullspaceProjector(J_task, &J_pinv);
      const Eigen::VectorXd grad = computeActiveGradientFD(mbc_work_, n_world, params, active);
      const Eigen::VectorXd d_null = -N_task * grad;
      const double d_norm = d_null.norm();
      if(d_norm < 1e-4)
      {
        warm_converged_ = true;
        break;
      }

      const Eigen::VectorXd d_dir = d_null / d_norm;
      double step = std::min(0.08, 0.5 * d_norm);
      bool accepted = false;

      for(int ls = 0; ls < 5; ++ls)
      {
        mbc_cand.q = mbc_work_.q;
        for(Eigen::Index k = 0; k < na; ++k)
        {
          mbc_cand.q[active[static_cast<size_t>(k)].j_idx][0] += step * d_dir(k);
        }
        clamp_active(mbc_cand);
        rbd::forwardKinematics(mb_, mbc_cand);
        run_ik_projection(mbc_cand, 4);

        const double cand_J = computeObjectiveV2Internal(mbc_cand, n_world, params, active);
        if(cand_J < cur_J - 1e-7)
        {
          mbc_work_.q = mbc_cand.q;
          rbd::forwardKinematics(mb_, mbc_work_);
          cur_J = cand_J;
          accepted = true;
          break;
        }
        step *= 0.4;
      }

      if(!accepted)
      {
        warm_converged_ = true;
        break;
      }
    }
  }

  // Phase C: Final IK polish and metrics evaluation
  run_ik_projection(mbc_work_, 5);

  Eigen::MatrixXd J_task;
  Eigen::Matrix<double, 5, 1> e_task;
  Eigen::Vector3d p_head, a_head;
  computeHammerPoseAndTask(mbc_work_, target_pos, a_des, active, J_task, e_task, p_head, a_head);

  out.impact_pos_err = (target_pos - p_head).norm();
  out.impact_ori_err_deg = std::acos(std::clamp(a_head.dot(a_des), -1.0, 1.0)) * 180.0 / M_PI;
  out.has_q_star = (out.impact_pos_err < 0.015 && out.impact_ori_err_deg < 3.0);
  out.q_star_impact = mbc_work_.q;
  out.q_star_active.resize(na);
  for(Eigen::Index k = 0; k < na; ++k)
  {
    out.q_star_active(k) = mbc_work_.q[active[static_cast<size_t>(k)].j_idx][0];
  }
  out.star_metrics = computeMetricsInternal(mbc_work_, n_world, params, active);

  warm_q_star_ = mbc_work_.q;
  has_warm_q_star_ = out.has_q_star;
}

MobilityMetrics MobilityOptimizerWorker::evaluateMetricsSync(const std::vector<std::vector<double>> & q,
                                                             const Eigen::Vector3d & nail_normal,
                                                             const MobilityOptParams & params)
{
  mbc_work_.q = q;
  rbd::forwardKinematics(mb_, mbc_work_);
  const auto active = buildActiveJointInfo(params);
  return computeMetricsInternal(mbc_work_, nail_normal, params, active);
}

double MobilityOptimizerWorker::evaluateObjectiveV2Sync(const std::vector<std::vector<double>> & q,
                                                        const Eigen::Vector3d & nail_normal,
                                                        const MobilityOptParams & params)
{
  mbc_work_.q = q;
  rbd::forwardKinematics(mb_, mbc_work_);
  const auto active = buildActiveJointInfo(params);
  return computeObjectiveV2Internal(mbc_work_, nail_normal, params, active);
}

MobilityWorkerOutput MobilityOptimizerWorker::solveImpactPoseSync(const std::vector<std::vector<double>> & q_init,
                                                                  const Eigen::Vector3d & target_pos,
                                                                  const Eigen::Vector3d & nail_normal,
                                                                  const MobilityOptParams & params,
                                                                  int max_opt_iters)
{
  MobilityWorkerOutput out;
  const auto active = buildActiveJointInfo(params);

  mbc_work_.q = q_init;
  rbd::forwardKinematics(mb_, mbc_work_);
  out.current_metrics = computeMetricsInternal(mbc_work_, nail_normal, params, active);
  out.projected_grad_current = Eigen::VectorXd::Zero(mb_.nrDof());

  const auto t0 = std::chrono::high_resolution_clock::now();
  has_warm_q_star_ = false;
  warm_converged_ = false;
  runImpactOptimizationStep(q_init, target_pos, nail_normal, params, max_opt_iters, out);
  const auto t1 = std::chrono::high_resolution_clock::now();
  out.solve_time_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
  out.seq = 1;
  return out;
}

void MobilityOptimizerWorker::excludeRtCpu(int rt_cpu)
{
  if(rt_cpu >= 0)
  {
    rt_cpu_to_exclude_.store(rt_cpu, std::memory_order_release);
    cv_.notify_one();
  }
}

void MobilityOptimizerWorker::workerLoop()
{
#ifdef __linux__
  // Demote to SCHED_OTHER and exclude BOTH the RT CPU and its HyperThreading (SMT) siblings.
  demoteAndExcludeRtCpu(rt_cpu_to_exclude_.exchange(-1, std::memory_order_acq_rel));
#endif

  uint64_t seq = 0;

  while(worker_running_.load(std::memory_order_acquire))
  {
#ifdef __linux__
    const int req_rt_cpu = rt_cpu_to_exclude_.exchange(-1, std::memory_order_acq_rel);
    if(req_rt_cpu >= 0)
    {
      demoteAndExcludeRtCpu(req_rt_cpu);
    }
#endif
    WorkerInput in;
    {
      std::unique_lock<std::mutex> lock(input_mutex_);
      cv_.wait(lock, [this]() {
        return !worker_running_.load(std::memory_order_acquire) || has_new_input_ ||
               rt_cpu_to_exclude_.load(std::memory_order_acquire) >= 0;
      });
      if(!worker_running_.load(std::memory_order_acquire)) break;
      if(!has_new_input_) continue;
      in = std::move(input_snapshot_);
      has_new_input_ = false;
    }

    const auto t_loop_start = std::chrono::steady_clock::now();

    if(in.has_data && in.q_current.size() == mbc_work_.q.size())
    {
      try
      {
        const auto t_solve_start = std::chrono::high_resolution_clock::now();
        const int cur_read = read_idx_.load(std::memory_order_relaxed);
        const int next_write = 1 - cur_read;

        // Start from previous published snapshot so frozen fields (e.g. q_star during swing) are preserved
        MobilityWorkerOutput & out = buffers_[next_write];
        out = buffers_[cur_read];

        const auto active = buildActiveJointInfo(in.params);

        // 1. Evaluate current live metrics on cloned mbc_work_
        mbc_work_.q = in.q_current;
        rbd::forwardKinematics(mb_, mbc_work_);
        out.current_metrics = computeMetricsInternal(mbc_work_, in.nail_normal, in.params, active);

        // 2. If idle pre-swing alignment is active, compute nullspace-projected gradient N_task * grad(J_v2)
        out.projected_grad_current = Eigen::VectorXd::Zero(mb_.nrDof());
        if(in.compute_current_grad && !active.empty())
        {
          const sva::PTransformd X_0_head = X_b_head_ * mbc_work_.bodyPosW[hammer_body_idx_];
          const Eigen::Vector3d cur_p = X_0_head.translation();
          const Eigen::Vector3d cur_a = (X_0_head.rotation().transpose() * hammer_face_normal_local_).normalized();
          Eigen::MatrixXd J_task;
          Eigen::Matrix<double, 5, 1> e_task;
          Eigen::Vector3d p_dummy, a_dummy;
          computeHammerPoseAndTask(mbc_work_, cur_p, cur_a, active, J_task, e_task, p_dummy, a_dummy);
          const Eigen::MatrixXd N_task = computeNullspaceProjector(J_task);
          const Eigen::VectorXd grad_active = computeActiveGradientFD(mbc_work_, in.nail_normal, in.params, active);
          const Eigen::VectorXd proj_grad = N_task * grad_active;
          for(Eigen::Index k = 0; k < static_cast<Eigen::Index>(active.size()); ++k)
          {
            out.projected_grad_current(active[static_cast<size_t>(k)].dof_idx) = proj_grad(k);
          }
        }

        // 3. Optimize q*_impact at the full 3D nail contact pose (frozen during HammeringSwing)
        if(in.optimize_impact_pose)
        {
          runImpactOptimizationStep(in.q_current, in.target_pos, in.nail_normal, in.params, 12, out);
        }

        const auto t_solve_end = std::chrono::high_resolution_clock::now();
        out.solve_time_ms = std::chrono::duration<double, std::milli>(t_solve_end - t_solve_start).count();
        out.seq = ++seq;

        read_idx_.store(next_write, std::memory_order_release);
      }
      catch(const std::exception & e)
      {
        mc_rtc::log::error("[MobilityOptimizerWorker] Worker exception: {}", e.what());
      }
    }

    // Rate-limit worker loop to params.update_rate_hz (5-50 Hz)
    const double rate_hz = std::clamp(in.params.update_rate_hz, 5.0, 50.0);
    const auto period = std::chrono::duration<double>(1.0 / rate_hz);
    const auto elapsed = std::chrono::steady_clock::now() - t_loop_start;
    if(elapsed < period)
    {
      std::unique_lock<std::mutex> lock(input_mutex_);
      cv_.wait_for(lock, period - elapsed, [this]() {
        return !worker_running_.load(std::memory_order_acquire);
      });
    }
  }
}

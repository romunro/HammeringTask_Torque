#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

namespace rclcpp
{
class Node;
namespace executors
{
class SingleThreadedExecutor;
} // namespace executors
} // namespace rclcpp

struct HammerImuSample
{
  bool received = false;
  uint64_t seq = 0;
  double stamp_sec = 0.0;
  int64_t recv_steady_ns = 0;
  std::string frame_id;
  Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
  Eigen::Vector3d angular_velocity = Eigen::Vector3d::Zero();
  Eigen::Vector3d linear_acceleration = Eigen::Vector3d::Zero();
};

/**
 * @brief Non-blocking ROS2 subscriber for the hammer-mounted IMU (sensor_msgs/msg/Imu).
 *
 * - Never fails or throws if ROS2 or the target topic is unavailable.
 * - Uses a dedicated rclcpp::Node and background SingleThreadedExecutor thread
 *   demoted to SCHED_OTHER with RT CPU + HyperThreading siblings excluded.
 * - Subscribes with SensorDataQoS (BEST_EFFORT) so it connects to both
 *   BEST_EFFORT and RELIABLE publishers.
 * - Exposes a non-blocking latest() snapshot safe to call from the RT control loop.
 */
class HammerImuSubscriber
{
public:
  HammerImuSubscriber() = default;
  ~HammerImuSubscriber();

  HammerImuSubscriber(const HammerImuSubscriber &) = delete;
  HammerImuSubscriber & operator=(const HammerImuSubscriber &) = delete;

  /**
   * @brief Start listening on the given ROS2 IMU topic.
   * @return true if the ROS2 subscription was created, false if unavailable (non-fatal).
   */
  bool start(const std::string & topic);

  /** @brief Stop the background spinner and release ROS2 resources. */
  void stop();

  /** @brief Non-blocking RT hint to exclude the RT CPU and its HyperThreading (SMT) siblings. */
  void excludeRtCpu(int rt_cpu);

  /** @brief Whether the ROS2 subscription is active. */
  bool is_active() const { return active_.load(std::memory_order_acquire); }

  /** @brief Non-blocking read of the latest cached IMU sample (safe for RT thread). */
  void poll(HammerImuSample & out) const;

  /** @brief Age [ms] of a sample relative to the current steady clock (-1.0 if never received). */
  static double age_ms(const HammerImuSample & sample);

  const std::string & topic() const { return topic_; }

private:
  void spin_loop();

  std::string topic_;
  std::atomic<bool> active_{false};
  std::atomic<bool> stop_requested_{false};
  std::atomic<int> rt_cpu_to_exclude_{-1};

  mutable std::mutex sample_mtx_;
  HammerImuSample latest_sample_;

#ifdef HAMMER_HAS_ROS2_IMU
  std::shared_ptr<rclcpp::Node> node_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::shared_ptr<void> sub_;
  std::thread spin_thread_;
#endif
};

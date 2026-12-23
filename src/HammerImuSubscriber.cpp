#include "HammerImuSubscriber.h"

#include <mc_rtc/logging.h>

#ifdef HAMMER_HAS_ROS2_IMU
#  include <mc_rtc_ros/ros.h>
#  include <rclcpp/rclcpp.hpp>
#  include <sensor_msgs/msg/imu.hpp>
#endif

#ifdef __linux__
#  include <fstream>
#  include <pthread.h>
#  include <sched.h>
#  include <sstream>
#  include <unistd.h>
#endif

namespace
{
#ifdef __linux__
void demote_and_exclude_rt_cpu(const char * tag, int explicit_rt_cpu = -1)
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
      mc_rtc::log::info("[{}] Worker demoted to SCHED_OTHER (excluded RT CPU {} + SMT siblings [{}], "
                        "allowed {} of {} CPUs).",
                        tag, rt_cpu, siblings_str.empty() ? std::to_string(rt_cpu) : siblings_str,
                        CPU_COUNT(&new_set), ncpus);
    }
  }
}
#endif
} // namespace

HammerImuSubscriber::~HammerImuSubscriber()
{
  stop();
}

bool HammerImuSubscriber::start(const std::string & topic)
{
  stop();
  topic_ = topic;

#ifdef HAMMER_HAS_ROS2_IMU
  try
  {
    // Ensure ROS2 context is initialized via mc_rtc's ROSBridge without owning/spinning its shared node.
    auto bridge_node = mc_rtc::ROSBridge::get_node_handle();
    if(!bridge_node || !rclcpp::ok())
    {
      mc_rtc::log::warning("[HammerImuSubscriber] ROS2 is not available; skipping subscription to '{}'.", topic_);
      return false;
    }

    node_ = std::make_shared<rclcpp::Node>("hammer_imu_listener");

    // BEST_EFFORT (SensorDataQoS) is compatible with both BEST_EFFORT and RELIABLE ROS2 IMU publishers.
    auto qos = rclcpp::SensorDataQoS().keep_last(10);
    auto sub = node_->create_subscription<sensor_msgs::msg::Imu>(
        topic_, qos, [this](const sensor_msgs::msg::Imu::SharedPtr msg) {
          if(!msg) return;
          const int64_t now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                     std::chrono::steady_clock::now().time_since_epoch())
                                     .count();
          std::lock_guard<std::mutex> lock(sample_mtx_);
          latest_sample_.received = true;
          latest_sample_.seq += 1;
          latest_sample_.stamp_sec =
              static_cast<double>(msg->header.stamp.sec) + static_cast<double>(msg->header.stamp.nanosec) * 1e-9;
          latest_sample_.recv_steady_ns = now_ns;
          latest_sample_.frame_id = msg->header.frame_id;
          latest_sample_.orientation =
              Eigen::Quaterniond(msg->orientation.w, msg->orientation.x, msg->orientation.y, msg->orientation.z);
          latest_sample_.angular_velocity =
              Eigen::Vector3d(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z);
          latest_sample_.linear_acceleration =
              Eigen::Vector3d(msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z);
        });
    sub_ = sub;

    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);

    stop_requested_.store(false, std::memory_order_release);
    active_.store(true, std::memory_order_release);
    spin_thread_ = std::thread(&HammerImuSubscriber::spin_loop, this);

    mc_rtc::log::info("[HammerImuSubscriber] Subscribed to '{}' (SensorDataQoS).", topic_);
    return true;
  }
  catch(const std::exception & e)
  {
    mc_rtc::log::warning("[HammerImuSubscriber] Failed to subscribe to '{}': {}. Continuing without hammer IMU.",
                         topic_, e.what());
    stop();
    return false;
  }
#else
  mc_rtc::log::warning(
      "[HammerImuSubscriber] Built without ROS2 rclcpp/sensor_msgs; continuing without hammer IMU ('{}').", topic_);
  return false;
#endif
}

void HammerImuSubscriber::stop()
{
#ifdef HAMMER_HAS_ROS2_IMU
  stop_requested_.store(true, std::memory_order_release);
  if(executor_)
  {
    try
    {
      executor_->cancel();
    }
    catch(...)
    {
    }
  }
  if(spin_thread_.joinable())
  {
    spin_thread_.join();
  }
  if(executor_ && node_)
  {
    try
    {
      executor_->remove_node(node_);
    }
    catch(...)
    {
    }
  }
  sub_.reset();
  node_.reset();
  executor_.reset();
#endif
  active_.store(false, std::memory_order_release);
}

void HammerImuSubscriber::excludeRtCpu(int rt_cpu)
{
  if(rt_cpu >= 0)
  {
    rt_cpu_to_exclude_.store(rt_cpu, std::memory_order_release);
  }
}

void HammerImuSubscriber::spin_loop()
{
#ifdef HAMMER_HAS_ROS2_IMU
#  ifdef __linux__
  demote_and_exclude_rt_cpu("HammerImuSubscriber", rt_cpu_to_exclude_.exchange(-1, std::memory_order_acq_rel));
#  endif
  while(!stop_requested_.load(std::memory_order_acquire) && rclcpp::ok())
  {
#  ifdef __linux__
    const int req_rt_cpu = rt_cpu_to_exclude_.exchange(-1, std::memory_order_acq_rel);
    if(req_rt_cpu >= 0)
    {
      demote_and_exclude_rt_cpu("HammerImuSubscriber", req_rt_cpu);
    }
#  endif
    try
    {
      executor_->spin_some(std::chrono::milliseconds(5));
    }
    catch(const std::exception & e)
    {
      mc_rtc::log::warning("[HammerImuSubscriber] Executor error: {}", e.what());
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  active_.store(false, std::memory_order_release);
#endif
}

void HammerImuSubscriber::poll(HammerImuSample & out) const
{
  std::unique_lock<std::mutex> lock(sample_mtx_, std::try_to_lock);
  if(lock.owns_lock())
  {
    out = latest_sample_;
  }
}

double HammerImuSubscriber::age_ms(const HammerImuSample & sample)
{
  if(!sample.received)
  {
    return -1.0;
  }
  const int64_t now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                             std::chrono::steady_clock::now().time_since_epoch())
                             .count();
  return static_cast<double>(now_ns - sample.recv_steady_ns) * 1e-6;
}

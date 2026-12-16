#pragma once

/**
 * @file SimNailSensor.h
 * @brief RT-safe, header-only helper for reading the MuJoCo NailForceSensor (6-DOF)
 *        and computing alignment offsets in simulation.
 *
 * This module provides a clean interface to:
 *   1. Read the 6-DOF wrench from the simulated nail force sensor.
 *   2. Query the true nail tip pose from the robot's frame tree.
 *   3. Compute offset targets and XY error vectors for alignment feedback.
 *
 * All methods are const, allocation-free, and safe for real-time control loops.
 */

#include <mc_rbdyn/Robots.h>
#include <mc_rbdyn/Robot.h>
#include <mc_rbdyn/ForceSensor.h>
#include <SpaceVecAlg/SpaceVecAlg>

#include <string>

namespace hammer_alignment
{

/**
 * @brief RT-safe bridge for accessing the simulated nail force sensor and computing
 *        alignment quantities.
 *
 * Usage:
 *   SimNailSensorBridge bridge;
 *   sva::ForceVecd wrench;
 *   if(bridge.readWrench(robots, "nail", "NailForceSensor", wrench)) {
 *     // use wrench.force(), wrench.couple()
 *   }
 */
struct SimNailSensorBridge
{
  /**
   * @brief Read the 6-DOF wrench from a named force sensor on a robot.
   *
   * @param realRobots The Robots container (use controller.realRobots() or robots()).
   * @param nailRobotName Name of the robot owning the sensor (e.g., "nail").
   * @param sensorName Name of the force sensor (e.g., "NailForceSensor").
   * @param outWrench Output: the measured wrench in the sensor frame.
   * @return true if the robot and sensor exist and the wrench was read successfully.
   */
  bool readWrench(const mc_rbdyn::Robots & realRobots, const std::string & nailRobotName,
                  const std::string & sensorName, sva::ForceVecd & outWrench) const
  {
    if(!realRobots.hasRobot(nailRobotName))
    {
      return false;
    }
    const auto & robot = realRobots.robot(nailRobotName);
    if(!robot.hasForceSensor(sensorName))
    {
      return false;
    }
    outWrench = robot.forceSensor(sensorName).wrench();
    return true;
  }

  /**
   * @brief Get the world-frame pose of a named frame on the nail robot.
   *
   * Typically used to query "tip_of_nail" or another site attached to the nail body.
   *
   * @param realRobots The Robots container.
   * @param nailRobotName Name of the robot (e.g., "nail").
   * @param nailFrameName Name of the frame/site (e.g., "tip_of_nail").
   * @param outPose Output: the world-frame pose (position + orientation).
   * @return true if the robot and frame exist.
   */
  bool getTrueNailTipPose(const mc_rbdyn::Robots & realRobots, const std::string & nailRobotName,
                          const std::string & nailFrameName, sva::PTransformd & outPose) const
  {
    if(!realRobots.hasRobot(nailRobotName))
    {
      return false;
    }
    const auto & robot = realRobots.robot(nailRobotName);
    if(!robot.hasFrame(nailFrameName))
    {
      return false;
    }
    outPose = robot.frame(nailFrameName).position();
    return true;
  }

  /**
   * @brief Compute the offset target position by adding a simulated offset to the true nail position.
   *
   * This is used for deliberate off-center testing: the controller aims at
   * (trueNailPos + simOffset) while the ground truth remains at trueNailPos.
   *
   * @param trueNailPos The actual world-frame position of the nail tip.
   * @param simOffset The deliberate offset to inject (e.g., [0.005, -0.003, 0.0] for a 5mm X offset).
   * @return The adjusted target position.
   */
  Eigen::Vector3d computeOffsetTarget(const Eigen::Vector3d & trueNailPos, const Eigen::Vector3d & simOffset) const
  {
    return trueNailPos + simOffset;
  }

  /**
   * @brief Compute the XY error vector between a target position and the true nail position.
   *
   * Returns (target.xy - trueNail.xy), i.e., how far the controller is aiming from the true nail center.
   * A zero result means perfect alignment.
   *
   * @param targetPos The commanded/target world-frame position.
   * @param trueNailPos The actual world-frame position of the nail tip.
   * @return The 2D error vector in world XY (target - true).
   */
  Eigen::Vector2d computeTrueErrorXY(const Eigen::Vector3d & targetPos, const Eigen::Vector3d & trueNailPos) const
  {
    return targetPos.head<2>() - trueNailPos.head<2>();
  }
};

} // namespace hammer_alignment
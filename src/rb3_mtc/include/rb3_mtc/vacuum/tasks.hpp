#pragma once
#include <array>
#include <memory>
#include <string>

#include <moveit/task_constructor/task.h>
#include <rclcpp/rclcpp.hpp>

#include "rb3_mtc/vacuum/config.hpp"

namespace rb3_vacuum
{
using TaskPtr = std::unique_ptr<moveit::task_constructor::Task>;

// Whole chain in ONE task, used to validate the plan: CurrentState -> Connect -> approach + grasp IK -> attach package ->
// lift -> Connect -> lower + place IK -> detach -> retreat -> home. Suction is not a stage (MTC has no service stage).
TaskPtr createFullTask(const rclcpp::Node::SharedPtr& node, const Config& cfg, const std::string& object,
                       const std::string& zone, const std::array<double, 2>& offset);
// The same chain cut at the two suction events, each planned from the real robot state before it is executed:
TaskPtr createGraspTask(const rclcpp::Node::SharedPtr& node, const Config& cfg, const std::string& object);  // up to the grasp pose
TaskPtr createCarryTask(const rclcpp::Node::SharedPtr& node, const Config& cfg, const std::string& object,
                        const std::string& zone, const std::array<double, 2>& offset);  // attach, lift, move, lower onto the place pose
TaskPtr createReleaseTask(const rclcpp::Node::SharedPtr& node, const Config& cfg, const std::string& object);  // detach, retreat, home
}  // namespace rb3_vacuum

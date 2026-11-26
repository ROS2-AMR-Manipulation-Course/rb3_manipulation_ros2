#pragma once
#include <memory>
#include <string>

#include <moveit/task_constructor/task.h>
#include <rclcpp/rclcpp.hpp>

#include "rb3_mtc/gripper/config.hpp"

namespace rb3_mtc
{
using TaskPtr = std::unique_ptr<moveit::task_constructor::Task>;

// CurrentState -> MoveTo(home named state of the arm group)
TaskPtr createHomeTask(const rclcpp::Node::SharedPtr& node, const Config& cfg);

// CurrentState -> MoveTo(open) -> Connect -> Pick[ approach, IK grasp, allow collisions, close, attach, lift ]
TaskPtr createPickTask(const rclcpp::Node::SharedPtr& node, const Config& cfg, const std::string& object);

// Pick (above) -> Connect -> Place[ lower onto place.position, open, detach, retreat ] -> MoveTo(home)
TaskPtr createPickPlaceTask(const rclcpp::Node::SharedPtr& node, const Config& cfg, const std::string& object);
}  // namespace rb3_mtc

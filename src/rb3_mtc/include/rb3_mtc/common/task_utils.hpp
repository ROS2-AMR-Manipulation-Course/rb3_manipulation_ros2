#pragma once
// MTC setup shared by the gripper and the vacuum tasks.
#include <memory>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <moveit/task_constructor/solvers/pipeline_planner.h>
#include <moveit/task_constructor/task.h>
#include <rclcpp/rclcpp.hpp>

namespace rb3_mtc
{
using TaskPtr = std::unique_ptr<moveit::task_constructor::Task>;

// The origin of `frame` (identity orientation), used as IK frame.
geometry_msgs::msg::PoseStamped frameOrigin(const std::string& frame);

// An empty named task with the robot model loaded and the `group`, `eef` and `ik_frame` properties set.
TaskPtr newTask(const rclcpp::Node::SharedPtr& node, const std::string& name, const std::string& arm_group,
                const std::string& eef, const std::string& ik_frame);

std::shared_ptr<moveit::task_constructor::solvers::PipelinePlanner>
makePipelinePlanner(const rclcpp::Node::SharedPtr& node, const std::string& pipeline, const std::string& planner_id,
                    double velocity_scale, double acceleration_scale);
}  // namespace rb3_mtc

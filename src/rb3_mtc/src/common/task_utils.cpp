#include "rb3_mtc/common/task_utils.hpp"

namespace mtc = moveit::task_constructor;

namespace rb3_mtc
{
geometry_msgs::msg::PoseStamped frameOrigin(const std::string& frame)
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = frame;
  pose.pose.orientation.w = 1.0;
  return pose;
}

TaskPtr newTask(const rclcpp::Node::SharedPtr& node, const std::string& name, const std::string& arm_group,
                const std::string& eef, const std::string& ik_frame)
{
  auto task = std::make_unique<mtc::Task>();
  task->stages()->setName(name);
  task->loadRobotModel(node);
  task->setProperty("group", arm_group);
  task->setProperty("eef", eef);
  task->setProperty("ik_frame", frameOrigin(ik_frame));
  return task;
}

std::shared_ptr<mtc::solvers::PipelinePlanner> makePipelinePlanner(const rclcpp::Node::SharedPtr& node,
                                                                   const std::string& pipeline,
                                                                   const std::string& planner_id,
                                                                   double velocity_scale, double acceleration_scale)
{
  auto planner = std::make_shared<mtc::solvers::PipelinePlanner>(node, pipeline, planner_id);
  planner->setMaxVelocityScalingFactor(velocity_scale);
  planner->setMaxAccelerationScalingFactor(acceleration_scale);
  return planner;
}
}  // namespace rb3_mtc

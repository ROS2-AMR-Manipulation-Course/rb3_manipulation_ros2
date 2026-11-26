#include "rb3_mtc/gripper/tasks.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <moveit/task_constructor/solvers/cartesian_path.h>
#include <moveit/task_constructor/solvers/joint_interpolation.h>
#include <moveit/task_constructor/solvers/pipeline_planner.h>
#include <moveit/task_constructor/stages.h>
#include <moveit/task_constructor/stages/pick.h>
#include <moveit/task_constructor/stages/simple_grasp.h>
#include <moveit/task_constructor/stages/generate_place_pose.h>

namespace mtc = moveit::task_constructor;

namespace rb3_mtc
{
namespace
{
TaskPtr newTask(const rclcpp::Node::SharedPtr& node, const Config& cfg, const std::string& name)
{
  auto task = std::make_unique<mtc::Task>();
  task->stages()->setName(name);
  task->loadRobotModel(node);
  task->setProperty("group", cfg.arm_group);
  task->setProperty("eef", cfg.eef);
  geometry_msgs::msg::PoseStamped ik_frame;
  ik_frame.header.frame_id = cfg.ik_frame;
  ik_frame.pose.orientation.w = 1.0;
  task->setProperty("ik_frame", ik_frame);
  return task;
}

std::shared_ptr<mtc::solvers::PipelinePlanner> pipeline(const rclcpp::Node::SharedPtr& node, const Config& cfg)
{
  auto p = std::make_shared<mtc::solvers::PipelinePlanner>(node, cfg.pipeline, cfg.planner_id);
  p->setMaxVelocityScalingFactor(cfg.velocity_scale);
  p->setMaxAccelerationScalingFactor(cfg.acceleration_scale);
  return p;
}

std::shared_ptr<mtc::solvers::JointInterpolationPlanner> interpolation(const Config& cfg)
{
  auto p = std::make_shared<mtc::solvers::JointInterpolationPlanner>();
  p->setMaxVelocityScalingFactor(cfg.velocity_scale);
  p->setMaxAccelerationScalingFactor(cfg.acceleration_scale);
  return p;
}
}  // namespace

TaskPtr createHomeTask(const rclcpp::Node::SharedPtr& node, const Config& cfg)
{
  auto task = newTask(node, cfg, "home");
  task->add(std::make_unique<mtc::stages::CurrentState>("current"));
  auto move = std::make_unique<mtc::stages::MoveTo>("move to " + cfg.home_pose, interpolation(cfg));
  move->setGroup(cfg.arm_group);
  move->setGoal(cfg.home_pose);
  task->add(std::move(move));
  return task;
}

namespace
{
// Adds CurrentState, open gripper, Connect and the Pick container; returns the Pick stage.
mtc::Stage* addPick(mtc::Task& task_ref, const rclcpp::Node::SharedPtr& node, const Config& cfg, const std::string& object)
{
  auto* task = &task_ref;

  task->add(std::make_unique<mtc::stages::CurrentState>("current"));

  auto open = std::make_unique<mtc::stages::MoveTo>("open gripper", interpolation(cfg));
  open->setGroup(cfg.gripper_group);
  open->setGoal(cfg.open_pose);
  mtc::Stage* open_ptr = open.get();
  task->add(std::move(open));

  task->add(std::make_unique<mtc::stages::Connect>(
      "move to pick", mtc::stages::Connect::GroupPlannerVector{ { cfg.arm_group, pipeline(node, cfg) } }));

  // Grasp poses are generated about the object (z up); the IK frame is the gripper TCP turned upside down
  // (tool axis pointing down onto the object), shifted along the tool axis by grasp.z_offset.
  auto generator = std::make_unique<mtc::stages::GenerateGraspPose>("generate grasp pose");
  generator->setAngleDelta(cfg.angle_delta);
  generator->setPreGraspPose(cfg.open_pose);
  generator->setGraspPose(cfg.closed_pose);
  generator->setObject(object);
  generator->setMonitoredStage(open_ptr);

  auto grasp = std::make_unique<mtc::stages::SimpleGrasp>(std::move(generator), "grasp");
  geometry_msgs::msg::PoseStamped ik_frame;
  ik_frame.header.frame_id = cfg.ik_frame;
  ik_frame.pose.position.z = cfg.grasp_z_offset;
  ik_frame.pose.orientation.x = 1.0;  // 180 deg about x: tool axis -> down when the object frame is z-up
  ik_frame.pose.orientation.w = 0.0;  // C++ messages default w to 1, which would make (1,0,0,1) a 90 deg rotation
  grasp->setIKFrame(ik_frame);
  grasp->setMaxIKSolutions(static_cast<uint32_t>(cfg.max_ik_solutions));

  auto pick = std::make_unique<mtc::stages::Pick>(std::move(grasp), "pick");
  pick->setObject(object);
  pick->setEndEffector(cfg.eef);

  geometry_msgs::msg::TwistStamped approach;
  approach.header.frame_id = cfg.world_frame;
  approach.twist.linear.z = -1.0;
  pick->setApproachMotion(approach, cfg.approach_min, cfg.approach_max);
  geometry_msgs::msg::TwistStamped lift;
  lift.header.frame_id = cfg.world_frame;
  lift.twist.linear.z = 1.0;
  pick->setLiftMotion(lift, cfg.lift_min, cfg.lift_max);
  pick->cartesianSolver()->setMaxVelocityScalingFactor(cfg.velocity_scale);
  pick->cartesianSolver()->setMaxAccelerationScalingFactor(cfg.acceleration_scale);
  pick->cartesianSolver()->setStepSize(cfg.cartesian_step);
  mtc::Stage* pick_ptr = pick.get();
  task->add(std::move(pick));
  return pick_ptr;
}
}  // namespace

TaskPtr createPickTask(const rclcpp::Node::SharedPtr& node, const Config& cfg, const std::string& object)
{
  auto task = newTask(node, cfg, "pick " + object);
  addPick(*task, node, cfg, object);
  return task;
}

TaskPtr createPickPlaceTask(const rclcpp::Node::SharedPtr& node, const Config& cfg, const std::string& object)
{
  auto task = newTask(node, cfg, "pick and place " + object);
  mtc::Stage* pick = addPick(*task, node, cfg, object);

  task->add(std::make_unique<mtc::stages::Connect>(
      "move to place", mtc::stages::Connect::GroupPlannerVector{ { cfg.arm_group, pipeline(node, cfg) } }));

  geometry_msgs::msg::PoseStamped place_pose;
  place_pose.header.frame_id = cfg.world_frame;
  const auto slot = cfg.place_slots.find(object);
  const auto& target = slot != cfg.place_slots.end() ? slot->second : cfg.place_position;
  place_pose.pose.position.x = target[0];
  place_pose.pose.position.y = target[1];
  place_pose.pose.position.z = target[2];
  place_pose.pose.orientation.w = 1.0;
  auto generator = std::make_unique<mtc::stages::GeneratePlacePose>("generate place pose");
  generator->setObject(object);
  generator->setPose(place_pose);
  generator->setMonitoredStage(pick);

  auto ungrasp = std::make_unique<mtc::stages::SimpleUnGrasp>(std::move(generator), "ungrasp");
  auto place = std::make_unique<mtc::stages::Place>(std::move(ungrasp), "place");
  place->setObject(object);
  place->setEndEffector(cfg.eef);
  geometry_msgs::msg::TwistStamped down;
  down.header.frame_id = cfg.world_frame;
  down.twist.linear.z = -1.0;
  place->setPlaceMotion(down, cfg.place_down_min, cfg.place_down_max);
  geometry_msgs::msg::TwistStamped retreat;
  retreat.header.frame_id = cfg.world_frame;
  retreat.twist.linear.z = 1.0;
  place->setRetractMotion(retreat, cfg.retreat_min, cfg.retreat_max);
  place->cartesianSolver()->setMaxVelocityScalingFactor(cfg.velocity_scale);
  place->cartesianSolver()->setMaxAccelerationScalingFactor(cfg.acceleration_scale);
  place->cartesianSolver()->setStepSize(cfg.cartesian_step);
  task->add(std::move(place));

  if (cfg.return_home)
  {
    auto home = std::make_unique<mtc::stages::MoveTo>("return home", pipeline(node, cfg));
    home->setGroup(cfg.arm_group);
    home->setGoal(cfg.home_pose);
    task->add(std::move(home));
  }
  return task;
}
}  // namespace rb3_mtc

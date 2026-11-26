#include "rb3_vacuum_mtc/tasks.hpp"

#include <cmath>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <moveit/task_constructor/container.h>
#include <moveit/task_constructor/solvers/cartesian_path.h>
#include <moveit/task_constructor/solvers/pipeline_planner.h>
#include <moveit/task_constructor/stages/compute_ik.h>
#include <moveit/task_constructor/stages/connect.h>
#include <moveit/task_constructor/stages/current_state.h>
#include <moveit/task_constructor/stages/generate_pose.h>
#include <moveit/task_constructor/stages/modify_planning_scene.h>
#include <moveit/task_constructor/stages/move_relative.h>
#include <moveit/task_constructor/stages/move_to.h>

namespace mtc = moveit::task_constructor;

namespace rb3_vacuum
{
namespace
{
struct Builder
{
  rclcpp::Node::SharedPtr node;
  const Config& cfg;
  mtc::Task* task;

  std::shared_ptr<mtc::solvers::PipelinePlanner> pipeline() const
  {
    auto p = std::make_shared<mtc::solvers::PipelinePlanner>(node, cfg.pipeline, cfg.planner_id);
    p->setMaxVelocityScalingFactor(cfg.velocity_scale);
    p->setMaxAccelerationScalingFactor(cfg.acceleration_scale);
    return p;
  }

  geometry_msgs::msg::PoseStamped ikFrame() const
  {
    geometry_msgs::msg::PoseStamped f;
    f.header.frame_id = cfg.ik_frame;
    f.pose.orientation.w = 1.0;
    return f;
  }

  mtc::Stage* current()
  {
    auto s = std::make_unique<mtc::stages::CurrentState>("current");
    auto* p = s.get();
    task->add(std::move(s));
    return p;
  }

  void connect(const std::string& name)
  {
    task->add(std::make_unique<mtc::stages::Connect>(
        name, mtc::stages::Connect::GroupPlannerVector{ { cfg.arm_group, pipeline() } }));
  }

  // Straight world-z move of the tool (dir = -1 down, +1 up).
  std::unique_ptr<mtc::stages::MoveRelative> moveZ(const std::string& name, double dir, double mn, double mx)
  {
    auto cartesian = std::make_shared<mtc::solvers::CartesianPath>();
    cartesian->setMaxVelocityScalingFactor(cfg.velocity_scale);
    cartesian->setMaxAccelerationScalingFactor(cfg.acceleration_scale);
    cartesian->setStepSize(cfg.cartesian_step);
    auto s = std::make_unique<mtc::stages::MoveRelative>(name, cartesian);
    s->setGroup(cfg.arm_group);
    s->setIKFrame(ikFrame());
    s->setMinMaxDistance(mn, mx);
    geometry_msgs::msg::TwistStamped t;
    t.header.frame_id = cfg.world_frame;
    t.twist.linear.z = dir;
    s->setDirection(t);
    return s;
  }

  // One ComputeIK(GeneratePose) alternative per yaw; the tool z axis (cup axis) points down.
  std::unique_ptr<mtc::Alternatives> poseAlternatives(const std::string& name, mtc::Stage* monitored,
                                                      const std::array<double, 3>& p, double base_yaw,
                                                      const std::vector<double>& yaw_offsets) const
  {
    auto alt = std::make_unique<mtc::Alternatives>(name);
    int i = 0;
    for (const double off : yaw_offsets)
    {
      geometry_msgs::msg::PoseStamped pose;
      pose.header.frame_id = cfg.world_frame;
      pose.pose.position.x = p[0];
      pose.pose.position.y = p[1];
      pose.pose.position.z = p[2];
      const Eigen::Quaterniond q(Eigen::AngleAxisd(base_yaw + off, Eigen::Vector3d::UnitZ()) *
                                 Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitX()));
      pose.pose.orientation.x = q.x();
      pose.pose.orientation.y = q.y();
      pose.pose.orientation.z = q.z();
      pose.pose.orientation.w = q.w();
      auto gen = std::make_unique<mtc::stages::GeneratePose>(name + " yaw " + std::to_string(i));
      gen->setPose(pose);
      gen->setMonitoredStage(monitored);
      auto ik = std::make_unique<mtc::stages::ComputeIK>("IK " + name + " " + std::to_string(i++), std::move(gen));
      ik->setGroup(cfg.arm_group);
      ik->setEndEffector(cfg.eef);
      ik->setIKFrame(ikFrame());
      ik->setMaxIKSolutions(static_cast<uint32_t>(cfg.max_ik_solutions));
      ik->setMinSolutionDistance(cfg.min_ik_distance);
      ik->properties().configureInitFrom(mtc::Stage::INTERFACE, { "target_pose" });
      alt->add(std::move(ik));
    }
    return alt;
  }

  // CurrentState -> Connect -> [approach, grasp IK]
  void grasp(const Object& o, mtc::Stage* current_stage)
  {
    connect("move to grasp");
    auto c = std::make_unique<mtc::SerialContainer>("grasp " + o.name);
    c->add(moveZ("approach", -1.0, cfg.approach_min, cfg.approach_max));
    const std::array<double, 3> p{ o.position[0], o.position[1],
                                   o.position[2] + o.size[2] / 2.0 + cfg.grasp_z_offset };
    c->add(poseAlternatives("grasp pose", current_stage, p, o.yaw, cfg.grasp_yaws));
    task->add(std::move(c));
  }

  mtc::Stage* attach(const Object& o)
  {
    auto s = std::make_unique<mtc::stages::ModifyPlanningScene>("attach " + o.name);
    s->allowCollisions(o.name, cfg.tool_links, true);
    s->attachObject(o.name, cfg.attach_link);
    auto* p = s.get();
    task->add(std::move(s));
    return p;
  }

  // lift, Connect, [lower, place IK]
  void carry(const Object& o, const Zone& z, const std::array<double, 2>& off, mtc::Stage* attach_stage)
  {
    task->add(moveZ("lift", 1.0, cfg.lift_min, cfg.lift_max));
    connect("move to place");
    auto c = std::make_unique<mtc::SerialContainer>("place " + o.name + " in zone " + z.id);
    c->add(moveZ("lower", -1.0, cfg.lower_min, cfg.lower_max));
    const std::array<double, 3> p{ z.position[0] + off[0], z.position[1] + off[1],
                                   z.floor_z + cfg.drop_height + o.size[2] + cfg.grasp_z_offset };
    c->add(poseAlternatives("place pose", attach_stage, p, 0.0, cfg.place_yaws));
    task->add(std::move(c));
  }

  void release(const Object& o)
  {
    auto d = std::make_unique<mtc::stages::ModifyPlanningScene>("detach " + o.name);
    d->detachObject(o.name, cfg.attach_link);
    task->add(std::move(d));
    task->add(moveZ("retreat", 1.0, cfg.retreat_min, cfg.retreat_max));
    if (cfg.return_home)
    {
      auto home = std::make_unique<mtc::stages::MoveTo>("return home", pipeline());
      home->setGroup(cfg.arm_group);
      home->setGoal(cfg.home_pose);
      task->add(std::move(home));
    }
  }
};

TaskPtr newTask(const rclcpp::Node::SharedPtr& node, const Config& cfg, const std::string& name)
{
  auto task = std::make_unique<mtc::Task>();
  task->stages()->setName(name);
  task->loadRobotModel(node);
  task->setProperty("group", cfg.arm_group);
  task->setProperty("eef", cfg.eef);
  geometry_msgs::msg::PoseStamped f;
  f.header.frame_id = cfg.ik_frame;
  f.pose.orientation.w = 1.0;
  task->setProperty("ik_frame", f);
  return task;
}

const Object& object(const Config& cfg, const std::string& name)
{
  const auto it = cfg.objects.find(name);
  if (it == cfg.objects.end())
    throw std::runtime_error("unknown object '" + name + "'");
  return it->second;
}

const Zone& zone(const Config& cfg, const std::string& id)
{
  const auto it = cfg.zones.find(id);
  if (it == cfg.zones.end())
    throw std::runtime_error("unknown zone '" + id + "' (A|B|C|D)");
  return it->second;
}
}  // namespace

TaskPtr createFullTask(const rclcpp::Node::SharedPtr& node, const Config& cfg, const std::string& obj,
                       const std::string& zone_id, const std::array<double, 2>& offset)
{
  const auto& o = object(cfg, obj);
  auto task = newTask(node, cfg, "vacuum pick and place " + obj);
  Builder b{ node, cfg, task.get() };
  auto* cur = b.current();
  b.grasp(o, cur);
  auto* attach = b.attach(o);
  b.carry(o, zone(cfg, zone_id), offset, attach);
  b.release(o);
  return task;
}

TaskPtr createGraspTask(const rclcpp::Node::SharedPtr& node, const Config& cfg, const std::string& obj)
{
  const auto& o = object(cfg, obj);
  auto task = newTask(node, cfg, "vacuum grasp " + obj);
  Builder b{ node, cfg, task.get() };
  b.grasp(o, b.current());
  return task;
}

TaskPtr createCarryTask(const rclcpp::Node::SharedPtr& node, const Config& cfg, const std::string& obj,
                        const std::string& zone_id, const std::array<double, 2>& offset)
{
  const auto& o = object(cfg, obj);
  auto task = newTask(node, cfg, "vacuum carry " + obj);
  Builder b{ node, cfg, task.get() };
  b.current();
  auto* attach = b.attach(o);
  b.carry(o, zone(cfg, zone_id), offset, attach);
  return task;
}

TaskPtr createReleaseTask(const rclcpp::Node::SharedPtr& node, const Config& cfg, const std::string& obj)
{
  const auto& o = object(cfg, obj);
  auto task = newTask(node, cfg, "vacuum release " + obj);
  Builder b{ node, cfg, task.get() };
  b.current();
  b.release(o);
  return task;
}
}  // namespace rb3_vacuum

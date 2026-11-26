#include "rb3_mtc/common/scene_utils.hpp"

#include <cmath>

#include <geometry_msgs/msg/pose.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <shape_msgs/msg/solid_primitive.hpp>

namespace rb3_mtc
{
moveit_msgs::msg::CollisionObject makeBoxObject(const BoxSpec& spec)
{
  moveit_msgs::msg::CollisionObject obj;
  obj.id = spec.name;
  obj.header.frame_id = spec.frame;
  shape_msgs::msg::SolidPrimitive box;
  box.type = shape_msgs::msg::SolidPrimitive::BOX;
  box.dimensions = { spec.size[0], spec.size[1], spec.size[2] };
  geometry_msgs::msg::Pose pose;
  pose.position.x = spec.position[0];
  pose.position.y = spec.position[1];
  pose.position.z = spec.position[2];
  pose.orientation.z = std::sin(spec.yaw / 2.0);
  pose.orientation.w = std::cos(spec.yaw / 2.0);
  obj.primitives.push_back(box);
  obj.primitive_poses.push_back(pose);
  obj.operation = moveit_msgs::msg::CollisionObject::ADD;
  return obj;
}

bool addBoxes(const std::vector<BoxSpec>& specs)
{
  moveit::planning_interface::PlanningSceneInterface psi;
  std::vector<moveit_msgs::msg::CollisionObject> objs;
  for (const auto& s : specs)
    objs.push_back(makeBoxObject(s));
  return psi.applyCollisionObjects(objs);
}

void cleanScene(const std::vector<std::string>& names, const std::string& link)
{
  moveit::planning_interface::PlanningSceneInterface psi;
  const auto attached = psi.getAttachedObjects(names);  // only those that really are attached
  for (const auto& kv : attached)
  {
    moveit_msgs::msg::AttachedCollisionObject aco;
    aco.link_name = kv.second.link_name.empty() ? link : kv.second.link_name;
    aco.object.id = kv.first;
    aco.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
    psi.applyAttachedCollisionObject(aco);
  }
  psi.removeCollisionObjects(names);
}

void removeObjects(const std::vector<std::string>& names)
{
  moveit::planning_interface::PlanningSceneInterface psi;
  psi.removeCollisionObjects(names);
}
}  // namespace rb3_mtc

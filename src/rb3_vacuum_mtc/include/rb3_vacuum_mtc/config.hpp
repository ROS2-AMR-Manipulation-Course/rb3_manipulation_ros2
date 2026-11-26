#pragma once
// Parameters of the vacuum pick-and-place tasks: config/vacuum_task.yaml plus the generated warehouse scene
// (rb3_warehouse/config/warehouse_scene.yaml). Positions are in the MoveIt `world` frame (link0 at the origin).
#include <array>
#include <map>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

namespace rb3_vacuum
{
struct Box
{
  std::string name;
  std::array<double, 3> position, size;
  double yaw{ 0.0 };
};

struct Object : Box
{
  std::string kind;  // small | medium | large
  bool graspable{ false };
};

struct Zone
{
  std::string id;
  std::array<double, 3> position;  // bin centre at the table-top height (x, y used)
  double floor_z{ 0 }, rim_z{ 0 };
};

struct Config
{
  std::string arm_group, eef, ik_frame, world_frame, home_pose, pipeline, planner_id, attach_link, suction_service;
  std::vector<std::string> tool_links;
  bool suction{ true };  // call the suction service between the task segments
  double velocity_scale{ 0.3 }, acceleration_scale{ 0.3 }, cartesian_step{ 0.005 };
  int max_solutions{ 10 }, max_ik_solutions{ 8 };
  double min_ik_distance{ 0.3 };  // joint-space distance between IK solutions that count as different
  double timeout{ 30.0 };
  bool execute{ false };
  // grasp: tool-down pose at the top face centre, `z_offset` above it; yaw offsets relative to the package yaw
  double grasp_z_offset{ 0.004 }, approach_min{ 0.04 }, approach_max{ 0.10 };
  std::vector<double> grasp_yaws{ 0.0, 3.14159265358979 };
  double lift_min{ 0.10 }, lift_max{ 0.20 };
  // place: package bottom `drop_height` above the bin floor; the tool comes down `lower_*` m onto that pose
  double drop_height{ 0.04 }, lower_min{ 0.18 }, lower_max{ 0.28 };
  std::vector<double> place_yaws{ 0.0, 1.5707963267949, 3.14159265358979, -1.5707963267949 };
  double retreat_min{ 0.10 }, retreat_max{ 0.20 };
  bool return_home{ true };
  // offsets (x, y) of the n-th package of a kind inside its bin: two small packages share a bin, medium and large get the centre
  std::map<std::string, std::vector<std::array<double, 2>>> slots;
  std::vector<Box> obstacles;
  std::map<std::string, Object> objects;
  std::vector<std::string> object_order;
  std::map<std::string, std::string> zone_of_kind;
  std::map<std::string, Zone> zones;
};

Config loadConfig(const rclcpp::Node::SharedPtr& node);
}  // namespace rb3_vacuum

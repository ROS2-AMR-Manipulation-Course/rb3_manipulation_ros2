#pragma once
// All task parameters, read from ROS parameters (config/mtc_params.yaml). Nothing is hard-coded in the tasks.
#include <array>
#include <map>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "rb3_mtc/common/scene_utils.hpp"

namespace rb3_mtc
{
// Optional perception: replace the nominal object poses by poses measured from ArUco markers (rb3_aruco publishes
// the TF frames aruco_<id>). Off by default.
struct PerceptionConfig
{
  bool enabled{ false };
  std::string marker_frame_prefix{ "aruco_" };
  double timeout{ 20.0 };        // s to wait for every marker
  int samples{ 15 };             // distinct detections averaged per marker
  double max_age{ 1.0 };         // s: a marker frame older than this is stale (marker lost)
  double max_deviation{ 0.08 };  // m: reject a marker farther than this (x,y) from the nominal object position
  // false: objects rest on a known surface. z stays nominal and x,y come from intersecting the camera ray through the
  //         marker centre with the nominal top-face plane (the ray direction is accurate; the marker's size-based depth is not).
  // true:   take the full measured marker position.
  bool use_z{ false };
  bool use_yaw{ true };          // false: keep the objects at yaw 0 (only x, y are measured)
  std::string camera_frame{ "camera_color_optical_frame" };  // origin of the viewing ray (only used when use_z is false)
};

struct Config
{
  std::string arm_group, eef, gripper_group, ik_frame, world_frame;
  std::string open_pose, closed_pose, home_pose;
  std::string pipeline, planner_id;
  double velocity_scale{ 0.1 }, acceleration_scale{ 0.1 };
  double cartesian_step{ 0.005 };
  // grasp
  double angle_delta{ 1.5707963 };
  double grasp_z_offset{ 0.0 };  // IK frame offset along the tool axis (m)
  double approach_min{ 0.05 }, approach_max{ 0.12 }, lift_min{ 0.05 }, lift_max{ 0.12 };
  int max_ik_solutions{ 8 };
  int max_solutions{ 10 };
  double timeout{ 30.0 };
  bool introspection{ true };
  bool execute{ false };  // execute the best solution through move_group (Gazebo / fake hardware only)
  // place
  std::array<double, 3> place_position{ 0, 0, 0 };  // object centre when placed (identity orientation)
  double place_down_min{ 0.02 }, place_down_max{ 0.08 }, retreat_min{ 0.05 }, retreat_max{ 0.12 };
  bool return_home{ true };
  std::map<std::string, std::array<double, 3>> place_slots;  // per-object place position (optional, else place_position)
  // scene
  std::vector<BoxSpec> obstacles;                      // table etc.
  std::map<std::string, BoxSpec> objects;              // graspable objects by name
  std::vector<std::string> object_order;
  std::map<std::string, int> marker_ids;               // object -> ArUco id (only objects that have one)
  PerceptionConfig perception;
};

Config loadConfig(const rclcpp::Node::SharedPtr& node);
}  // namespace rb3_mtc

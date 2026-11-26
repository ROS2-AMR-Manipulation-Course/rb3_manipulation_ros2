#pragma once
// Planning-scene helpers: boxes described by plain parameters (no magic numbers in the tasks).
#include <array>
#include <string>
#include <vector>

#include <moveit_msgs/msg/collision_object.hpp>

namespace rb3_mtc
{
struct BoxSpec
{
  std::string name;
  std::string frame;               // frame of `position` (identity orientation)
  std::array<double, 3> position;  // box centre (m)
  std::array<double, 3> size;      // x, y, z extents (m)
  double yaw{ 0.0 };               // rotation about z (rad); 0 for the static scene boxes
};

moveit_msgs::msg::CollisionObject makeBoxObject(const BoxSpec& spec);

// Adds (or replaces) the boxes in the move_group planning scene. Returns false if the scene rejected them.
bool addBoxes(const std::vector<BoxSpec>& specs);

// Detaches (if attached to `link`) and removes the named objects, so a failed earlier run cannot leave them behind.
void cleanScene(const std::vector<std::string>& names, const std::string& link);

// Removes the named objects (attached or not) from the move_group planning scene.
void removeObjects(const std::vector<std::string>& names);
}  // namespace rb3_mtc

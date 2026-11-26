#pragma once
// Measures object poses from ArUco markers published as TF frames (aruco_<id>, by rb3_aruco).
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "rb3_mtc/gripper/config.hpp"

namespace rb3_mtc
{
// Waits (up to cfg.perception.timeout) until every listed object (that has a marker_id) has been seen cfg.perception.samples
// times, then overwrites that object's position (x, y and, if use_z, z) and yaw in cfg.objects with the averaged
// measurement, expressed in cfg.world_frame. Other objects are left unchanged. The object centre is the marker position moved half the object height
// down the marker's normal (the marker sits on the top face). Throws std::runtime_error if a marker is missing, tilted
// or farther than perception.max_deviation from the nominal position, or if a listed object has no marker_id.
void updateObjectsFromMarkers(const rclcpp::Node::SharedPtr& node, Config& cfg, const std::vector<std::string>& objects);
}  // namespace rb3_mtc

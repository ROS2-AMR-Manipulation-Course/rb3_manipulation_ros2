#include "rb3_mtc/gripper/config.hpp"

namespace rb3_mtc
{
namespace
{
template <typename T>
T get(const rclcpp::Node::SharedPtr& node, const std::string& name)
{
  if (!node->has_parameter(name))
    throw std::runtime_error("missing parameter '" + name + "' (see config/mtc_params.yaml)");
  return node->get_parameter(name).get_value<T>();
}

std::array<double, 3> vec3(const rclcpp::Node::SharedPtr& node, const std::string& name)
{
  const auto v = get<std::vector<double>>(node, name);
  if (v.size() != 3)
    throw std::runtime_error("parameter '" + name + "' must have 3 values");
  return { v[0], v[1], v[2] };
}

BoxSpec box(const rclcpp::Node::SharedPtr& node, const std::string& prefix, const std::string& name,
            const std::string& frame)
{
  return BoxSpec{ name, frame, vec3(node, prefix + ".position"), vec3(node, prefix + ".size") };
}
}  // namespace

Config loadConfig(const rclcpp::Node::SharedPtr& node)
{
  Config c;
  c.arm_group = get<std::string>(node, "arm_group");
  c.eef = get<std::string>(node, "eef");
  c.gripper_group = get<std::string>(node, "gripper_group");
  c.ik_frame = get<std::string>(node, "ik_frame");
  c.world_frame = get<std::string>(node, "world_frame");
  c.open_pose = get<std::string>(node, "open_pose");
  c.closed_pose = get<std::string>(node, "closed_pose");
  c.home_pose = get<std::string>(node, "home_pose");
  c.pipeline = get<std::string>(node, "pipeline");
  c.planner_id = get<std::string>(node, "planner_id");
  c.velocity_scale = get<double>(node, "velocity_scale");
  c.acceleration_scale = get<double>(node, "acceleration_scale");
  c.cartesian_step = get<double>(node, "cartesian_step");
  c.angle_delta = get<double>(node, "grasp.angle_delta");
  c.grasp_z_offset = get<double>(node, "grasp.z_offset");
  c.approach_min = get<double>(node, "grasp.approach_min");
  c.approach_max = get<double>(node, "grasp.approach_max");
  c.lift_min = get<double>(node, "grasp.lift_min");
  c.lift_max = get<double>(node, "grasp.lift_max");
  c.max_ik_solutions = static_cast<int>(get<int64_t>(node, "grasp.max_ik_solutions"));
  c.max_solutions = static_cast<int>(get<int64_t>(node, "max_solutions"));
  c.timeout = get<double>(node, "timeout");
  c.introspection = get<bool>(node, "introspection");
  c.execute = get<bool>(node, "execute");
  c.place_position = vec3(node, "place.position");
  c.place_down_min = get<double>(node, "place.down_min");
  c.place_down_max = get<double>(node, "place.down_max");
  c.retreat_min = get<double>(node, "place.retreat_min");
  c.retreat_max = get<double>(node, "place.retreat_max");
  c.return_home = get<bool>(node, "place.return_home");
  for (const auto& n : get<std::vector<std::string>>(node, "obstacles"))
    c.obstacles.push_back(box(node, "obstacle." + n, n, c.world_frame));
  for (const auto& n : get<std::vector<std::string>>(node, "objects"))
  {
    c.objects[n] = box(node, "object." + n, n, c.world_frame);
    c.object_order.push_back(n);
    if (node->has_parameter("place.slot." + n))
      c.place_slots[n] = vec3(node, "place.slot." + n);
    if (node->has_parameter("object." + n + ".marker_id"))
      c.marker_ids[n] = static_cast<int>(get<int64_t>(node, "object." + n + ".marker_id"));
  }
  if (node->has_parameter("perception.enabled"))
  {
    auto& p = c.perception;
    p.enabled = get<bool>(node, "perception.enabled");
    if (node->has_parameter("perception.marker_frame_prefix"))
      p.marker_frame_prefix = get<std::string>(node, "perception.marker_frame_prefix");
    if (node->has_parameter("perception.timeout"))
      p.timeout = get<double>(node, "perception.timeout");
    if (node->has_parameter("perception.samples"))
      p.samples = static_cast<int>(get<int64_t>(node, "perception.samples"));
    if (node->has_parameter("perception.max_age"))
      p.max_age = get<double>(node, "perception.max_age");
    if (node->has_parameter("perception.max_deviation"))
      p.max_deviation = get<double>(node, "perception.max_deviation");
    if (node->has_parameter("perception.camera_frame"))
      p.camera_frame = get<std::string>(node, "perception.camera_frame");
    if (node->has_parameter("perception.use_yaw"))
      p.use_yaw = get<bool>(node, "perception.use_yaw");
    if (node->has_parameter("perception.use_z"))
      p.use_z = get<bool>(node, "perception.use_z");
  }
  return c;
}
}  // namespace rb3_mtc

#include "rb3_mtc/vacuum/config.hpp"

namespace rb3_vacuum
{
namespace
{
template <typename T>
T need(const rclcpp::Node::SharedPtr& n, const std::string& name)
{
  if (!n->has_parameter(name))
    throw std::runtime_error("missing parameter '" + name + "' (config/vacuum_task.yaml, warehouse_scene.yaml)");
  return n->get_parameter(name).get_value<T>();
}
template <typename T>
T opt(const rclcpp::Node::SharedPtr& n, const std::string& name, const T& def)
{
  return n->has_parameter(name) ? n->get_parameter(name).get_value<T>() : def;
}
std::array<double, 3> vec3(const rclcpp::Node::SharedPtr& n, const std::string& name)
{
  const auto v = need<std::vector<double>>(n, name);
  if (v.size() != 3)
    throw std::runtime_error("parameter '" + name + "' must have 3 values");
  return { v[0], v[1], v[2] };
}
}  // namespace

Config loadConfig(const rclcpp::Node::SharedPtr& n)
{
  Config c;
  c.arm_group = need<std::string>(n, "arm_group");
  c.eef = need<std::string>(n, "eef");
  c.ik_frame = need<std::string>(n, "ik_frame");
  c.world_frame = need<std::string>(n, "world_frame");
  c.home_pose = need<std::string>(n, "home_pose");
  c.pipeline = need<std::string>(n, "pipeline");
  c.planner_id = need<std::string>(n, "planner_id");
  c.attach_link = need<std::string>(n, "attach_link");
  c.suction_service = need<std::string>(n, "suction_service");
  c.tool_links = need<std::vector<std::string>>(n, "tool_links");
  c.suction = need<bool>(n, "suction");
  c.velocity_scale = need<double>(n, "velocity_scale");
  c.acceleration_scale = need<double>(n, "acceleration_scale");
  c.cartesian_step = need<double>(n, "cartesian_step");
  c.box_gap = need<double>(n, "box_gap");
  c.block_margin = need<double>(n, "vision.cut_off_margin");
  if (!(c.box_gap >= 0.0 && c.box_gap <= 0.10))
    throw std::runtime_error("box_gap must be between 0 and 0.10 m");
  c.max_solutions = static_cast<int>(need<int64_t>(n, "max_solutions"));
  c.max_ik_solutions = static_cast<int>(need<int64_t>(n, "max_ik_solutions"));
  c.min_ik_distance = need<double>(n, "min_ik_distance");
  c.timeout = need<double>(n, "timeout");
  c.execute = need<bool>(n, "execute");
  c.grasp_z_offset = need<double>(n, "grasp.z_offset");
  c.approach_min = need<double>(n, "grasp.approach_min");
  c.approach_max = need<double>(n, "grasp.approach_max");
  c.grasp_yaws = need<std::vector<double>>(n, "grasp.yaws");
  c.lift_min = need<double>(n, "carry.lift_min");
  c.lift_max = need<double>(n, "carry.lift_max");
  c.drop_height = need<double>(n, "place.drop_height");
  c.lower_min = need<double>(n, "place.lower_min");
  c.lower_max = need<double>(n, "place.lower_max");
  c.place_yaws = need<std::vector<double>>(n, "place.yaws");
  c.retreat_min = need<double>(n, "place.retreat_min");
  c.retreat_max = need<double>(n, "place.retreat_max");
  c.return_home = need<bool>(n, "place.return_home");

  for (const auto& name : need<std::vector<std::string>>(n, "obstacles"))
  {
    const std::string p = "obstacle." + name;
    c.obstacles.push_back(Box{ name, vec3(n, p + ".position"), vec3(n, p + ".size"), need<double>(n, p + ".yaw") });
  }
  for (const auto& name : need<std::vector<std::string>>(n, "objects"))
  {
    const std::string p = "object." + name;
    Object o;
    o.name = name;
    o.position = vec3(n, p + ".position");
    o.size = vec3(n, p + ".size");
    o.yaw = need<double>(n, p + ".yaw");
    o.kind = need<std::string>(n, p + ".kind");
    o.graspable = opt<bool>(n, p + ".graspable", false);
    c.objects[name] = o;
    c.object_order.push_back(name);
  }
  for (const std::string k : { "small", "medium", "large" })
  {
    c.zone_of_kind[k] = need<std::string>(n, "zone_of_kind." + k);
    const auto v = need<std::vector<double>>(n, "place.slots." + k);
    if (v.empty() || v.size() % 2)
      throw std::runtime_error("place.slots." + k + " needs pairs of dx, dy");
    for (size_t i = 0; i < v.size(); i += 2)
      c.slots[k].push_back({ v[i], v[i + 1] });
  }
  for (const std::string id : { "A", "B", "C", "D" })
  {
    const std::string p = "zone." + id;
    c.zones[id] = Zone{ id, vec3(n, p + ".position"), need<double>(n, p + ".floor_z"), need<double>(n, p + ".rim_z") };
  }
  return c;
}
}  // namespace rb3_vacuum

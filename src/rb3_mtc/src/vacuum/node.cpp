// Vacuum pick-and-place in the rb3_sim warehouse cell. SIMULATION / FAKE HARDWARE ONLY (never the real robot).
// Needs move_group (rb3_moveit_config sim_moveit.launch.py world:=warehouse tool:=vacuum suction:=true, or demo.launch.py tool:=vacuum).
// Exit code: 0 ok, 2 no solution, 3 configuration error, 4 execution failed, 5 suction failed.
// task: pick_place (target_object -> its zone, or `zone` A|B|C|D) | pick_place_all (graspable packages in order).
#include <chrono>
#include <iostream>
#include <thread>

#include <geometry_msgs/msg/pose.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit_msgs/msg/collision_object.hpp>
#include <rclcpp/rclcpp.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include "rb3_mtc/vacuum/config.hpp"
#include "rb3_mtc/vacuum/tasks.hpp"

using namespace rb3_vacuum;

namespace
{
moveit_msgs::msg::CollisionObject makeBox(const Box& b, const std::string& frame)
{
  moveit_msgs::msg::CollisionObject o;
  o.id = b.name;
  o.header.frame_id = frame;
  shape_msgs::msg::SolidPrimitive s;
  s.type = shape_msgs::msg::SolidPrimitive::BOX;
  s.dimensions = { b.size[0], b.size[1], b.size[2] };
  geometry_msgs::msg::Pose p;
  p.position.x = b.position[0];
  p.position.y = b.position[1];
  p.position.z = b.position[2];
  p.orientation.z = std::sin(b.yaw / 2.0);
  p.orientation.w = std::cos(b.yaw / 2.0);
  o.primitives.push_back(s);
  o.primitive_poses.push_back(p);
  o.operation = moveit_msgs::msg::CollisionObject::ADD;
  return o;
}

void cleanScene(const std::vector<std::string>& names, const std::string& link)
{
  moveit::planning_interface::PlanningSceneInterface psi;
  for (const auto& kv : psi.getAttachedObjects(names))  // only those that really are attached
  {
    moveit_msgs::msg::AttachedCollisionObject aco;
    aco.link_name = kv.second.link_name.empty() ? link : kv.second.link_name;
    aco.object.id = kv.first;
    aco.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
    psi.applyAttachedCollisionObject(aco);
  }
  psi.removeCollisionObjects(names);
}

bool addBoxes(const std::vector<Box>& boxes, const std::string& frame)
{
  moveit::planning_interface::PlanningSceneInterface psi;
  std::vector<moveit_msgs::msg::CollisionObject> objs;
  for (const auto& b : boxes)
    objs.push_back(makeBox(b, frame));
  return psi.applyCollisionObjects(objs);
}

// Calls /vacuum/set_suction. Returns true on success; prints the node's message.
bool setSuction(const rclcpp::Node::SharedPtr& node, const Config& cfg, bool on)
{
  if (!cfg.suction)
  {
    std::cout << "SUCTION " << (on ? "on" : "off") << " skipped (suction:=false)" << std::endl;
    return true;
  }
  auto client = node->create_client<std_srvs::srv::SetBool>(cfg.suction_service);
  if (!client->wait_for_service(std::chrono::seconds(10)))
  {
    std::cerr << "ERROR: service " << cfg.suction_service << " not available" << std::endl;
    return false;
  }
  auto req = std::make_shared<std_srvs::srv::SetBool::Request>();
  req->data = on;
  auto fut = client->async_send_request(req);
  if (fut.wait_for(std::chrono::seconds(10)) != std::future_status::ready)
  {
    std::cerr << "ERROR: no answer from " << cfg.suction_service << std::endl;
    return false;
  }
  const auto res = fut.get();
  std::cout << "SUCTION " << (on ? "on" : "off") << " success=" << res->success << " message='" << res->message << "'"
            << std::endl;
  return res->success;
}
}  // namespace

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);
  auto node = std::make_shared<rclcpp::Node>("vacuum_mtc", options);
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor]() { executor.spin(); });

  int rc = 3;
  try
  {
    const auto cfg = loadConfig(node);
    const std::string mode = node->get_parameter("task").as_string();
    const std::string target = node->has_parameter("target_object") ? node->get_parameter("target_object").as_string() : "";
    const std::string zone_arg = node->has_parameter("zone") ? node->get_parameter("zone").as_string() : "";

    std::vector<std::string> names;
    std::vector<Box> scene = cfg.obstacles;
    for (const auto& n : cfg.object_order)
    {
      scene.push_back(cfg.objects.at(n));
      names.push_back(n);
    }
    for (const auto& b : cfg.obstacles)
      names.push_back(b.name);
    cleanScene(names, cfg.attach_link);
    if (!addBoxes(scene, cfg.world_frame))
      throw std::runtime_error("could not add the collision objects to the planning scene");

    auto zoneFor = [&](const Object& o) { return zone_arg.empty() ? cfg.zone_of_kind.at(o.kind) : zone_arg; };

    auto plan = [&](TaskPtr task, const std::string& label, const std::string& obj, int& fail_rc) -> bool {
      task->setTimeout(cfg.timeout);
      task->enableIntrospection(true);
      task->init();
      const auto ec = task->plan(static_cast<size_t>(cfg.max_solutions));
      const size_t n = task->numSolutions();
      std::cout << "RESULT task=" << label << " object=" << obj << " solutions=" << n << " error_code=" << ec.val << std::endl;
      if (n == 0)
      {
        std::cout << "FAILURE_EXPLANATION:" << std::endl;
        task->explainFailure(std::cout);
        fail_rc = 2;
        return false;
      }
      std::cout << "BEST_COST " << task->solutions().front()->cost() << std::endl;
      if (!cfg.execute)
        return true;
      const auto exec = task->execute(*task->solutions().front());
      std::cout << "EXECUTION task=" << label << " error_code=" << exec.val << std::endl;
      if (exec.val != moveit::core::MoveItErrorCode::SUCCESS)
      {
        fail_rc = 4;
        return false;
      }
      return true;
    };

    // One package. plan-only: the whole chain as ONE task. execute: three segments with the suction calls between.
    std::map<std::string, int> delivered;  // packages already in each zone (this run) -> slot in the bin
    auto slotOf = [&](const Object& o) {
      const auto& v = cfg.slots.at(o.kind);
      return v[static_cast<size_t>(delivered[zoneFor(o)]) % v.size()];
    };
    auto handle = [&](const std::string& obj) -> int {
      const auto& o = cfg.objects.at(obj);
      const std::string z = zoneFor(o);
      const auto off = slotOf(o);
      int fail = 0;
      std::cout << "PACKAGE " << obj << " (" << o.kind << ") -> zone " << z << " slot offset (" << off[0] << ", " << off[1] << ")" << std::endl;
      if (!cfg.execute)
        return plan(createFullTask(node, cfg, obj, z, off), "full", obj, fail) ? 0 : fail;
      if (!plan(createGraspTask(node, cfg, obj), "grasp", obj, fail))
        return fail;
      if (!setSuction(node, cfg, true))
      {
        setSuction(node, cfg, false);
        return 5;
      }
      if (!plan(createCarryTask(node, cfg, obj, z, off), "carry", obj, fail))
      {
        setSuction(node, cfg, false);  // never leave the package held after a failure
        return fail;
      }
      if (!setSuction(node, cfg, false))
        return 5;
      return plan(createReleaseTask(node, cfg, obj), "release", obj, fail) ? 0 : fail;
    };

    // After a package is delivered, put it into the bin of the scene (rest pose, yaw 0) as an obstacle for the next one.
    auto settleInScene = [&](const std::string& obj) {
      auto o = cfg.objects.at(obj);
      const auto& zn = cfg.zones.at(zoneFor(o));
      const auto off = slotOf(o);
      o.position = { zn.position[0] + off[0], zn.position[1] + off[1], zn.floor_z + o.size[2] / 2.0 + 0.002 };
      o.yaw = 0.0;
      cleanScene({ obj }, cfg.attach_link);
      addBoxes({ o }, cfg.world_frame);
    };

    if (mode == "pick_place")
    {
      if (!cfg.objects.count(target) || !cfg.objects.at(target).graspable)
        throw std::runtime_error("target_object '" + target + "' is not a graspable package");
      rc = handle(target);
    }
    else if (mode == "pick_place_all")
    {
      rc = 0;
      std::vector<std::string> done;
      for (const auto& n : cfg.object_order)
      {
        if (!cfg.objects.at(n).graspable)
          continue;
        rc = handle(n);
        if (rc != 0)
          break;
        done.push_back(n);
        settleInScene(n);
        ++delivered[zoneFor(cfg.objects.at(n))];
      }
      std::cout << "SEQUENCE placed=" << done.size() << " dry_run=" << (cfg.execute ? "false" : "true") << " order=[";
      for (size_t i = 0; i < done.size(); ++i)
        std::cout << (i ? "," : "") << done[i];
      std::cout << "]" << std::endl;
    }
    else
      throw std::runtime_error("unknown task '" + mode + "' (pick_place|pick_place_all)");

    if (node->has_parameter("keep_alive") && node->get_parameter("keep_alive").as_bool())
      std::this_thread::sleep_for(std::chrono::hours(24));
    if (node->has_parameter("remove_scene_on_exit") && node->get_parameter("remove_scene_on_exit").as_bool())
      cleanScene(names, cfg.attach_link);
  }
  catch (const std::exception& e)
  {
    std::cerr << "ERROR: " << e.what() << std::endl;
    rc = 3;
  }
  executor.cancel();
  spinner.join();
  rclcpp::shutdown();
  return rc;
}

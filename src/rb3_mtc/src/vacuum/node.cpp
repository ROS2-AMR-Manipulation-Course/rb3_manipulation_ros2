// Vacuum pick-and-place in the rb3_sim warehouse cell. SIMULATION / FAKE HARDWARE ONLY (never the real robot).
// Needs move_group (rb3_moveit_config sim_moveit.launch.py world:=warehouse tool:=vacuum suction:=true, or demo.launch.py tool:=vacuum).
// Exit code: 0 ok, 2 no solution, 3 configuration error, 4 execution failed, 5 suction failed,
//            6 camera data rejected or out of date.
// task: pick_place (target_object -> its zone, or `zone` A|B|C|D) | pick_place_all (graspable packages in order)
//       | pick_from_vision (the box the pick-zone stopper holds, measured by the camera; execute:=true is allowed in
//         simulation only: use_sim_time and suction must be on; docs/vacuum_mtc.md).
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <iostream>
#include <thread>

#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include "rb3_mtc/common/scene_utils.hpp"
#include "rb3_mtc/vacuum/config.hpp"
#include "rb3_mtc/vacuum/tasks.hpp"
#include "rb3_mtc/vacuum/cell_stop_watch.hpp"
#include "rb3_mtc/vacuum/vision_source.hpp"

using namespace rb3_vacuum;

namespace
{
rb3_mtc::BoxSpec toSpec(const Box& b, const std::string& frame)
{
  return { b.name, frame, b.position, b.size, b.yaw };
}

bool addBoxes(const std::vector<Box>& boxes, const std::string& frame)
{
  std::vector<rb3_mtc::BoxSpec> specs;
  for (const auto& b : boxes)
    specs.push_back(toSpec(b, frame));
  return rb3_mtc::addBoxes(specs);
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

void printBox(const char* label, const Object& o)
{
  char s[240];
  std::snprintf(s, sizeof(s), "%s %s class=%s position=(%.4f, %.4f, %.4f) size=(%.4f, %.4f, %.4f) yaw=%.4f", label,
                o.name.c_str(), o.kind.c_str(), o.position[0], o.position[1], o.position[2], o.size[0], o.size[1],
                o.size[2], o.yaw);
  std::cout << s << std::endl;
}

// Objects an earlier camera run may have left in the planning scene (it normally removes them itself).
std::vector<std::string> oldVisionObjects()
{
  moveit::planning_interface::PlanningSceneInterface psi;
  std::vector<std::string> names = psi.getKnownObjectNames();
  for (const auto& kv : psi.getAttachedObjects())
    names.push_back(kv.first);
  names.erase(std::remove_if(names.begin(), names.end(),
                             [](const std::string& n) { return n.rfind("vision_", 0) != 0; }),
              names.end());
  return names;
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
  // A cancel() that comes before spin() has started is lost and join() below would wait for ever (seen when the node
  // refuses its arguments at once on a busy CPU). So go on only when the executor really spins.
  while (!executor.is_spinning())
    std::this_thread::sleep_for(std::chrono::milliseconds(1));

  int rc = 3;
  try
  {
    auto cfg = loadConfig(node);
    const std::string mode = node->get_parameter("task").as_string();
    const std::string target = node->has_parameter("target_object") ? node->get_parameter("target_object").as_string() : "";
    const std::string zone_arg = node->has_parameter("zone") ? node->get_parameter("zone").as_string() : "";

    // Executing in simulation: nothing moves unless the cell's SOFTWARE stop (rb3_sim cell_stop.py; not an emergency
    // stop) is heard saying "ok". Checked between the motions; a motion that runs is cancelled by cell_stop itself.
    std::unique_ptr<CellStopWatch> cell_stop;
    if (cfg.execute && node->get_parameter("use_sim_time").as_bool())
    {
      cell_stop = std::make_unique<CellStopWatch>(node);
      const auto reason = cell_stop->waitForOk(std::chrono::seconds(5));
      if (!reason.empty())
      {
        std::cout << "CELL_STOP nothing started: " << reason << std::endl;
        executor.cancel();
        spinner.join();
        rclcpp::shutdown();
        return 7;
      }
    }

    // pick_from_vision: the belt packages of the scene file are replaced by what the camera sees; no fall-back.
    std::unique_ptr<VisionSource> vision;
    std::vector<std::string> replaced;
    int vision_id = 0;
    std::string vision_object;
    if (mode == "pick_from_vision")
    {
      // a guard against running this on hardware by mistake, not a safety function
      if (cfg.execute && !(node->get_parameter("use_sim_time").as_bool() && cfg.suction))
        throw std::runtime_error("pick_from_vision executes in simulation only: use_sim_time:=true and suction:=true");
      vision = std::make_unique<VisionSource>(node, cfg);
      // camera picks move more slowly than the other tasks (config vacuum_task.yaml vision section)
      for (const auto& [name, scale] : { std::make_pair("vision.velocity_scale", &cfg.velocity_scale),
                                         std::make_pair("vision.acceleration_scale", &cfg.acceleration_scale) })
      {
        const double value = node->get_parameter(name).as_double();
        if (!(value > 0.0 && value <= *scale))  // never faster than the general setting
          throw std::runtime_error(std::string(name) + " must be above 0 and not above the general setting");
        *scale = value;
      }
      std::cout << "VISION_SPEED velocity_scale=" << cfg.velocity_scale << " acceleration_scale=" << cfg.acceleration_scale
                << std::endl;
      const auto seen = vision->read();
      if (!seen.ok)
      {
        std::cout << "VISION_REJECTED " << seen.reason << std::endl;
        executor.cancel();  // the planning scene has not been touched
        spinner.join();
        rclcpp::shutdown();
        return 6;
      }
      vision_object = seen.target.name;
      vision_id = std::stoi(vision_object.substr(7));
      printBox("VISION_BOX", seen.target);
      std::vector<std::string> order;
      std::map<std::string, Object> objects;
      for (const auto& n : cfg.object_order)
      {
        if (cfg.objects.at(n).graspable)
          replaced.push_back(n);
        else
        {
          order.push_back(n);
          objects[n] = cfg.objects.at(n);
        }
      }
      for (const auto& o : seen.blocked)
        printBox("VISION_BLOCKED", o);
      for (const auto& o : seen.hidden)
        printBox("VISION_HIDDEN", o);
      std::vector<Object> from_camera = seen.others;
      from_camera.insert(from_camera.end(), seen.blocked.begin(), seen.blocked.end());
      from_camera.insert(from_camera.end(), seen.hidden.begin(), seen.hidden.end());
      from_camera.push_back(seen.target);
      for (const auto& o : from_camera)
      {
        if (o.name != vision_object && o.kind != "blocked")
          printBox("VISION_OBSTACLE", o);
        order.push_back(o.name);
        objects[o.name] = o;
      }
      cfg.object_order = order;
      cfg.objects = objects;
      for (const auto& n : oldVisionObjects())
        replaced.push_back(n);
    }

    std::vector<std::string> names;
    std::vector<Box> scene = cfg.obstacles;
    for (const auto& n : cfg.object_order)
    {
      scene.push_back(cfg.objects.at(n));
      names.push_back(n);
    }
    for (const auto& b : cfg.obstacles)
      names.push_back(b.name);
    auto stale = names;
    stale.insert(stale.end(), replaced.begin(), replaced.end());
    rb3_mtc::cleanScene(stale, cfg.attach_link);
    if (!addBoxes(scene, cfg.world_frame))
      throw std::runtime_error("could not add the collision objects to the planning scene");

    auto zoneFor = [&](const Object& o) { return zone_arg.empty() ? cfg.zone_of_kind.at(o.kind) : zone_arg; };

    // Camera picks: nothing moves and suction stays off once the stopper has left "holding". Checked between the motions
    // only: a motion already running is not interrupted.
    auto cellStopped = [&](const std::string& when) {
      const std::string reason = cell_stop ? cell_stop->blocked() : std::string();
      if (reason.empty())
        return false;
      std::cout << "CELL_STOP " << when << ": " << reason << std::endl;
      return true;
    };
    // After something failed: may suction be switched off as usual? Not after a software stop (the box would drop). The
    // stop is announced before the motion is cancelled; the wait covers a message still on its way.
    auto mayRelease = [&]() {
      if (!cell_stop)
        return true;
      std::this_thread::sleep_for(std::chrono::milliseconds(500));
      if (!cellStopped("suction is left as it is"))
        return true;
      return false;
    };

    auto mayMove = [&](const std::string& next) {
      if (cellStopped("before " + next))
        return false;
      if (!vision || vision->stillHolding(vision_id))
        return true;
      std::cout << "VISION_ABORT before " << next << ": the stopper left 'holding' or holds another box" << std::endl;
      return false;
    };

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
      if (!mayMove(label))
      {
        fail_rc = 6;
        return false;
      }
      const auto exec = task->execute(*task->solutions().front());
      std::cout << "EXECUTION task=" << label << " error_code=" << exec.val << std::endl;
      if (exec.val != moveit::core::MoveItErrorCode::SUCCESS)
      {
        if (cell_stop)
          std::this_thread::sleep_for(std::chrono::milliseconds(500));
        fail_rc = cellStopped("during " + label) ? 7 : 4;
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
    // Before each pick: the picked box at its real size, every other box (and camera block) grown by the planning gap.
    auto applyGap = [&](const std::string& target_name) {
      std::vector<Box> boxes;
      for (const auto& n : cfg.object_order)
      {
        const auto& each = cfg.objects.at(n);
        boxes.push_back(n == target_name ? each : withGap(each, cfg.box_gap, cfg.block_margin));
      }
      std::cout << "SCENE_GAP gap=" << cfg.box_gap << " target=" << target_name << " grown=" << boxes.size() - 1 << std::endl;
      return addBoxes(boxes, cfg.world_frame);
    };

    auto handle = [&](const std::string& obj) -> int {
      if (!applyGap(obj))
        throw std::runtime_error("could not update the collision objects in the planning scene");
      const auto& o = cfg.objects.at(obj);
      const std::string z = zoneFor(o);
      const auto off = slotOf(o);
      int fail = 0;
      std::cout << "PACKAGE " << obj << " (" << o.kind << ") -> zone " << z << " slot offset (" << off[0] << ", " << off[1] << ")" << std::endl;
      if (!cfg.execute)
        return plan(createFullTask(node, cfg, obj, z, off), "full", obj, fail) ? 0 : fail;
      if (!plan(createGraspTask(node, cfg, obj), "grasp", obj, fail))
        return fail;
      if (!mayMove("suction on"))
        return cellStopped("suction stays off") ? 7 : 6;
      if (!setSuction(node, cfg, true))
      {
        if (mayRelease())
          setSuction(node, cfg, false);
        return 5;
      }
      if (!plan(createCarryTask(node, cfg, obj, z, off), "carry", obj, fail))
      {
        if (mayRelease())
          setSuction(node, cfg, false);  // never leave the package held after a failure (except after a software stop)
        return fail;
      }
      if (cellStopped("suction is left on"))
        return 7;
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
      cfg.objects[obj] = o;  // it lies there now: applyGap() puts it back at this pose for the next pick
      rb3_mtc::cleanScene({ obj }, cfg.attach_link);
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
    else if (mode == "pick_from_vision")
    {
      std::string message;
      if (cfg.execute && !vision->setPickActive(true, message))
      {
        std::cout << "VISION_REJECTED could not lock the belt: " << message << std::endl;
        rc = 6;
      }
      else
      {
        rc = handle(vision_object);
        if (rc == 0 && !vision->stillHolding(vision_id))
        {
          std::cout << (cfg.execute ? "VISION_ABORT" : "VISION_PLAN_OUTDATED")
                    << " the stopper left 'holding' or holds another box" << std::endl;
          rc = 6;
        }
        if (cfg.execute && rc == 0 && !vision->setPickActive(false, message))
        {
          std::cout << "VISION_ABORT could not release the belt lock: " << message << std::endl;
          rc = 6;
        }
        if (cfg.execute && rc == 0)
          std::cout << "VISION_PICK_DONE " << vision_object << " delivered; belt unlocked (the belt stays stopped until "
                    << "/pick_zone/continue)" << std::endl;
        else if (cfg.execute)
          std::cout << "VISION_PICK_FAILED rc=" << rc << ": the belt stays locked. Check the arm and the box, then disable "
                    << "the stopper" << std::endl;
      }
    }
    else
      throw std::runtime_error("unknown task '" + mode + "' (pick_place|pick_place_all|pick_from_vision)");

    if (node->has_parameter("keep_alive") && node->get_parameter("keep_alive").as_bool())
      std::this_thread::sleep_for(std::chrono::hours(24));
    if (node->has_parameter("remove_scene_on_exit") && node->get_parameter("remove_scene_on_exit").as_bool())
      rb3_mtc::cleanScene(names, cfg.attach_link);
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

// Plans (and, in later sub-stages, executes) an MTC task on the move_group of the fake/Gazebo setup.
// Exit code: 0 = solution (and executed OK if execute is true), 2 = no solution, 3 = configuration/other error,
// 4 = execution failed. Modes: home, pick, pick_place, pick_place_all.
#include <iostream>
#include <thread>

#include <rclcpp/rclcpp.hpp>

#include "rb3_mtc/gripper/config.hpp"
#include "rb3_mtc/gripper/perception.hpp"
#include "rb3_mtc/common/scene_utils.hpp"
#include "rb3_mtc/gripper/tasks.hpp"

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);
  auto node = std::make_shared<rclcpp::Node>("rb3_mtc", options);
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor]() { executor.spin(); });

  int rc = 3;
  try
  {
    auto cfg = rb3_mtc::loadConfig(node);
    const std::string mode = node->get_parameter("task").as_string();
    const std::string object = node->has_parameter("target_object") ? node->get_parameter("target_object").as_string() : "";

    // Optional: use the ArUco-measured object poses instead of the nominal ones (before the scene is built).
    if (cfg.perception.enabled && mode != "home")
    {
      std::vector<std::string> measured;  // only the objects this task touches
      if (mode == "pick_place_all")
        measured = cfg.object_order;
      else
        measured.push_back(object);
      rb3_mtc::updateObjectsFromMarkers(node, cfg, measured);
    }

    std::vector<rb3_mtc::BoxSpec> scene = cfg.obstacles;
    for (const auto& n : cfg.object_order)
      scene.push_back(cfg.objects.at(n));
    std::vector<std::string> scene_names;
    for (const auto& s : scene)
      scene_names.push_back(s.name);
    rb3_mtc::cleanScene(scene_names, cfg.ik_frame);  // drop leftovers (attached or not) of an earlier run
    if (!rb3_mtc::addBoxes(scene))
      throw std::runtime_error("could not add the collision objects to the planning scene");

    // Plans one task, executes it if configured, prints the result. Returns 0 ok, 2 no solution, 4 execution failed.
    auto run = [&](rb3_mtc::TaskPtr task, const std::string& label, const std::string& obj) -> int {
      task->setTimeout(cfg.timeout);
      if (cfg.introspection)
        task->enableIntrospection(true);
      task->init();
      const auto ec = task->plan(static_cast<size_t>(cfg.max_solutions));
      const size_t n = task->numSolutions();
      std::cout << "RESULT task=" << label << " object=" << obj << " solutions=" << n << " error_code=" << ec.val
                << std::endl;
      if (n == 0)
      {
        std::cout << "FAILURE_EXPLANATION:" << std::endl;
        task->explainFailure(std::cout);
        return 2;
      }
      std::cout << "BEST_COST " << task->solutions().front()->cost() << std::endl;
      if (!cfg.execute)
        return 0;
      std::cout << "EXECUTING best solution (cost " << task->solutions().front()->cost() << ")" << std::endl;
      const auto exec = task->execute(*task->solutions().front());
      std::cout << "EXECUTION error_code=" << exec.val << std::endl;
      return exec.val == moveit::core::MoveItErrorCode::SUCCESS ? 0 : 4;
    };
    auto need_object = [&](const std::string& o) {
      if (!cfg.objects.count(o))
        throw std::runtime_error("target_object '" + o + "' is not in the 'objects' parameter");
    };

    if (mode == "home")
      rc = run(rb3_mtc::createHomeTask(node, cfg), mode, object);
    else if (mode == "pick")
    {
      need_object(object);
      rc = run(rb3_mtc::createPickTask(node, cfg, object), mode, object);
    }
    else if (mode == "pick_place")
    {
      need_object(object);
      rc = run(rb3_mtc::createPickPlaceTask(node, cfg, object), mode, object);
    }
    else if (mode == "pick_place_all")
    {
      // One pick_place task per object, in `objects` order. Stops at the first failure. After each object the scene
      // is updated so the placed object stays in its slot (as an obstacle) and is not reset to its start pose.
      // With execute=false this is a DRY RUN: every object is assumed to land in its slot.
      std::vector<std::string> placed;
      rc = 0;
      for (const auto& o : cfg.object_order)
      {
        rc = run(rb3_mtc::createPickPlaceTask(node, cfg, o), mode, o);
        if (rc != 0)
          break;
        placed.push_back(o);
        auto spec = cfg.objects.at(o);
        const auto slot = cfg.place_slots.find(o);
        spec.position = slot != cfg.place_slots.end() ? slot->second : cfg.place_position;
        rb3_mtc::cleanScene({ o }, cfg.ik_frame);
        if (!rb3_mtc::addBoxes({ spec }))
          throw std::runtime_error("could not move '" + o + "' to its slot in the planning scene");
      }
      std::cout << "SEQUENCE placed=" << placed.size() << "/" << cfg.object_order.size() << " dry_run="
                << (cfg.execute ? "false" : "true") << " order=[";
      for (size_t i = 0; i < placed.size(); ++i)
        std::cout << (i ? "," : "") << placed[i];
      std::cout << "]" << std::endl;
    }
    else
      throw std::runtime_error("unknown task '" + mode + "' (home|pick|pick_place|pick_place_all)");

    if (node->has_parameter("keep_alive") && node->get_parameter("keep_alive").as_bool())
      std::this_thread::sleep_for(std::chrono::hours(24));  // keep the solution visible in RViz
    if (node->has_parameter("remove_scene_on_exit") && node->get_parameter("remove_scene_on_exit").as_bool())
    {
      rb3_mtc::cleanScene(scene_names, cfg.ik_frame);
    }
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

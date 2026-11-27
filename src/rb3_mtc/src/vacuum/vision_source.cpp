#include "rb3_mtc/vacuum/vision_source.hpp"

#include <chrono>
#include <cmath>
#include <deque>
#include <mutex>
#include <optional>
#include <thread>

#include <rb3_vision_msgs/msg/tracked_box.hpp>
#include <rb3_vision_msgs/msg/tracked_box_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>

namespace rb3_vacuum
{
namespace
{
VisionBox convert(const rb3_vision_msgs::msg::TrackedBox& m)
{
  VisionBox b;
  const auto& det = m.detection;
  b.id = static_cast<int>(m.track_id);
  b.kind = det.results.empty() ? "unknown" : det.results.front().hypothesis.class_id;
  b.frame = det.header.frame_id;
  b.position = { det.bbox.center.position.x, det.bbox.center.position.y, det.bbox.center.position.z };
  b.size = { det.bbox.size.x, det.bbox.size.y, det.bbox.size.z };
  b.yaw = 2.0 * std::atan2(det.bbox.center.orientation.z, det.bbox.center.orientation.w);  // a rotation about z only
  b.stamp = rclcpp::Time(det.header.stamp).seconds();
  b.in_pick_zone = m.in_pick_zone;
  return b;
}
}  // namespace

struct VisionSource::Impl
{
  rclcpp::Node::SharedPtr node;
  VisionRules rules;
  std::map<std::string, std::array<double, 3>> nominal;
  double timeout{ 10.0 };

  std::mutex mutex;
  std::optional<std::string> state;
  std::optional<VisionBox> held;
  std::deque<VisionFrame> frames;  // only frames newer than the held measurement, received while holding
  bool accepted{ false }, lost{ false };  // after accepted data: has the state ever left "holding"?
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr lock_client;

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state_sub;
  rclcpp::Subscription<rb3_vision_msgs::msg::TrackedBox>::SharedPtr held_sub;
  rclcpp::Subscription<rb3_vision_msgs::msg::TrackedBoxArray>::SharedPtr frame_sub;
};

VisionSource::VisionSource(const rclcpp::Node::SharedPtr& node, const Config& cfg) : impl_(std::make_unique<Impl>())
{
  auto& s = *impl_;
  s.node = node;
  auto number = [&node](const std::string& name) {
    if (!node->has_parameter("vision." + name))
      throw std::runtime_error("missing parameter 'vision." + name + "' (config/vacuum_task.yaml)");
    return node->get_parameter("vision." + name).as_double();
  };
  s.rules.frame = node->get_parameter("vision.frame").as_string();
  s.rules.zone_x_min = number("zone_x_min");
  s.rules.zone_x_max = number("zone_x_max");
  s.rules.belt_z = number("belt_z");
  s.rules.belt_y_min = number("belt_y_min");
  s.rules.belt_y_max = number("belt_y_max");
  s.rules.bottom_tolerance = number("bottom_tolerance");
  s.rules.size_tolerance = number("size_tolerance");
  s.rules.clearance = number("clearance");
  s.rules.same_box_position = number("same_box_position");
  s.rules.same_box_size = number("same_box_size");
  s.rules.max_age = number("max_age");
  s.rules.end_visible_x = number("end_visible_x");
  s.rules.end_outer_x = number("end_outer_x");
  s.rules.cut_off_margin = number("cut_off_margin");
  s.rules.camera = { number("camera_x"), number("camera_y"), number("camera_z") };
  s.rules.shadow_gap = number("shadow_gap");
  s.rules.min_frames = static_cast<int>(node->get_parameter("vision.min_frames").as_int());
  s.timeout = number("timeout");
  for (const auto& kv : cfg.objects)
    if (kv.second.graspable)
      s.nominal[kv.second.kind] = kv.second.size;

  const auto latched = rclcpp::QoS(1).reliable().transient_local();
  s.state_sub = node->create_subscription<std_msgs::msg::String>(
      "/pick_zone/state", latched, [&s](const std_msgs::msg::String& m) {
        std::lock_guard<std::mutex> lock(s.mutex);
        if (m.data != "holding")
        {
          s.frames.clear();
          s.lost = s.lost || s.accepted;
        }
        s.state = m.data;
      });
  s.held_sub = node->create_subscription<rb3_vision_msgs::msg::TrackedBox>(
      "/pick_zone/box", latched, [&s](const rb3_vision_msgs::msg::TrackedBox& m) {
        std::lock_guard<std::mutex> lock(s.mutex);
        s.held = convert(m);
        s.frames.clear();
        s.lost = s.lost || s.accepted;
      });
  s.lock_client = node->create_client<std_srvs::srv::SetBool>("/pick_zone/set_pick_active");
  s.frame_sub = node->create_subscription<rb3_vision_msgs::msg::TrackedBoxArray>(
      "/vision/tracked_boxes", 10, [&s](const rb3_vision_msgs::msg::TrackedBoxArray& m) {
        std::lock_guard<std::mutex> lock(s.mutex);
        VisionFrame f;
        f.stamp = rclcpp::Time(m.header.stamp).seconds();
        if (!s.state || *s.state != "holding" || !s.held || f.stamp <= s.held->stamp)
          return;
        for (const auto& item : m.boxes)
          f.boxes.push_back(convert(item));
        for (const auto& c : m.cut_off)
          f.cut_off.push_back({ c.x_min, c.x_max, c.y_min, c.y_max, c.z_max });
        for (const auto& c : m.unrecognised)
          f.unrecognised.push_back({ c.x_min, c.x_max, c.y_min, c.y_max, c.z_max });
        s.frames.push_back(f);
        while (static_cast<int>(s.frames.size()) > s.rules.min_frames)
          s.frames.pop_front();
      });
}

VisionSource::~VisionSource() = default;

VisionDecision VisionSource::read()
{
  auto& s = *impl_;
  const auto start = std::chrono::steady_clock::now();
  auto elapsed = [&start]() { return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count(); };
  while (rclcpp::ok() && elapsed() < s.timeout)
  {
    {
      std::lock_guard<std::mutex> lock(s.mutex);
      if (s.held && static_cast<int>(s.frames.size()) >= s.rules.min_frames && s.node->now().nanoseconds() > 0)
        break;
      if (s.state && *s.state != "holding" && elapsed() > 2.0)  // not going to become a pick: say so soon
        break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  std::lock_guard<std::mutex> lock(s.mutex);
  const auto decision = checkVision(s.rules, s.nominal, s.state.value_or("no state received"),
                                    s.held ? &*s.held : nullptr, { s.frames.begin(), s.frames.end() },
                                    s.node->now().seconds());
  s.accepted = decision.ok;
  s.lost = false;
  return decision;
}

bool VisionSource::stillHolding(int id)
{
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return !impl_->lost && impl_->state && *impl_->state == "holding" && impl_->held && impl_->held->id == id;
}

bool VisionSource::setPickActive(bool active, std::string& message)
{
  auto& client = impl_->lock_client;
  if (!client->wait_for_service(std::chrono::seconds(5)))
  {
    message = "no service /pick_zone/set_pick_active";
    return false;
  }
  auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
  request->data = active;
  auto future = client->async_send_request(request);
  if (future.wait_for(std::chrono::seconds(5)) != std::future_status::ready)
  {
    message = "no answer from /pick_zone/set_pick_active";
    return false;
  }
  const auto response = future.get();
  message = response->message;
  return response->success;
}
}  // namespace rb3_vacuum

#pragma once
// Listens to the cell's SOFTWARE stop signal (/cell/stop_state from rb3_sim cell_stop.py). Simulation only; this is NOT
// an emergency stop. No signal, or one older than the timeout, counts as stopped.
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

namespace rb3_vacuum
{
class CellStopWatch
{
public:
  explicit CellStopWatch(const rclcpp::Node::SharedPtr& node)
  {
    sub_ = node->create_subscription<std_msgs::msg::String>(
        "/cell/stop_state", rclcpp::QoS(10), [this](const std_msgs::msg::String& m) {
          const std::lock_guard<std::mutex> lock(mutex_);
          state_ = m.data;
          heard_ = std::chrono::steady_clock::now();
        });
  }

  // Why nothing may move now, or "" if it may.
  std::string blocked()
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (state_.empty() || std::chrono::steady_clock::now() - heard_ > std::chrono::seconds(1))
      return "no signal from the software stop (cell_stop)";
    return state_ == "ok" ? std::string() : state_;
  }

  // Waits (real time) for the signal to say "ok". A stop that is heard is returned at once.
  std::string waitForOk(std::chrono::milliseconds limit)
  {
    const auto end = std::chrono::steady_clock::now() + limit;
    while (rclcpp::ok() && std::chrono::steady_clock::now() < end)
    {
      const auto reason = blocked();
      if (reason.empty() || reason.rfind("stopped", 0) == 0)
        return reason;
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return blocked();
  }

private:
  std::mutex mutex_;
  std::string state_;
  std::chrono::steady_clock::time_point heard_{};
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_;
};
}  // namespace rb3_vacuum

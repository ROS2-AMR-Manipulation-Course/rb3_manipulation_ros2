#pragma once
// Reads the pick-zone stopper (/pick_zone/state, /pick_zone/box) and the tracker (/vision/tracked_boxes) and applies
// checkVision() (vision_input.hpp). It commands neither the belt nor the arm; the one thing it asks of the stopper is the
// pick lock (/pick_zone/set_pick_active), which only makes the stopper refuse "continue".
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "rb3_mtc/vacuum/vision_input.hpp"

namespace rb3_vacuum
{
class VisionSource
{
public:
  // The node must already be spinning. Parameters: vision.* (config/vacuum_task.yaml).
  VisionSource(const rclcpp::Node::SharedPtr& node, const Config& cfg);
  ~VisionSource();
  VisionDecision read();          // waits (at most vision.timeout real seconds) for a held box and live frames
  // The state has not left "holding" (not even briefly) since read() accepted the data, and the held box is still `id`.
  bool stillHolding(int id);
  bool setPickActive(bool active, std::string& message);  // false (with the reason) if the stopper refuses or is gone

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace rb3_vacuum

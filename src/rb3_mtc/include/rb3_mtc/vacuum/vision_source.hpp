#pragma once
// Reads the pick-zone stopper (/pick_zone/state, /pick_zone/box) and the tracker (/vision/tracked_boxes) and applies
// checkVision() (vision_input.hpp). It only listens: it commands neither the belt nor the arm.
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
  bool stillHolding(int id);      // state still "holding" and the held box still `id`

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace rb3_vacuum

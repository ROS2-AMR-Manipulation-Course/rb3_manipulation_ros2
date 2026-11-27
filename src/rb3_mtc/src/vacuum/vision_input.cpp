#include "rb3_mtc/vacuum/vision_input.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace rb3_vacuum
{
namespace
{
std::string fmt(const char* f, double a, double b = 0.0)
{
  char s[160];
  std::snprintf(s, sizeof(s), f, a, b);
  return s;
}

bool finite(const VisionBox& b)
{
  for (const double v : { b.position[0], b.position[1], b.position[2], b.size[0], b.size[1], b.size[2], b.yaw, b.stamp })
    if (!std::isfinite(v))
      return false;
  return b.size[0] > 0.0 && b.size[1] > 0.0 && b.size[2] > 0.0;
}

bool sameBox(const VisionRules& r, const VisionBox& a, const VisionBox& b)
{
  double d2 = 0.0;
  for (int i = 0; i < 3; ++i)
  {
    d2 += std::pow(a.position[i] - b.position[i], 2);
    if (std::abs(a.size[i] - b.size[i]) > r.same_box_size)
      return false;
  }
  return std::sqrt(d2) <= r.same_box_position;
}

// The scene box: measured size and pose, bottom `clearance` above the belt (a box exactly on it counts as a collision).
Object toObject(const VisionRules& r, const VisionBox& b)
{
  Object o;
  o.name = "vision_" + std::to_string(b.id);
  o.kind = b.kind;
  o.size = b.size;
  o.position = { b.position[0], b.position[1], r.belt_z + b.size[2] / 2.0 + r.clearance };
  o.yaw = b.yaw;
  return o;
}
}  // namespace

VisionDecision checkVision(const VisionRules& r, const std::map<std::string, std::array<double, 3>>& nominal,
                           const std::string& state, const VisionBox* held, const std::vector<VisionFrame>& frames,
                           double now)
{
  VisionDecision d;
  auto reject = [&d](const std::string& why) {
    d.ok = false;
    d.reason = why;
    d.others.clear();
    return d;
  };
  if (state != "holding")
    return reject("the stopper is not holding a box (state '" + state + "')");
  if (!held)
    return reject("no held box received");
  if (!finite(*held))
    return reject("the held box has invalid numbers");
  if (held->frame != r.frame)
    return reject("the held box is in frame '" + held->frame + "', expected '" + r.frame + "'");
  const auto size = nominal.find(held->kind);
  if (size == nominal.end())
    return reject("box class '" + held->kind + "' is not known: waiting for the operator");
  for (int i = 0; i < 3; ++i)
    if (std::abs(held->size[i] - size->second[i]) > r.size_tolerance)
      return reject("measured size does not fit class '" + held->kind + "'" +
                    fmt(" (%.3f m, nominal %.3f m)", held->size[i], size->second[i]));
  if (!held->in_pick_zone)
    return reject("the held box is not marked as inside the pick zone");
  const double c = std::abs(std::cos(held->yaw)), s = std::abs(std::sin(held->yaw));
  const double hx = c * held->size[0] / 2.0 + s * held->size[1] / 2.0;
  const double hy = s * held->size[0] / 2.0 + c * held->size[1] / 2.0;
  if (held->position[0] - hx < r.zone_x_min || held->position[0] + hx > r.zone_x_max)
    return reject(fmt("the box is not completely inside the pick zone (x %.3f, half length %.3f)", held->position[0], hx));
  if (held->position[1] - hy < r.belt_y_min || held->position[1] + hy > r.belt_y_max)
    return reject(fmt("the box is not completely between the guide rails (y %.3f, half width %.3f)", held->position[1], hy));
  const double bottom = held->position[2] - held->size[2] / 2.0;
  if (std::abs(bottom - r.belt_z) > r.bottom_tolerance)
    return reject(fmt("the box does not stand on the belt (bottom at %.3f m, belt at %.3f m)", bottom, r.belt_z));

  if (static_cast<int>(frames.size()) < r.min_frames)
    return reject(fmt("only %.0f camera frames, need %.0f", static_cast<double>(frames.size()), r.min_frames));
  if (std::abs(now - frames.back().stamp) > r.max_age)
    return reject(fmt("camera data is not current (newest frame %.2f s from now)", now - frames.back().stamp));

  std::map<int, VisionBox> others;  // union over the frames (a detection may drop out for a frame), newest pose wins
  double previous = held->stamp;
  for (const auto& f : frames)
  {
    if (f.stamp <= previous)
      return reject("camera frames are older than the held measurement or out of order");
    previous = f.stamp;
    bool seen = false;
    for (const auto& b : f.boxes)
    {
      if (!finite(b) || b.frame != r.frame)
        return reject("a camera frame has an invalid box");
      if (b.id == held->id)
      {
        if (!sameBox(r, *held, b))
          return reject("the held box has moved or changed since it was measured");
        seen = true;
      }
      else
        others[b.id] = b;
    }
    if (!seen)
      return reject("the held box is missing from a camera frame");
  }
  for (const auto& kv : others)
    d.others.push_back(toObject(r, kv.second));
  d.target = toObject(r, *held);
  d.target.graspable = true;
  d.ok = true;
  return d;
}
}  // namespace rb3_vacuum

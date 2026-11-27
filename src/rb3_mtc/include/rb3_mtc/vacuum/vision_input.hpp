#pragma once
// Checks camera measurements before they may be used for picking, and turns them into planning-scene boxes.
// No ROS: plain data in, a decision out. Rule: when in doubt, reject. There is no fall-back to the nominal scene poses.
#include <array>
#include <string>
#include <vector>

#include "rb3_mtc/vacuum/config.hpp"

namespace rb3_vacuum
{
struct VisionBox
{
  int id{ 0 };
  std::string kind;                     // class from the detector: small | medium | large | unknown
  std::string frame;                    // frame of `position`
  std::array<double, 3> position{}, size{};  // centre; length, width, height
  double yaw{ 0.0 };                    // of the length side
  double stamp{ 0.0 };                  // camera image time (s)
  bool in_pick_zone{ false };
};

// Visible bounds of something the camera sees only partly (it is not in `boxes`).
struct VisionCutOff
{
  double x_min{ 0.0 }, x_max{ 0.0 }, y_min{ 0.0 }, y_max{ 0.0 }, z_max{ 0.0 };
};

struct VisionFrame
{
  double stamp{ 0.0 };
  std::vector<VisionBox> boxes;
  std::vector<VisionCutOff> cut_off;
};

struct VisionRules
{
  std::string frame{ "link0" };         // detector frame; it is the MoveIt `world` frame (link0 at the origin)
  double zone_x_min{ -0.25 }, zone_x_max{ 0.25 };
  double belt_z{ 0.55 };                // belt surface
  double belt_y_min{ 0.47 }, belt_y_max{ 0.93 };  // between the guide rails
  double bottom_tolerance{ 0.02 };      // measured box bottom against the belt surface
  double size_tolerance{ 0.025 };       // against the nominal size of the class, per side
  double clearance{ 0.002 };            // boxes are put this far above the belt in the planning scene
  double same_box_position{ 0.01 }, same_box_size{ 0.015 };  // held measurement against the live frames
  double max_age{ 1.0 };                // s between the newest frame and now
  int min_frames{ 5 };
  // The belt ends: from end_visible_x outwards the camera cannot see a tall box completely, so that space is always
  // blocked, up to end_outer_x (a box may hang over the belt end). A cut-off object extends its end's block inwards.
  double end_visible_x{ 0.65 }, end_outer_x{ 0.92 };
  double cut_off_margin{ 0.01 };
};

struct VisionDecision
{
  bool ok{ false };
  std::string reason;                   // why it was rejected
  Object target;                        // name vision_<id>
  std::vector<Object> others;           // every other box seen in the frames: obstacles only
  std::vector<Object> blocked;          // two blocks over the belt ends (vision_end_neg, vision_end_pos): obstacles only
};

// `nominal`: class -> size (length, width, height). `frames`: recent consecutive detector frames, oldest first, all taken
// while the state was "holding" and the arm had not started to move. `now`: current time on the frames' clock.
VisionDecision checkVision(const VisionRules& rules, const std::map<std::string, std::array<double, 3>>& nominal,
                           const std::string& state, const VisionBox* held, const std::vector<VisionFrame>& frames,
                           double now);
}  // namespace rb3_vacuum

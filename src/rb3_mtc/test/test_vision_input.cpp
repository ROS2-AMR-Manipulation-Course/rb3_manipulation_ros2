// checkVision on made-up camera data: the good case and every reason to reject. No ROS graph.
#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "rb3_mtc/vacuum/vision_input.hpp"

using namespace rb3_vacuum;

namespace
{
const std::map<std::string, std::array<double, 3>> NOMINAL{ { "small", { 0.15, 0.15, 0.15 } },
                                                            { "medium", { 0.25, 0.20, 0.20 } },
                                                            { "large", { 0.35, 0.25, 0.25 } } };
VisionBox makeBox(int id, double x, double stamp, const std::string& kind = "medium")
{
  VisionBox b;
  b.id = id;
  b.kind = kind;
  b.frame = "link0";
  b.size = NOMINAL.count(kind) ? NOMINAL.at(kind) : std::array<double, 3>{ 0.3, 0.3, 0.3 };
  b.position = { x, 0.70, 0.55 + b.size[2] / 2.0 };
  b.yaw = 0.1;
  b.stamp = stamp;
  b.in_pick_zone = true;
  return b;
}

struct Case
{
  VisionRules rules;
  std::string state{ "holding" };
  VisionBox held{ makeBox(7, 0.01, 10.0) };
  std::vector<VisionFrame> frames;
  double now{ 10.8 };
  Case()
  {
    for (int k = 1; k <= 5; ++k)
      frames.push_back({ 10.0 + 0.14 * k, { makeBox(7, 0.01, 10.0 + 0.14 * k) } });
  }
  void setHeld(const VisionBox& b)  // and show the same box in every frame
  {
    held = b;
    for (auto& f : frames)
      f.boxes[0] = b;
  }
  VisionDecision run(bool with_held = true) const
  {
    return checkVision(rules, NOMINAL, state, with_held ? &held : nullptr, frames, now);
  }
};

void expectRejected(const VisionDecision& d, const std::string& part)
{
  EXPECT_FALSE(d.ok);
  EXPECT_NE(d.reason.find(part), std::string::npos) << d.reason;
}
}  // namespace

TEST(VisionInput, goodBoxIsAcceptedWithClearanceAndItsOwnName)
{
  const auto d = Case().run();
  ASSERT_TRUE(d.ok) << d.reason;
  EXPECT_EQ(d.target.name, "vision_7");
  EXPECT_TRUE(d.target.graspable);
  EXPECT_DOUBLE_EQ(d.target.position[2], 0.55 + 0.10 + 0.002);
  EXPECT_DOUBLE_EQ(d.target.yaw, 0.1);
  EXPECT_TRUE(d.others.empty());
}

TEST(VisionInput, otherBoxesBecomeObstaclesEvenIfSeenOnceOrUnknown)
{
  Case c;
  c.frames[1].boxes.push_back(makeBox(3, -0.45, c.frames[1].stamp, "small"));
  c.frames[3].boxes.push_back(makeBox(9, 0.45, c.frames[3].stamp, "unknown"));
  const auto d = c.run();
  ASSERT_TRUE(d.ok) << d.reason;
  ASSERT_EQ(d.others.size(), 2u);
  EXPECT_EQ(d.others[0].name, "vision_3");
  EXPECT_EQ(d.others[1].name, "vision_9");
  EXPECT_FALSE(d.others[0].graspable);
}

TEST(VisionInput, wrongStateOrNoBox)
{
  for (const std::string state : { "idle", "running", "stopping", "fault: lost box", "" })
  {
    Case c;
    c.state = state;
    expectRejected(c.run(), "not holding");
  }
  expectRejected(Case().run(false), "no held box");
}

TEST(VisionInput, unknownClassAndWrongSize)
{
  Case c;
  c.setHeld(makeBox(7, 0.0, 10.0, "unknown"));
  expectRejected(c.run(), "not known");
  Case e;
  auto b = e.held;
  b.size[0] += 0.03;
  e.setHeld(b);
  expectRejected(e.run(), "does not fit class");
}

TEST(VisionInput, invalidNumbersAndFrame)
{
  Case c;
  c.held.position[0] = std::numeric_limits<double>::quiet_NaN();
  expectRejected(c.run(), "invalid numbers");
  Case e;
  e.held.size[1] = 0.0;
  expectRejected(e.run(), "invalid numbers");
  Case f;
  f.held.frame = "camera_link";
  expectRejected(f.run(), "expected 'link0'");
}

TEST(VisionInput, outsideZoneRailsOrNotOnTheBelt)
{
  Case flag;
  flag.held.in_pick_zone = false;
  expectRejected(flag.run(), "not marked");
  for (const double x : { -0.20, 0.20 })  // medium box: half length 0.134 at yaw 0.1 rad
  {
    Case c;
    c.setHeld(makeBox(7, x, 10.0));
    expectRejected(c.run(), "pick zone");
  }
  for (const double y : { 0.55, 0.85 })
  {
    Case c;
    auto b = c.held;
    b.position[1] = y;
    c.setHeld(b);
    expectRejected(c.run(), "guide rails");
  }
  for (const double dz : { -0.03, 0.03 })
  {
    Case c;
    auto b = c.held;
    b.position[2] += dz;
    c.setHeld(b);
    expectRejected(c.run(), "stand on the belt");
  }
}

TEST(VisionInput, oldOrMissingCameraData)
{
  Case few;
  few.frames.resize(4);
  expectRejected(few.run(), "camera frames");
  Case old;
  old.now = 13.0;
  expectRejected(old.run(), "not current");
  Case future;
  future.now = 2.0;  // simulation restarted
  expectRejected(future.run(), "not current");
  Case before;  // a held box from a later time than the frames: stale frames
  before.held.stamp = 10.5;
  expectRejected(before.run(), "older than the held");
}

TEST(VisionInput, heldBoxMustStayWhereItWasMeasured)
{
  Case moved;
  moved.frames[3].boxes[0].position[0] += 0.02;
  expectRejected(moved.run(), "moved or changed");
  Case resized;
  resized.frames[2].boxes[0].size[0] += 0.02;
  expectRejected(resized.run(), "moved or changed");
  Case gone;  // e.g. the latched box of an earlier stop
  gone.frames[4].boxes.clear();
  expectRejected(gone.run(), "missing");
  Case bad;
  bad.frames[2].boxes.push_back(makeBox(3, -0.4, bad.frames[2].stamp));
  bad.frames[2].boxes.back().size[0] = std::numeric_limits<double>::infinity();
  expectRejected(bad.run(), "invalid box");
}

namespace
{
double innerEdge(const Object& block)  // distance from x = 0 at which the block starts
{
  return std::abs(block.position[0]) - block.size[0] / 2.0;
}
double topOf(const Object& block)
{
  return block.position[2] + block.size[2] / 2.0;
}
}  // namespace

TEST(VisionInput, bothBeltEndsAreAlwaysBlocked)
{
  const auto d = Case().run();
  ASSERT_TRUE(d.ok) << d.reason;
  ASSERT_EQ(d.blocked.size(), 2u);
  EXPECT_EQ(d.blocked[0].name, "vision_end_neg");
  EXPECT_LT(d.blocked[0].position[0], 0.0);
  EXPECT_GT(d.blocked[1].position[0], 0.0);
  for (const auto& b : d.blocked)
  {
    EXPECT_NEAR(innerEdge(b), 0.65, 1e-9);
    EXPECT_NEAR(std::abs(b.position[0]) + b.size[0] / 2.0, 0.92, 1e-9);
    EXPECT_NEAR(topOf(b), 0.55 + 0.25 + 0.01, 1e-9);
    EXPECT_NEAR(b.position[2] - b.size[2] / 2.0, 0.552, 1e-9);
    EXPECT_NEAR(b.size[1], 0.46, 1e-9);
    EXPECT_FALSE(b.graspable);
  }
}

TEST(VisionInput, cutOffObjectsExtendTheBlockOfTheirEndInAnyFrame)
{
  Case c;
  c.frames[2].cut_off.push_back({ 0.44, 0.66, 0.58, 0.82, 0.83 });
  c.frames[4].cut_off.push_back({ 0.48, 0.66, 0.58, 0.82, 0.80 });
  c.frames[1].cut_off.push_back({ -0.69, -0.51, 0.58, 0.82, 0.70 });
  const auto d = c.run();
  ASSERT_TRUE(d.ok) << d.reason;
  EXPECT_NEAR(innerEdge(d.blocked[1]), 0.43, 1e-9);
  EXPECT_NEAR(topOf(d.blocked[1]), 0.84, 1e-9);
  EXPECT_NEAR(innerEdge(d.blocked[0]), 0.50, 1e-9);
  EXPECT_NEAR(topOf(d.blocked[0]), 0.81, 1e-9);
}

TEST(VisionInput, cutOffReachingTheHeldBoxOrInvalidIsRejected)
{
  // the held medium box at x 0.01 reaches to +0.144 and to -0.124
  Case near;
  near.frames[0].cut_off.push_back({ 0.15, 0.66, 0.58, 0.82, 0.80 });
  expectRejected(near.run(), "reaches the held box");
  Case other_side;
  other_side.frames[0].cut_off.push_back({ -0.69, -0.13, 0.58, 0.82, 0.80 });
  expectRejected(other_side.run(), "reaches the held box");
  Case across;
  across.frames[0].cut_off.push_back({ -0.3, 0.3, 0.58, 0.82, 0.80 });
  expectRejected(across.run(), "across the middle");
  Case reversed;
  reversed.frames[0].cut_off.push_back({ 0.6, 0.5, 0.58, 0.82, 0.80 });
  expectRejected(reversed.run(), "invalid cut-off");
  Case nan;
  nan.frames[0].cut_off.push_back({ 0.5, std::numeric_limits<double>::quiet_NaN(), 0.58, 0.82, 0.80 });
  expectRejected(nan.run(), "invalid cut-off");
}

TEST(VisionInput, unrecognisedObjectsBecomeBlocksOnePerObject)
{
  Case c;
  for (auto& f : c.frames)  // the same object in every frame, jittering a little, and a second one
  {
    const double j = 0.001 * (f.stamp - 10.0);
    f.unrecognised.push_back({ -0.50 - j, -0.35, 0.60, 0.80, 0.95 });
  }
  c.frames[3].unrecognised.push_back({ 0.30, 0.45, 0.55, 0.70, 0.70 });
  const auto d = c.run();
  ASSERT_TRUE(d.ok) << d.reason;
  ASSERT_EQ(d.blocked.size(), 4u);  // two ends + two objects
  const auto& a = d.blocked[2];
  const auto& b = d.blocked[3];
  EXPECT_EQ(a.name.rfind("vision_region_", 0), 0u);
  const auto& left = a.position[0] < 0 ? a : b;
  EXPECT_LE(left.position[0] - left.size[0] / 2.0, -0.51);
  EXPECT_GE(left.position[0] + left.size[0] / 2.0, -0.34 - 1e-9);
  EXPECT_NEAR(topOf(left), 0.96, 1e-9);
  EXPECT_NEAR(left.position[2] - left.size[2] / 2.0, 0.552, 1e-9);
  EXPECT_NEAR(left.size[1], 0.22, 1e-9);
}

TEST(VisionInput, unrecognisedAtTheHeldBoxOrInvalidIsRejected)
{
  // the held medium box at (0.01, 0.70) covers x -0.12 to 0.14, y 0.59 to 0.81
  Case touching;
  touching.frames[4].unrecognised.push_back({ 0.145, 0.30, 0.65, 0.75, 0.70 });
  expectRejected(touching.run(), "unrecognised is at the held box");
  Case beside_in_y;  // overlaps in x only: not at the box
  beside_in_y.frames[0].unrecognised.push_back({ 0.0, 0.10, 0.88, 0.92, 0.70 });
  EXPECT_TRUE(beside_in_y.run().ok);
  Case nan;
  nan.frames[0].unrecognised.push_back({ 0.4, 0.5, std::numeric_limits<double>::quiet_NaN(), 0.8, 0.7 });
  expectRejected(nan.run(), "invalid unrecognised");
}

namespace
{
// Is the point inside one of the blocks (their own yaw)?
bool inside(const std::vector<Object>& blocks, double x, double y, double z)
{
  for (const auto& o : blocks)
  {
    const double c = std::cos(o.yaw), s = std::sin(o.yaw), dx = x - o.position[0], dy = y - o.position[1];
    if (std::abs(c * dx + s * dy) <= o.size[0] / 2.0 + 1e-9 && std::abs(-s * dx + c * dy) <= o.size[1] / 2.0 + 1e-9 &&
        std::abs(z - o.position[2]) <= o.size[2] / 2.0 + 1e-9)
      return true;
  }
  return false;
}

// Does the line from the camera to the point pass through the solid box? (slab method in the box's own frame)
bool hiddenBy(const VisionRules& r, const Object& box, double x, double y, double z)
{
  const double c = std::cos(box.yaw), s = std::sin(box.yaw);
  auto local = [&](double px, double py, double pz) {
    const double dx = px - box.position[0], dy = py - box.position[1];
    return std::array<double, 3>{ c * dx + s * dy, -s * dx + c * dy, pz - box.position[2] };
  };
  const auto from = local(r.camera[0], r.camera[1], r.camera[2]);
  const auto to = local(x, y, z);
  double enter = 0.0, leave = 1.0;
  for (int i = 0; i < 3; ++i)
  {
    const double d = to[i] - from[i], half = box.size[i] / 2.0;
    if (std::abs(d) < 1e-12)
    {
      if (std::abs(from[i]) > half)
        return false;
      continue;
    }
    const double t0 = (-half - from[i]) / d, t1 = (half - from[i]) / d;
    enter = std::max(enter, std::min(t0, t1));
    leave = std::min(leave, std::max(t0, t1));
  }
  return enter < leave;
}
}  // namespace

// Compared with ray tracing: every point near a box that the box hides from the camera lies in a hidden-space block,
// except within shadow_gap of the box's sides. Boxes at both ends, off-centre, rotated, and straight below the camera.
TEST(VisionInput, everythingABoxHidesIsBlocked)
{
  const double poses[][4] = { { 0.01, 0.70, 0.1, 2 },  { 0.40, 0.70, 0.0, 2 },   { -0.40, 0.76, 0.8, 0 },
                              { 0.30, 0.62, -1.2, 1 }, { -0.05, 0.74, 1.57, 1 }, { 0.50, 0.80, 0.5, 2 } };
  const char* kinds[] = { "small", "medium", "large" };
  for (const auto& pose : poses)
  {
    const VisionRules rules;
    Object box;
    box.size = NOMINAL.at(kinds[static_cast<int>(pose[3])]);
    box.position = { pose[0], pose[1], rules.belt_z + rules.clearance + box.size[2] / 2.0 };
    box.yaw = pose[2];
    const auto blocks = hiddenSpace(rules, box, rules.shadow_gap);
    Object grown = box;  // the allowed gap (plus a hair for the sampling)
    grown.size[0] += 2 * rules.shadow_gap + 1e-3;
    grown.size[1] += 2 * rules.shadow_gap + 1e-3;
    int hidden = 0, missed = 0;
    for (double x = pose[0] - 0.40; x <= pose[0] + 0.40; x += 0.008)
      for (double y = pose[1] - 0.32; y <= pose[1] + 0.32; y += 0.008)
        for (double h = 0.005; h < box.size[2]; h += 0.02)
        {
          const double z = rules.belt_z + rules.clearance + h;
          if (inside({ grown }, x, y, z) || !hiddenBy(rules, box, x, y, z))
            continue;
          ++hidden;
          missed += inside(blocks, x, y, z) ? 0 : 1;
        }
    EXPECT_EQ(missed, 0) << "box at x " << pose[0] << " y " << pose[1] << " yaw " << pose[2] << ": " << hidden;
    EXPECT_GT(hidden, 20) << pose[0];
  }
}

TEST(VisionInput, hiddenBlocksDoNotCutIntoTheObjectAndCoverTheMeasuredCase)
{
  // the Gazebo case: a large box at x 0.30 hides the near 5 cm of a small box that starts 3 cm beside it
  Case c;
  c.setHeld(makeBox(7, -0.05, 10.0));  // clear of the large box
  auto large = makeBox(3, 0.30, 0.0, "large");
  large.yaw = 0.0;
  for (auto& f : c.frames)
  {
    large.stamp = f.stamp;
    f.boxes.push_back(large);
  }
  const auto d = c.run();
  ASSERT_TRUE(d.ok) << d.reason;
  for (double x = 0.481; x < 0.525; x += 0.005)
    EXPECT_TRUE(inside(d.hidden, x, 0.70, 0.552 + 0.14)) << x;
  std::vector<Object> boxes = d.others;
  boxes.push_back(d.target);
  for (const auto& box : boxes)  // its own corners and centre stay free (blocks of far-apart objects cannot reach them)
    for (const double u : { -0.5, 0.0, 0.5 })
      for (const double v : { -0.5, 0.0, 0.5 })
      {
        const double cs = std::cos(box.yaw), sn = std::sin(box.yaw), a = u * box.size[0], b = v * box.size[1];
        EXPECT_FALSE(inside(d.hidden, box.position[0] + cs * a - sn * b, box.position[1] + sn * a + cs * b,
                            box.position[2]))
            << box.name << " " << u << " " << v;
      }
}

TEST(VisionInput, unrecognisedObjectsHideSpaceTooAndTooTallOnesAreRejected)
{
  Case c;
  c.frames[0].unrecognised.push_back({ 0.30, 0.45, 0.60, 0.80, 0.95 });  // 40 cm tall
  const auto d = c.run();
  ASSERT_TRUE(d.ok) << d.reason;
  EXPECT_TRUE(inside(d.hidden, 0.60, 0.70, 0.60));  // 0.45 * 1.2 / 0.8 = 0.675
  c.frames[0].unrecognised[0].z_max = 1.73;
  expectRejected(c.run(), "reaches up to the camera");
}

namespace
{
// The held box (large, at x, unrotated) and a second box; `gap` is the free space between their sides along x.
Case besideTheHeldBox(double x, double gap, int side, const std::string& kind = "small")
{
  Case c;
  auto held = makeBox(7, x, 10.0, "large");
  held.yaw = 0.0;
  c.setHeld(held);
  auto other = makeBox(3, x + side * (0.175 + gap + NOMINAL.at(kind)[0] / 2.0), 0.0, kind);
  other.yaw = 0.0;
  for (auto& f : c.frames)
  {
    other.stamp = f.stamp;
    f.boxes.push_back(other);
  }
  return c;
}
}  // namespace

// The held large box at x 0 hides 4.6 cm beside it (0.175 * (1.2/0.95 - 1)); with the 1 cm margin: refused up to 5.6 cm.
// At x 0.07 its far side hides 0.245 * 0.263 = 6.4 cm (7.4 cm with the margin).
TEST(VisionInput, aNeighbourReachingTheStripHiddenByTheHeldBoxIsRejected)
{
  for (const int side : { -1, 1 })
  {
    for (const double gap : { 0.0, 0.02, 0.05 })
      expectRejected(besideTheHeldBox(0.0, gap, side).run(), "the strip the held box hides");
    for (const double gap : { 0.062, 0.10 })
    {
      const auto d = besideTheHeldBox(0.0, gap, side).run();
      EXPECT_TRUE(d.ok) << side << " " << gap << " " << d.reason;
    }
  }
  expectRejected(besideTheHeldBox(0.07, 0.068, 1).run(), "the strip the held box hides");
  EXPECT_TRUE(besideTheHeldBox(0.07, 0.080, 1).run().ok);
  EXPECT_TRUE(besideTheHeldBox(0.07, 0.062, -1).run().ok);  // its near side hides less: 0.105 * 0.263 = 2.8 cm
}

TEST(VisionInput, theHeldBoxGetsNoBlocksAndUnrecognisedOrCutOffThingsCountToo)
{
  EXPECT_TRUE(Case().run().ok);
  EXPECT_TRUE(Case().run().hidden.empty());  // only the held box is visible
  Case odd;  // held medium covers x -0.115..0.135; 2 cm beside it, inside the strip
  odd.frames[2].unrecognised.push_back({ 0.157, 0.30, 0.65, 0.75, 0.70 });
  expectRejected(odd.run(), "the strip the held box hides");
}

TEST(PlanningGap, otherBoxesGrowOnSidesAndTopButNotDownwards)
{
  Object box;
  box.name = "pkg_s2";
  box.size = { 0.15, 0.10, 0.20 };
  box.position = { 0.5, 0.7, 0.65 };
  box.yaw = 0.3;
  const auto g = withGap(box, 0.03, 0.01);
  EXPECT_NEAR(g.size[0], 0.21, 1e-12);
  EXPECT_NEAR(g.size[1], 0.16, 1e-12);
  EXPECT_NEAR(g.size[2], 0.23, 1e-12);
  EXPECT_NEAR(g.position[2] - g.size[2] / 2.0, 0.55, 1e-12);  // same bottom
  EXPECT_NEAR(topOf(g), 0.78, 1e-12);
  EXPECT_DOUBLE_EQ(g.position[0], 0.5);
  EXPECT_DOUBLE_EQ(g.yaw, 0.3);
  EXPECT_EQ(withGap(box, 0.0, 0.01).size, box.size);
}

TEST(PlanningGap, cameraBlocksGetOnlyWhatTheirOwnMarginDoesNotGive)
{
  Object block;
  block.size = { 0.10, 0.10, 0.10 };
  block.position = { 0.0, 0.7, 0.60 };
  block.name = "vision_region_0";  // already 1 cm larger on the sides and above
  EXPECT_NEAR(withGap(block, 0.03, 0.01).size[0], 0.14, 1e-12);
  EXPECT_NEAR(withGap(block, 0.03, 0.01).size[2], 0.12, 1e-12);
  block.name = "vision_shadow_3";  // 1 cm on the sides only
  EXPECT_NEAR(withGap(block, 0.03, 0.01).size[0], 0.14, 1e-12);
  EXPECT_NEAR(withGap(block, 0.03, 0.01).size[2], 0.13, 1e-12);
  block.name = "vision_end_pos";
  EXPECT_NEAR(withGap(block, 0.03, 0.01).size[0], 0.16, 1e-12);
}

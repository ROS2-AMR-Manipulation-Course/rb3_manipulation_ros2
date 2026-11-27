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

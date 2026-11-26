#include <gtest/gtest.h>

#include "rb3_mtc/common/scene_utils.hpp"

TEST(SceneUtils, BoxObjectHasRequestedGeometry)
{
  rb3_mtc::BoxSpec spec{ "cube", "world", { 0.45, -0.2, 0.425 }, { 0.05, 0.06, 0.07 } };
  const auto obj = rb3_mtc::makeBoxObject(spec);
  EXPECT_EQ(obj.id, "cube");
  EXPECT_EQ(obj.header.frame_id, "world");
  ASSERT_EQ(obj.primitives.size(), 1u);
  ASSERT_EQ(obj.primitive_poses.size(), 1u);
  EXPECT_EQ(obj.primitives[0].type, shape_msgs::msg::SolidPrimitive::BOX);
  EXPECT_DOUBLE_EQ(obj.primitives[0].dimensions[0], 0.05);
  EXPECT_DOUBLE_EQ(obj.primitives[0].dimensions[1], 0.06);
  EXPECT_DOUBLE_EQ(obj.primitives[0].dimensions[2], 0.07);
  EXPECT_DOUBLE_EQ(obj.primitive_poses[0].position.x, 0.45);
  EXPECT_DOUBLE_EQ(obj.primitive_poses[0].position.y, -0.2);
  EXPECT_DOUBLE_EQ(obj.primitive_poses[0].position.z, 0.425);
  EXPECT_DOUBLE_EQ(obj.primitive_poses[0].orientation.w, 1.0);
  EXPECT_EQ(obj.operation, moveit_msgs::msg::CollisionObject::ADD);
}

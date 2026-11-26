#include "rb3_mtc/gripper/perception.hpp"

#include <chrono>
#include <cmath>
#include <iostream>
#include <thread>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace rb3_mtc
{
namespace
{
struct Acc
{
  double x{ 0 }, y{ 0 }, z{ 0 }, s4{ 0 }, c4{ 0 };
  int n{ 0 };
  rclcpp::Time last_stamp{ 0, 0, RCL_ROS_TIME };
};

// Rotation matrix entries we need from a quaternion.
struct Axes
{
  double r00, r10, r22;       // x-axis x/y components, z-axis z component
  double zx, zy, zz;          // marker normal in the world frame
};

Axes axes(const geometry_msgs::msg::Quaternion& q)
{
  const double x = q.x, y = q.y, z = q.z, w = q.w;
  Axes a;
  a.r00 = 1 - 2 * (y * y + z * z);
  a.r10 = 2 * (x * y + z * w);
  a.zx = 2 * (x * z + y * w);
  a.zy = 2 * (y * z - x * w);
  a.zz = 1 - 2 * (x * x + y * y);
  a.r22 = a.zz;
  return a;
}
}  // namespace

void updateObjectsFromMarkers(const rclcpp::Node::SharedPtr& node, Config& cfg, const std::vector<std::string>& objects)
{
  const auto& pc = cfg.perception;
  std::map<std::string, int> ids;  // the objects to measure and their marker ids
  for (const auto& o : objects)
  {
    const auto it = cfg.marker_ids.find(o);
    if (it == cfg.marker_ids.end())
      throw std::runtime_error("perception.enabled but object '" + o + "' has no marker_id");
    ids[o] = it->second;
  }
  if (ids.empty())
    return;

  // With use_sim_time the node clock reads 0 until the first /clock message and then jumps to the sim time. Wait for a
  // valid clock before the timeout below starts, and before the TF buffer exists (a clock jump clears it). The wait is
  // limited in real time, so a missing /clock cannot block forever.
  const auto clock_deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(pc.timeout);
  while (rclcpp::ok() && node->now().nanoseconds() == 0)
  {
    if (std::chrono::steady_clock::now() > clock_deadline)
      throw std::runtime_error("perception: no valid clock within " + std::to_string(pc.timeout) +
                               " s (use_sim_time is set but nothing publishes /clock?)");
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }

  tf2_ros::Buffer buffer(node->get_clock());
  tf2_ros::TransformListener listener(buffer, node, false);

  std::map<std::string, Acc> acc;
  const auto start = node->now();
  auto done = [&]() {
    for (const auto& kv : ids)
      if (acc[kv.first].n < pc.samples)
        return false;
    return true;
  };

  while (rclcpp::ok() && !done())
  {
    if ((node->now() - start).seconds() > pc.timeout)
    {
      std::string missing;
      for (const auto& kv : ids)
        if (acc[kv.first].n < pc.samples)
          missing += " " + kv.first + "(id " + std::to_string(kv.second) + ", " + std::to_string(acc[kv.first].n) + "/" +
                     std::to_string(pc.samples) + ")";
      throw std::runtime_error("perception timeout; markers not seen enough:" + missing);
    }
    for (const auto& kv : ids)
    {
      auto& a = acc[kv.first];
      geometry_msgs::msg::TransformStamped t;
      try
      {
        t = buffer.lookupTransform(cfg.world_frame, pc.marker_frame_prefix + std::to_string(kv.second), tf2::TimePointZero);
      }
      catch (const tf2::TransformException&)
      {
        continue;  // not seen yet
      }
      const rclcpp::Time stamp(t.header.stamp);
      if ((node->now() - stamp).seconds() > pc.max_age || stamp == a.last_stamp)
        continue;  // stale (marker lost) or the same detection as before
      const Axes ax = axes(t.transform.rotation);
      if (ax.zz < 0.8)  // marker normal must point up (within ~37 deg)
        throw std::runtime_error("marker " + std::to_string(kv.second) + " for '" + kv.first +
                                 "' is not facing up (normal z = " + std::to_string(ax.zz) + ")");
      const auto& nominal = cfg.objects.at(kv.first);
      const double h = nominal.size[2];
      const double yaw = std::atan2(ax.r10, ax.r00);
      double mx = t.transform.translation.x, my = t.transform.translation.y, mz = t.transform.translation.z;
      if (!pc.use_z)
      {
        // Marker centre = camera ray through the measured marker intersected with the nominal top-face plane.
        geometry_msgs::msg::TransformStamped cam;
        try
        {
          cam = buffer.lookupTransform(cfg.world_frame, pc.camera_frame, tf2::TimePointZero);
        }
        catch (const tf2::TransformException&)
        {
          continue;
        }
        const double ox = cam.transform.translation.x, oy = cam.transform.translation.y, oz = cam.transform.translation.z;
        const double dx = mx - ox, dy = my - oy, dz = mz - oz;
        const double plane_z = nominal.position[2] + h / 2;
        if (std::abs(dz) < 1e-3 || (plane_z - oz) / dz <= 0)
          throw std::runtime_error("camera ray for marker " + std::to_string(kv.second) + " does not hit the top-face plane");
        const double s = (plane_z - oz) / dz;
        mx = ox + s * dx;
        my = oy + s * dy;
        mz = plane_z;
      }
      a.x += mx - ax.zx * h / 2;  // object centre: half a height below the marker, along its normal
      a.y += my - ax.zy * h / 2;
      a.z += mz - ax.zz * h / 2;
      a.s4 += std::sin(4 * yaw);  // objects are symmetric under 90 deg: average yaw modulo 90 deg
      a.c4 += std::cos(4 * yaw);
      a.last_stamp = stamp;
      ++a.n;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }

  for (const auto& kv : ids)
  {
    auto& obj = cfg.objects.at(kv.first);
    const auto& a = acc[kv.first];
    const double mx = a.x / a.n, my = a.y / a.n, mz = a.z / a.n;
    const double yaw = std::atan2(a.s4, a.c4) / 4.0;  // in (-45, 45] deg
    const double dev = std::hypot(mx - obj.position[0], my - obj.position[1]);
    std::cout << "PERCEPTION object=" << kv.first << " marker=" << kv.second << " nominal=[" << obj.position[0] << ","
              << obj.position[1] << "," << obj.position[2] << "] measured=[" << mx << "," << my << "," << mz
              << "] yaw_deg=" << yaw * 180.0 / M_PI << " deviation_xy=" << dev << " samples=" << a.n << std::endl;
    if (dev > pc.max_deviation)
      throw std::runtime_error("marker " + std::to_string(kv.second) + " for '" + kv.first + "' is " +
                               std::to_string(dev) + " m from its nominal position (max_deviation " +
                               std::to_string(pc.max_deviation) + ")");
    obj.position[0] = mx;
    obj.position[1] = my;
    if (pc.use_z)
      obj.position[2] = mz;
    obj.yaw = pc.use_yaw ? yaw : 0.0;
  }
}
}  // namespace rb3_mtc

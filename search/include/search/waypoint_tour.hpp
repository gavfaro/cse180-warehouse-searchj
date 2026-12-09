// Person 3: waypoint coverage tour with the MRTP Navigator.
#pragma once

#include <functional>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <navigation/navigation.hpp>  // has no include guard: include it only here

namespace search {

struct Waypoint {
  std::string name;
  double x;
  double y;
  double yaw;
  bool spin_full;  // do a 360 degree scan at this waypoint
};

geometry_msgs::msg::Pose makePose2D(double x, double y, double yaw);

Waypoint defaultStartPose();
std::vector<Waypoint> defaultWarehouseWaypoints();

// Waits for `seconds` while still running node's callbacks.
void spinWait(const rclcpp::Node::SharedPtr & node, double seconds);

// GoToPose, servicing node's callbacks (detections, depth) while Nav2 drives.
bool navigateToWaypoint(
    Navigator & navigator,
    const rclcpp::Node::SharedPtr & node,
    const Waypoint & wp);

// 360 degree scan in spin_steps steps, pausing spin_pause_sec after each one.
void perform360Scan(
    Navigator & navigator,
    const rclcpp::Node::SharedPtr & node,
    size_t wp_idx,
    int spin_steps,
    double spin_pause_sec,
    const std::function<void(size_t, int)> & on_spin_step = nullptr);

// Sets the initial pose, waits for Nav2, visits every waypoint, optionally returns to start.
void runCoverageTour(
    Navigator & navigator,
    const rclcpp::Node::SharedPtr & node,
    const Waypoint & start_pose,
    const std::vector<Waypoint> & waypoints,
    int spin_steps,
    double spin_pause_sec,
    bool return_to_start,
    const std::function<void(size_t, int)> & on_spin_step = nullptr);

}  // namespace search

#include "search/waypoint_tour.hpp"

#include <chrono>
#include <cmath>
#include <thread>

namespace search {

geometry_msgs::msg::Pose makePose2D(double x, double y, double yaw) {
  geometry_msgs::msg::Pose pose;
  pose.position.x = x;
  pose.position.y = y;
  pose.position.z = 0.0;
  pose.orientation.x = 0.0;
  pose.orientation.y = 0.0;
  pose.orientation.z = std::sin(yaw * 0.5);
  pose.orientation.w = std::cos(yaw * 0.5);
  return pose;
}

Waypoint defaultStartPose() {
  return {"Start", 2.12, -21.3, 1.57, false};
}

std::vector<Waypoint> defaultWarehouseWaypoints() {
  return {
    {"WP1_SouthCenter",       2.0,  -17.5,  1.57, true},
    {"WP2_SouthWest",        -5.0,  -18.0,  1.57, true},
    {"WP3_FarWestSouth",    -11.5,  -13.0,  0.00, true},
    {"WP4_SouthWestAisle",   -5.0,   -8.5,  0.00, true},
    {"WP5_CenterSouth",       3.0,   -8.5,  0.00, true},
    {"WP6_SouthEast",        10.0,  -18.0,  1.57, true},
    {"WP7_EastSouth",        10.5,   -9.0,  1.57, true},
    {"WP8_EastMid",          11.0,   -1.0,  1.57, true},
    {"WP9_CenterWest",       -5.5,   -2.0,  1.57, true},
    {"WP10_WestEntrance",   -12.5,    1.5,  1.57, true},
    {"WP11_MidWestCorridor", -6.0,    9.0,  1.57, true},
    {"WP12_WestBarriers",   -12.5,   11.5,  1.57, true},
    {"WP13_NorthWestCorner",-11.0,   18.0,  0.00, true},
    {"WP14_NorthWestShelves",-6.5,   18.0,  0.00, true},
    {"WP15_EastMidNorth",     8.5,   10.0,  1.57, true},
    {"WP16_NorthEastBay",     9.5,   19.0,  3.14, true},
    {"WP17_NorthCenter",      3.0,   21.0,  3.14, true},
  };
}

void spinWait(const rclcpp::Node::SharedPtr & node, double seconds) {
  auto start = std::chrono::steady_clock::now();
  while (rclcpp::ok()) {
    if (node) {
      rclcpp::spin_some(node);
    }
    auto elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - start).count();
    if (elapsed >= seconds) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
}

bool navigateToWaypoint(
    Navigator & navigator,
    const rclcpp::Node::SharedPtr & node,
    const Waypoint & wp) {
  auto goal = std::make_shared<geometry_msgs::msg::Pose>(
    makePose2D(wp.x, wp.y, wp.yaw));

  RCLCPP_INFO(navigator.get_logger(),
    "Navigating to '%s' (x=%.2f, y=%.2f, yaw=%.2f)...",
    wp.name.c_str(), wp.x, wp.y, wp.yaw);

  if (!navigator.GoToPose(goal)) {
    RCLCPP_WARN(navigator.get_logger(),
      "GoToPose rejected for '%s'. Skipping.", wp.name.c_str());
    return false;
  }

  while (rclcpp::ok() && !navigator.IsTaskComplete()) {
    if (node) {
      rclcpp::spin_some(node);
    }
  }

  if (navigator.GetResult() != rclcpp_action::ResultCode::SUCCEEDED) {
    RCLCPP_WARN(navigator.get_logger(),
      "Navigation to '%s' did not succeed (result=%d).",
      wp.name.c_str(), static_cast<int>(navigator.GetResult()));
    return false;
  }

  RCLCPP_INFO(navigator.get_logger(), "Reached '%s'.", wp.name.c_str());
  return true;
}

void perform360Scan(
    Navigator & navigator,
    const rclcpp::Node::SharedPtr & node,
    size_t wp_idx,
    int spin_steps,
    double spin_pause_sec,
    const std::function<void(size_t, int)> & on_spin_step) {
  if (spin_steps <= 0) {
    return;
  }
  const double step_angle = (2.0 * M_PI) / static_cast<double>(spin_steps);

  for (int step = 0; step < spin_steps && rclcpp::ok(); ++step) {
    if (on_spin_step) {
      on_spin_step(wp_idx, step);
    }
    spinWait(node, spin_pause_sec);

    if (!navigator.Spin(step_angle)) {
      RCLCPP_WARN(navigator.get_logger(),
        "Spin step %d rejected at waypoint %zu.", step, wp_idx);
      break;
    }
    while (rclcpp::ok() && !navigator.IsTaskComplete()) {
      if (node) {
        rclcpp::spin_some(node);
      }
    }
  }
  spinWait(node, spin_pause_sec);
}

void runCoverageTour(
    Navigator & navigator,
    const rclcpp::Node::SharedPtr & node,
    const Waypoint & start_pose,
    const std::vector<Waypoint> & waypoints,
    int spin_steps,
    double spin_pause_sec,
    bool return_to_start,
    const std::function<void(size_t, int)> & on_spin_step) {
  auto init_pose = std::make_shared<geometry_msgs::msg::Pose>(
    makePose2D(start_pose.x, start_pose.y, start_pose.yaw));

  RCLCPP_INFO(navigator.get_logger(),
    "Setting initial pose (x=%.2f, y=%.2f, yaw=%.2f) and waiting for Nav2...",
    start_pose.x, start_pose.y, start_pose.yaw);

  navigator.SetInitialPose(init_pose);
  navigator.WaitUntilNav2Active();

  for (size_t i = 0; i < waypoints.size() && rclcpp::ok(); ++i) {
    const auto & wp = waypoints[i];
    if (navigateToWaypoint(navigator, node, wp) && wp.spin_full) {
      perform360Scan(navigator, node, i, spin_steps, spin_pause_sec, on_spin_step);
    }
  }

  if (return_to_start && rclcpp::ok()) {
    RCLCPP_INFO(navigator.get_logger(), "Tour complete. Returning to start pose...");
    navigateToWaypoint(navigator, node, start_pose);
  }

  RCLCPP_INFO(navigator.get_logger(), "Warehouse coverage tour finished.");
}

}  // namespace search

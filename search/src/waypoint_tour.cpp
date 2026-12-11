#include "search/waypoint_tour.hpp"

#include <chrono>
#include <cmath>
#include <thread>

#include <lifecycle_msgs/srv/get_state.hpp>

namespace search {

// Nav2 rejects every goal while its lifecycle manager restarts it (e.g. after a
// missed heartbeat on an overloaded laptop, ~15 s). Retry instead of skipping.
static const int REJECT_RETRIES = 15;
static const double REJECT_RETRY_WAIT = 2.0;  // s between retries

// Waits for the current Nav2 task while running node's callbacks.
// The short sleep keeps this loop from using a whole CPU core.
static void waitForTask(Navigator & navigator, const rclcpp::Node::SharedPtr & node) {
  while (rclcpp::ok() && !navigator.IsTaskComplete()) {
    if (node) {
      rclcpp::spin_some(node);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
}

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
    {"WP11_MidWestCorridor", -6.4,    9.0,  1.57, true},  // was (-6.0, 9.0): 0.48 m from obstacles
    {"WP12_WestBarriers",   -12.5,   11.5,  1.57, true},
    {"WP13_NorthWestCorner",-11.0,   18.0,  0.00, true},
    {"WP14_NorthWestShelves",-6.2,   16.0,  1.57, true},  // was (-6.5, 18.0): unmapped, Nav2 always aborted
    {"WP15_EastMidNorth",     8.5,   11.1,  1.57, true},  // was (8.5, 10.0): inside an obstacle, spins aborted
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

  int attempt = 0;
  while (!navigator.GoToPose(goal)) {
    if (++attempt > REJECT_RETRIES || !rclcpp::ok()) {
      RCLCPP_WARN(navigator.get_logger(),
        "GoToPose rejected for '%s'. Skipping.", wp.name.c_str());
      return false;
    }
    RCLCPP_WARN(navigator.get_logger(),
      "GoToPose rejected for '%s' (Nav2 restarting?), retry %d/%d in %.0f s",
      wp.name.c_str(), attempt, REJECT_RETRIES, REJECT_RETRY_WAIT);
    spinWait(node, REJECT_RETRY_WAIT);
  }

  waitForTask(navigator, node);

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

    int attempt = 0;
    bool accepted = true;
    while (!navigator.Spin(step_angle)) {
      if (++attempt > REJECT_RETRIES || !rclcpp::ok()) {
        accepted = false;
        break;
      }
      RCLCPP_WARN(navigator.get_logger(),
        "Spin step %d rejected at waypoint %zu, retry %d/%d", step, wp_idx, attempt, REJECT_RETRIES);
      spinWait(node, REJECT_RETRY_WAIT);
    }
    if (!accepted) {
      RCLCPP_WARN(navigator.get_logger(),
        "Spin step %d rejected at waypoint %zu.", step, wp_idx);
      break;
    }
    waitForTask(navigator, node);
  }
  spinWait(node, spin_pause_sec);
}

// MRTP's WaitUntilNav2Active asks each Nav2 node for its lifecycle state and waits for
// the reply with no timeout. If the reply is lost (seen at start-up on a loaded laptop:
// "failed to send response to /bt_navigator/get_state"), it hangs forever. So we first
// poll the same services ourselves, with a timeout and retries, until they are active.
// By then the system is idle and MRTP's own check returns at once.
static void waitForNodeActive(Navigator & navigator, const std::string & node_name)
{
  using namespace std::chrono_literals;
  auto client = navigator.create_client<lifecycle_msgs::srv::GetState>("/" + node_name + "/get_state");
  auto nav_base = navigator.get_node_base_interface();
  int tries = 0;
  while (rclcpp::ok()) {
    if (client->wait_for_service(1s)) {
      auto future = client->async_send_request(
        std::make_shared<lifecycle_msgs::srv::GetState::Request>());
      if (rclcpp::spin_until_future_complete(nav_base, future, 2s) ==
          rclcpp::FutureReturnCode::SUCCESS) {
        if (future.get()->current_state.label == "active") return;
      } else {
        client->remove_pending_request(future);
      }
    }
    if (++tries % 5 == 0)
      RCLCPP_INFO(navigator.get_logger(), "Waiting for %s to be active...", node_name.c_str());
    std::this_thread::sleep_for(500ms);
  }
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

  // The MRTP Navigator publishes /initialpose once and then waits forever for AMCL's
  // reply on /amcl_pose. If the connection to AMCL is not discovered yet (slow on some
  // laptops), the message is lost and the robot never starts. So first wait until AMCL
  // is connected both ways. Spinning the navigator node also gets the sim clock, so the
  // initial pose carries a valid timestamp.
  auto nav_base = navigator.get_node_base_interface();
  int waited = 0;
  while (rclcpp::ok() &&
         (navigator.count_subscribers("initialpose") == 0 ||
          navigator.count_publishers("amcl_pose") == 0 ||
          navigator.now().nanoseconds() == 0)) {
    rclcpp::spin_some(nav_base);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    if (++waited % 50 == 0) {
      RCLCPP_INFO(navigator.get_logger(), "Waiting for AMCL to connect (%d s)...", waited / 10);
    }
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(500));  // let the match settle

  waitForNodeActive(navigator, "amcl");
  waitForNodeActive(navigator, "bt_navigator");
  std::this_thread::sleep_for(std::chrono::seconds(1));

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



#include <cmath>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <navigation/navigation.hpp>
#include "search/person_tracker.hpp"

struct Waypoint
{
  double x, y, yaw;
};

static geometry_msgs::msg::Pose::SharedPtr makePose(double x, double y, double yaw)
{
  auto p = std::make_shared<geometry_msgs::msg::Pose>();
  p->position.x = x;
  p->position.y = y;
  p->orientation.z = std::sin(yaw / 2.0);
  p->orientation.w = std::cos(yaw / 2.0);
  return p;
}

static void waitForTask(Navigator &nav)
{
  while (!nav.IsTaskComplete())
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);

  auto tracker = std::make_shared<PersonTracker>();
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(tracker);
  std::thread spin_thread([&exec]()
                          { exec.spin(); });

  Navigator navigator(true, false);
  const Waypoint start{2.12, -21.3, 1.57}; // spawn pose from tb4_warehouse.launch.py
  navigator.SetInitialPose(makePose(start.x, start.y, start.yaw));
  navigator.WaitUntilNav2Active();

  std::vector<Waypoint> waypoints = {
      {2.0, -15.0, 1.57},
      {1.0, -5.0, 1.57},
      // ...
  };

  for (size_t i = 0; i < waypoints.size(); ++i)
  {
    const auto &w = waypoints[i];
    RCLCPP_INFO(navigator.get_logger(), "Waypoint %zu/%zu: (%.2f, %.2f)",
                i + 1, waypoints.size(), w.x, w.y);
    navigator.GoToPose(makePose(w.x, w.y, w.yaw));
    waitForTask(navigator);
    navigator.Spin(2.0 * M_PI);
    waitForTask(navigator);
  }

  RCLCPP_INFO(navigator.get_logger(), "Search done, returning to start");
  navigator.GoToPose(makePose(start.x, start.y, start.yaw));
  waitForTask(navigator);

  tracker->PrintFinalReport();

  exec.cancel();
  spin_thread.join();
  rclcpp::shutdown();
  return 0;
}

// The search node: Navigator tour (Person 3) + tracker (Person 1) + geometry (Person 2).
//
// One node does the perception: PersonTracker subscribes to the detections, the depth
// image and camera_info, and owns the TF2 buffer (through projector.cpp). The tour
// calls rclcpp::spin_some(tracker) while it waits on Nav2, so the callbacks keep
// running while the robot drives and spins.
#include <memory>

#include <rclcpp/rclcpp.hpp>
// navigation.hpp (no include guard) comes in through waypoint_tour.hpp

#include "search/person_tracker.hpp"
#include "search/waypoint_tour.hpp"

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);

  Navigator navigator(true, false);
  auto tracker = std::make_shared<PersonTracker>();

  int spin_steps = tracker->declare_parameter<int>("spin_steps", 4);           // 4 x 90 deg
  double spin_pause = tracker->declare_parameter<double>("spin_pause", 0.6);  // s after each step

  auto start_pose = search::defaultStartPose();
  auto waypoints = search::defaultWarehouseWaypoints();
  search::runCoverageTour(navigator, tracker, start_pose, waypoints,
                          spin_steps, spin_pause, true);

  tracker->PrintFinalReport();

  tracker.reset();
  rclcpp::shutdown();
  return 0;
}

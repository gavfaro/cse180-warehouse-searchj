

#include <rclcpp/rclcpp.hpp>
#include "search/person_tracker.hpp"

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto tracker = std::make_shared<PersonTracker>();
  rclcpp::spin(tracker); // returns on Ctrl+C
  tracker->PrintFinalReport();
  rclcpp::shutdown();
  return 0;
}

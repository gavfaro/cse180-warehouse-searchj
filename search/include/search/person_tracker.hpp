
#pragma once

#include <array>
#include <deque>
#include <utility>
#include <mutex>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <set>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

struct Person
{
  int id;      // stable id for markers / printing
  double x, y; // running-average position in map
  double z;    // running-average height of the measured point (debug only)
  int count;   // number of detections merged into this person
  std::set<int64_t> frames; // image stamps (ns) this person was seen in
};

class PersonTracker : public rclcpp::Node
{
public:
  explicit PersonTracker(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
  ~PersonTracker() override;

  // Thread-safe accessors, callable from main() while the node spins elsewhere.
  std::vector<Person> GetPeople(bool confirmed_only = true);
  void PrintFinalReport();

private:
  // callbacks
  void detectionsCallback(const vision_msgs::msg::Detection2DArray::SharedPtr msg);
  void processPending(); // handles waiting detections whose depth image has arrived
  void handleDetections(const vision_msgs::msg::Detection2DArray &msg);
  void publishMarkers();

  // helpers (the depth/projection/TF part lives in projector.cpp, Person 2)
  void addObservation(double x, double y, double z, int64_t frame);
  std::vector<Person> mergedPeople(bool log);

  // parameters
  std::string detections_topic_, map_frame_;
  double merge_dist_;   // M
  double track_merge_dist_; // tracks closer than this are merged into one person
  int min_detections_;  // people seen fewer times are not reported
  double min_height_, max_height_;
  double min_score_;

  // data
  std::deque<std::pair<vision_msgs::msg::Detection2DArray::SharedPtr, rclcpp::Time>> pending_; // msg, wall time received
  std::vector<Person> people_;
  std::vector<std::array<double, 3>> raw_points_; // for debugging in RViz
  int next_id_ = 1;
  std::mutex mutex_;

  // ROS interfaces
  rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr det_sub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::TimerBase::SharedPtr marker_timer_;
  rclcpp::TimerBase::SharedPtr pending_timer_;
};

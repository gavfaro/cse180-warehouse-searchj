
#pragma once

#include <array>
#include <deque>
#include <mutex>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

struct Person
{
  int id;      // stable id for markers / printing
  double x, y; // running-average position in map
  double z;    // running-average height of the measured point (debug only)
  int count;   // number of detections merged into this person
};

class PersonTracker : public rclcpp::Node
{
public:
  explicit PersonTracker(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

  // Thread-safe accessors, callable from main() while the node spins elsewhere.
  std::vector<Person> GetPeople(bool confirmed_only = true);
  void PrintFinalReport();

private:
  // callbacks
  void cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg);
  void depthCallback(const sensor_msgs::msg::Image::SharedPtr msg);
  void detectionsCallback(const vision_msgs::msg::Detection2DArray::SharedPtr msg);
  void publishMarkers();

  // helpers
  sensor_msgs::msg::Image::SharedPtr findDepthImage(const rclcpp::Time &stamp);
  bool robustDepth(const sensor_msgs::msg::Image &depth,
                   double cx_box, double cy_box, double w_box, double h_box,
                   double &depth_out, int &n_valid);
  void addObservation(double x, double y, double z);
  void mergeCloseTracks();

  // parameters
  std::string depth_topic_, info_topic_, detections_topic_, map_frame_, camera_frame_override_;
  double merge_dist_;   // M
  int min_detections_;  // people seen fewer times are not reported
  double box_fraction_; // central fraction of the bbox used for depth
  double min_range_, max_range_;
  double body_offset_; // depth hits the front of the body; push the point this far back
  double min_height_, max_height_;
  double min_score_;
  double max_stamp_diff_; // seconds between detection and depth image

  // camera model
  bool have_info_ = false;
  double fx_ = 0, fy_ = 0, cx_ = 0, cy_ = 0;
  int info_width_ = 0, info_height_ = 0;

  // data
  std::deque<sensor_msgs::msg::Image::SharedPtr> depth_buffer_;
  std::vector<Person> people_;
  std::vector<std::array<double, 3>> raw_points_; // for debugging in RViz
  int next_id_ = 1;
  std::mutex mutex_;

  // ROS interfaces
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
  rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr det_sub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::TimerBase::SharedPtr marker_timer_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

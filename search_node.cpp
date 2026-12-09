#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tf2/time.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "search/waypoint_tour.hpp"

struct TrackedPerson {
  double x;
  double y;
  int count;
};

// Shared ROS 2 node state (function-style node, matching CSE 180 convention)
rclcpp::Node::SharedPtr nodeh;
std::shared_ptr<tf2_ros::Buffer> tf_buffer;
std::shared_ptr<tf2_ros::TransformListener> tf_listener;

rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_markers;
rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_info;
rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_depth;
rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr sub_dets;

sensor_msgs::msg::CameraInfo::ConstSharedPtr latest_camera_info;
std::deque<sensor_msgs::msg::Image::ConstSharedPtr> depth_buffer;
std::vector<TrackedPerson> found_people;

double merge_radius = 0.6;
double min_depth = 0.25;
double max_depth = 10.0;
double bbox_center_fraction = 0.45;
int min_detections_confirm = 2;

void camera_info_callback(const sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {
  latest_camera_info = msg;
}

void depth_callback(const sensor_msgs::msg::Image::ConstSharedPtr msg) {
  depth_buffer.push_back(msg);
  if (depth_buffer.size() > 30) {
    depth_buffer.pop_front();
  }
}

sensor_msgs::msg::Image::ConstSharedPtr find_closest_depth(const rclcpp::Time & stamp) {
  sensor_msgs::msg::Image::ConstSharedPtr best;
  double best_dt = std::numeric_limits<double>::infinity();
  for (const auto & d : depth_buffer) {
    double dt = std::abs((rclcpp::Time(d->header.stamp) - stamp).seconds());
    if (dt < best_dt) {
      best_dt = dt;
      best = d;
    }
  }
  if (best_dt > 0.35) {
    return nullptr;
  }
  return best;
}

bool extract_median_depth(
    const sensor_msgs::msg::Image & depth_msg,
    double cx_px, double cy_px, double w_px, double h_px,
    double & out_depth) {
  const int img_w = static_cast<int>(depth_msg.width);
  const int img_h = static_cast<int>(depth_msg.height);
  if (img_w <= 0 || img_h <= 0) {
    return false;
  }

  const double half_w = 0.5 * w_px * bbox_center_fraction;
  const double half_h = 0.5 * h_px * bbox_center_fraction;
  int u_min = std::max(0, static_cast<int>(std::floor(cx_px - half_w)));
  int u_max = std::min(img_w - 1, static_cast<int>(std::ceil(cx_px + half_w)));
  int v_min = std::max(0, static_cast<int>(std::floor(cy_px - half_h)));
  int v_max = std::min(img_h - 1, static_cast<int>(std::ceil(cy_px + half_h)));

  std::vector<double> valid_depths;
  valid_depths.reserve(static_cast<size_t>((u_max - u_min + 1) * (v_max - v_min + 1)));

  const bool is_32f = (depth_msg.encoding == "32FC1");
  const bool is_16u = (depth_msg.encoding == "16UC1");
  if (!is_32f && !is_16u) {
    RCLCPP_WARN_THROTTLE(nodeh->get_logger(), *nodeh->get_clock(), 5000,
      "Unsupported depth encoding: %s", depth_msg.encoding.c_str());
    return false;
  }

  for (int v = v_min; v <= v_max; ++v) {
    const uint8_t * row_ptr = depth_msg.data.data() + static_cast<size_t>(v) * depth_msg.step;
    for (int u = u_min; u <= u_max; ++u) {
      double d = 0.0;
      if (is_32f) {
        float val = 0.0f;
        std::memcpy(&val, row_ptr + static_cast<size_t>(u) * sizeof(float), sizeof(float));
        d = static_cast<double>(val);
      } else {
        uint16_t val = 0;
        std::memcpy(&val, row_ptr + static_cast<size_t>(u) * sizeof(uint16_t), sizeof(uint16_t));
        d = static_cast<double>(val) / 1000.0;
      }
      if (std::isfinite(d) && d >= min_depth && d <= max_depth) {
        valid_depths.push_back(d);
      }
    }
  }

  if (valid_depths.empty()) {
    return false;
  }

  size_t mid = valid_depths.size() / 2;
  std::nth_element(valid_depths.begin(), valid_depths.begin() + mid, valid_depths.end());
  out_depth = valid_depths[mid];
  return true;
}

void merge_detection(double mx, double my) {
  int best_idx = -1;
  double best_dist = merge_radius;
  for (size_t i = 0; i < found_people.size(); ++i) {
    double dist = std::hypot(found_people[i].x - mx, found_people[i].y - my);
    if (dist <= best_dist) {
      best_dist = dist;
      best_idx = static_cast<int>(i);
    }
  }

  if (best_idx >= 0) {
    auto & p = found_people[static_cast<size_t>(best_idx)];
    p.x = (p.x * p.count + mx) / static_cast<double>(p.count + 1);
    p.y = (p.y * p.count + my) / static_cast<double>(p.count + 1);
    p.count += 1;
  } else {
    found_people.push_back({mx, my, 1});
  }
}

void publish_markers() {
  visualization_msgs::msg::MarkerArray arr;

  visualization_msgs::msg::Marker clear_all;
  clear_all.action = visualization_msgs::msg::Marker::DELETEALL;
  arr.markers.push_back(clear_all);

  int confirmed_idx = 0;
  for (const auto & p : found_people) {
    if (p.count < min_detections_confirm) {
      continue;
    }
    ++confirmed_idx;

    visualization_msgs::msg::Marker cyl;
    cyl.header.frame_id = "map";
    cyl.header.stamp = nodeh->now();
    cyl.ns = "found_people";
    cyl.id = confirmed_idx * 2;
    cyl.type = visualization_msgs::msg::Marker::CYLINDER;
    cyl.action = visualization_msgs::msg::Marker::ADD;
    cyl.pose.position.x = p.x;
    cyl.pose.position.y = p.y;
    cyl.pose.position.z = 0.85;
    cyl.pose.orientation.w = 1.0;
    cyl.scale.x = 0.5;
    cyl.scale.y = 0.5;
    cyl.scale.z = 1.7;
    cyl.color.r = 0.1f;
    cyl.color.g = 0.9f;
    cyl.color.b = 0.2f;
    cyl.color.a = 0.85f;
    arr.markers.push_back(cyl);

    std::ostringstream oss;
    oss.precision(2);
    oss << std::fixed << "Person " << confirmed_idx
        << " (" << p.x << ", " << p.y << ") [" << p.count << "]";

    visualization_msgs::msg::Marker txt;
    txt.header.frame_id = "map";
    txt.header.stamp = nodeh->now();
    txt.ns = "found_people_labels";
    txt.id = confirmed_idx * 2 + 1;
    txt.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    txt.action = visualization_msgs::msg::Marker::ADD;
    txt.pose.position.x = p.x;
    txt.pose.position.y = p.y;
    txt.pose.position.z = 2.0;
    txt.pose.orientation.w = 1.0;
    txt.scale.z = 0.45;
    txt.color.r = 1.0f;
    txt.color.g = 1.0f;
    txt.color.b = 1.0f;
    txt.color.a = 1.0f;
    txt.text = oss.str();
    arr.markers.push_back(txt);
  }

  pub_markers->publish(arr);
}

void detections_callback(const vision_msgs::msg::Detection2DArray::ConstSharedPtr msg) {
  if (!latest_camera_info || msg->detections.empty()) {
    return;
  }

  rclcpp::Time img_stamp(msg->header.stamp);
  auto depth_msg = find_closest_depth(img_stamp);
  if (!depth_msg) {
    return;
  }

  const std::string & optical_frame = msg->header.frame_id.empty()
    ? latest_camera_info->header.frame_id
    : msg->header.frame_id;

  geometry_msgs::msg::TransformStamped tf_cam_to_map;
  try {
    tf_cam_to_map = tf_buffer->lookupTransform(
      "map", optical_frame, img_stamp, rclcpp::Duration::from_seconds(0.2));
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(nodeh->get_logger(), *nodeh->get_clock(), 3000,
      "TF2 lookup (%s -> map) failed: %s", optical_frame.c_str(), ex.what());
    return;
  }

  const double fx = latest_camera_info->k[0];
  const double cx = latest_camera_info->k[2];
  const double fy = latest_camera_info->k[4];
  const double cy = latest_camera_info->k[5];
  if (fx <= 0.0 || fy <= 0.0) {
    return;
  }

  bool updated = false;
  for (const auto & det : msg->detections) {
    const double u = det.bbox.center.position.x;
    const double v = det.bbox.center.position.y;
    double d = 0.0;
    if (!extract_median_depth(*depth_msg, u, v, det.bbox.size_x, det.bbox.size_y, d)) {
      continue;
    }

    geometry_msgs::msg::PointStamped pt_cam;
    pt_cam.header = msg->header;
    pt_cam.header.frame_id = optical_frame;
    pt_cam.point.x = ((u - cx) * d) / fx;
    pt_cam.point.y = ((v - cy) * d) / fy;
    pt_cam.point.z = d;

    geometry_msgs::msg::PointStamped pt_map;
    tf2::doTransform(pt_cam, pt_map, tf_cam_to_map);

    merge_detection(pt_map.point.x, pt_map.point.y);
    updated = true;
  }

  if (updated) {
    publish_markers();
  }
}

void print_final_results() {
  RCLCPP_INFO(nodeh->get_logger(), "================ FINAL PEOPLE FOUND ================");
  int confirmed = 0;
  for (const auto & p : found_people) {
    if (p.count >= min_detections_confirm) {
      ++confirmed;
      RCLCPP_INFO(nodeh->get_logger(),
        "Person %d: map=(%.3f, %.3f) | detections=%d",
        confirmed, p.x, p.y, p.count);
    }
  }
  if (confirmed == 0) {
    RCLCPP_INFO(nodeh->get_logger(),
      "No confirmed people found (min_detections=%d).", min_detections_confirm);
  }
  RCLCPP_INFO(nodeh->get_logger(), "Total confirmed people: %d", confirmed);
  RCLCPP_INFO(nodeh->get_logger(), "====================================================");
}

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);

  Navigator navigator(true, false);
  nodeh = rclcpp::Node::make_shared("search_node");

  nodeh->declare_parameter<std::string>("detections_topic", "/person_detections");
  nodeh->declare_parameter<std::string>("depth_topic", "/rgbd_camera/depth_image");
  nodeh->declare_parameter<std::string>("camera_info_topic", "/rgbd_camera/camera_info");
  nodeh->declare_parameter<std::string>("markers_topic", "/found_people_markers");
  nodeh->declare_parameter<double>("merge_radius", 0.6);
  nodeh->declare_parameter<double>("min_depth", 0.25);
  nodeh->declare_parameter<double>("max_depth", 10.0);
  nodeh->declare_parameter<double>("bbox_center_fraction", 0.45);
  nodeh->declare_parameter<int>("min_detections_confirm", 2);

  std::string det_topic = nodeh->get_parameter("detections_topic").as_string();
  std::string depth_topic = nodeh->get_parameter("depth_topic").as_string();
  std::string info_topic = nodeh->get_parameter("camera_info_topic").as_string();
  std::string markers_topic = nodeh->get_parameter("markers_topic").as_string();
  merge_radius = nodeh->get_parameter("merge_radius").as_double();
  min_depth = nodeh->get_parameter("min_depth").as_double();
  max_depth = nodeh->get_parameter("max_depth").as_double();
  bbox_center_fraction = nodeh->get_parameter("bbox_center_fraction").as_double();
  min_detections_confirm = nodeh->get_parameter("min_detections_confirm").as_int();

  tf_buffer = std::make_shared<tf2_ros::Buffer>(nodeh->get_clock());
  tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer);

  pub_markers = nodeh->create_publisher<visualization_msgs::msg::MarkerArray>(markers_topic, 10);
  sub_info = nodeh->create_subscription<sensor_msgs::msg::CameraInfo>(
    info_topic, rclcpp::SensorDataQoS(), camera_info_callback);
  sub_depth = nodeh->create_subscription<sensor_msgs::msg::Image>(
    depth_topic, rclcpp::SensorDataQoS(), depth_callback);
  sub_dets = nodeh->create_subscription<vision_msgs::msg::Detection2DArray>(
    det_topic, 10, detections_callback);

  RCLCPP_INFO(nodeh->get_logger(),
    "search_node started: det=%s, depth=%s, info=%s, M=%.2f m",
    det_topic.c_str(), depth_topic.c_str(), info_topic.c_str(), merge_radius);

  auto start_pose = search::defaultStartPose();
  auto waypoints = search::defaultWarehouseWaypoints();
  search::runCoverageTour(navigator, nodeh, start_pose, waypoints, 4, 0.6, true);

  print_final_results();
  rclcpp::shutdown();
  return 0;
}

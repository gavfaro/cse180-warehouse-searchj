
#include "search/person_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <tf2/exceptions.h>
#include <tf2/time.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer_interface.h>

using std::placeholders::_1;

PersonTracker::PersonTracker(const rclcpp::NodeOptions &options)
    : Node("person_tracker", options)
{

  depth_topic_ = declare_parameter<std::string>("depth_topic", "/rgbd_camera/depth_image");
  info_topic_ = declare_parameter<std::string>("camera_info_topic", "/rgbd_camera/camera_info");
  detections_topic_ = declare_parameter<std::string>("detections_topic", "/detections");
  map_frame_ = declare_parameter<std::string>("map_frame", "map");

  camera_frame_override_ = declare_parameter<std::string>("camera_frame", "");

  merge_dist_ = declare_parameter<double>("merge_distance", 0.6); // M in the assignment
  min_detections_ = declare_parameter<int>("min_detections", 3);  // >=2 required by spec
  box_fraction_ = declare_parameter<double>("box_fraction", 0.5); // central 50% of the box
  min_range_ = declare_parameter<double>("min_range", 0.3);       // camera near clip
  max_range_ = declare_parameter<double>("max_range", 8.0);       // set to your measured range
  body_offset_ = declare_parameter<double>("body_offset", 0.12);  // surface -> body center (m)
  min_height_ = declare_parameter<double>("min_height", 0.1);     // sanity check on z in map
  max_height_ = declare_parameter<double>("max_height", 2.2);
  min_score_ = declare_parameter<double>("min_score", 0.0);            // extra filter (detector already filters)
  max_stamp_diff_ = declare_parameter<double>("max_stamp_diff", 0.15); // s, detection vs depth image

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_); // own spin thread

  auto sensor_qos = rclcpp::SensorDataQoS(); // best effort, small queue
  info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      info_topic_, sensor_qos, std::bind(&PersonTracker::cameraInfoCallback, this, _1));
  depth_sub_ = create_subscription<sensor_msgs::msg::Image>(
      depth_topic_, sensor_qos, std::bind(&PersonTracker::depthCallback, this, _1));
  det_sub_ = create_subscription<vision_msgs::msg::Detection2DArray>(
      detections_topic_, 10, std::bind(&PersonTracker::detectionsCallback, this, _1));

  marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("people_markers", 10);
  marker_timer_ = create_wall_timer(std::chrono::milliseconds(500),
                                    std::bind(&PersonTracker::publishMarkers, this));

  RCLCPP_INFO(get_logger(), "PersonTracker ready: detections=%s depth=%s info=%s, M=%.2f, min_det=%d",
              detections_topic_.c_str(), depth_topic_.c_str(), info_topic_.c_str(),
              merge_dist_, min_detections_);
}

void PersonTracker::cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
{
  if (msg->k[0] <= 0.0 || msg->k[4] <= 0.0)
    return;
  bool first = !have_info_;
  fx_ = msg->k[0];
  fy_ = msg->k[4];
  cx_ = msg->k[2];
  cy_ = msg->k[5];
  info_width_ = msg->width;
  info_height_ = msg->height;
  have_info_ = true;
  if (first)
  {
    RCLCPP_INFO(get_logger(), "camera_info: %dx%d fx=%.2f fy=%.2f cx=%.2f cy=%.2f frame=%s",
                info_width_, info_height_, fx_, fy_, cx_, cy_, msg->header.frame_id.c_str());
  }
}

void PersonTracker::depthCallback(const sensor_msgs::msg::Image::SharedPtr msg)
{
  depth_buffer_.push_back(msg);
  while (depth_buffer_.size() > 40)
    depth_buffer_.pop_front(); // ~4 s at 10 Hz
}

sensor_msgs::msg::Image::SharedPtr PersonTracker::findDepthImage(const rclcpp::Time &stamp)
{
  sensor_msgs::msg::Image::SharedPtr best;
  double best_dt = std::numeric_limits<double>::max();
  for (const auto &img : depth_buffer_)
  {
    double dt = std::fabs((rclcpp::Time(img->header.stamp) - stamp).seconds());
    if (dt < best_dt)
    {
      best_dt = dt;
      best = img;
    }
  }
  if (!best || best_dt > max_stamp_diff_)
    return nullptr;
  return best;
}

bool PersonTracker::robustDepth(const sensor_msgs::msg::Image &depth,
                                double cx_box, double cy_box, double w_box, double h_box,
                                double &depth_out, int &n_valid)
{
  // bbox is in color-image pixels; rescale if the depth image has another resolution
  double sx = (info_width_ > 0) ? double(depth.width) / info_width_ : 1.0;
  double sy = (info_height_ > 0) ? double(depth.height) / info_height_ : 1.0;

  int u0 = int(std::floor((cx_box - 0.5 * box_fraction_ * w_box) * sx));
  int u1 = int(std::ceil((cx_box + 0.5 * box_fraction_ * w_box) * sx));
  int v0 = int(std::floor((cy_box - 0.5 * box_fraction_ * h_box) * sy));
  int v1 = int(std::ceil((cy_box + 0.5 * box_fraction_ * h_box) * sy));
  u0 = std::clamp(u0, 0, int(depth.width) - 1);
  u1 = std::clamp(u1, 0, int(depth.width) - 1);
  v0 = std::clamp(v0, 0, int(depth.height) - 1);
  v1 = std::clamp(v1, 0, int(depth.height) - 1);

  bool is_float = (depth.encoding == "32FC1");
  bool is_u16 = (depth.encoding == "16UC1" || depth.encoding == "mono16");
  if (!is_float && !is_u16)
  {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                          "Unsupported depth encoding %s", depth.encoding.c_str());
    return false;
  }

  std::vector<float> vals;
  vals.reserve((u1 - u0 + 1) * (v1 - v0 + 1));
  for (int v = v0; v <= v1; ++v)
  {
    const uint8_t *row = &depth.data[v * depth.step];
    for (int u = u0; u <= u1; ++u)
    {
      float d;
      if (is_float)
      {
        std::memcpy(&d, row + 4 * u, sizeof(float));
      }
      else
      {
        uint16_t mm;
        std::memcpy(&mm, row + 2 * u, sizeof(uint16_t));
        d = (mm == 0) ? std::numeric_limits<float>::quiet_NaN() : mm * 0.001f;
      }
      if (std::isfinite(d) && d >= min_range_ && d <= max_range_)
        vals.push_back(d);
    }
  }
  n_valid = int(vals.size());
  int n_total = (u1 - u0 + 1) * (v1 - v0 + 1);
  // need some minimum support, otherwise the "median" is meaningless
  if (n_valid < 5 || n_valid < 0.2 * n_total)
    return false;

  auto mid = vals.begin() + vals.size() / 2;
  std::nth_element(vals.begin(), mid, vals.end());
  depth_out = *mid;
  return true;
}

void PersonTracker::detectionsCallback(const vision_msgs::msg::Detection2DArray::SharedPtr msg)
{
  if (msg->detections.empty())
    return;
  if (!have_info_)
  {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "No camera_info yet, skipping detections");
    return;
  }

  rclcpp::Time stamp(msg->header.stamp);
  auto depth = findDepthImage(stamp);
  if (!depth)
  {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                         "No depth image within %.2f s of detection stamp %.3f (buffer %zu)",
                         max_stamp_diff_, stamp.seconds(), depth_buffer_.size());
    return;
  }

  std::string cam_frame = camera_frame_override_.empty() ? msg->header.frame_id
                                                         : camera_frame_override_;

  // Transform camera optical frame -> map AT THE IMAGE TIMESTAMP.
  // The robot may be spinning: using "latest" would rotate the point by however
  // much the robot turned during the detector's processing delay.
  geometry_msgs::msg::TransformStamped T_map_cam;
  try
  {
    T_map_cam = tf_buffer_->lookupTransform(map_frame_, cam_frame,
                                            tf2_ros::fromMsg(msg->header.stamp),
                                            tf2::durationFromSec(0.3));
  }
  catch (const tf2::TransformException &ex)
  {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                         "TF %s -> %s failed: %s", cam_frame.c_str(), map_frame_.c_str(), ex.what());
    return;
  }

  for (const auto &det : msg->detections)
  {
    // defensive: keep only "person" hypotheses above min_score
    bool is_person = det.results.empty(); // if detector sends no hypothesis, trust it
    for (const auto &r : det.results)
    {
      if (r.hypothesis.class_id == "person" || r.hypothesis.class_id == "0")
      {
        if (r.hypothesis.score >= min_score_)
          is_person = true;
      }
    }
    if (!is_person)
      continue;

    const double u = det.bbox.center.position.x;
    const double v = det.bbox.center.position.y;
    const double w = det.bbox.size_x;
    const double h = det.bbox.size_y;

    double d = 0.0;
    int n_valid = 0;
    if (!robustDepth(*depth, u, v, w, h, d, n_valid))
    {
      RCLCPP_DEBUG(get_logger(), "no reliable depth for box at (%.0f,%.0f)", u, v);
      continue;
    }

    // Gazebo depth is the z coordinate (distance along the optical axis), not the ray length.
    geometry_msgs::msg::PointStamped p_cam, p_map;
    p_cam.header = msg->header;
    p_cam.header.frame_id = cam_frame;
    const double z = d + body_offset_; // depth measures the front surface of the body
    p_cam.point.x = (u - cx_) * z / fx_;
    p_cam.point.y = (v - cy_) * z / fy_;
    p_cam.point.z = z;

    tf2::doTransform(p_cam, p_map, T_map_cam);

    // sanity check: the point should be at a plausible height for a person
    if (p_map.point.z < min_height_ || p_map.point.z > max_height_)
    {
      RCLCPP_DEBUG(get_logger(), "rejecting point at height %.2f", p_map.point.z);
      continue;
    }

    RCLCPP_INFO(get_logger(),
                "person: px=(%.0f,%.0f) d=%.2fm (%d px) cam=(%.2f,%.2f,%.2f) -> map=(%.2f,%.2f)",
                u, v, d, n_valid, p_cam.point.x, p_cam.point.y, p_cam.point.z,
                p_map.point.x, p_map.point.y);

    addObservation(p_map.point.x, p_map.point.y, p_map.point.z);
  }
}

void PersonTracker::addObservation(double x, double y, double z)
{
  std::lock_guard<std::mutex> lock(mutex_);

  raw_points_.push_back({x, y, z});
  if (raw_points_.size() > 1000)
    raw_points_.erase(raw_points_.begin());

  int best = -1;
  double best_dist = merge_dist_;
  for (size_t i = 0; i < people_.size(); ++i)
  {
    double dist = std::hypot(people_[i].x - x, people_[i].y - y);
    if (dist < best_dist)
    {
      best_dist = dist;
      best = int(i);
    }
  }

  if (best >= 0)
  {
    Person &p = people_[best];
    p.count += 1;
    p.x += (x - p.x) / p.count; // running (incremental) mean
    p.y += (y - p.y) / p.count;
    p.z += (z - p.z) / p.count;
    if (p.count == min_detections_)
    {
      RCLCPP_INFO(get_logger(), "*** Confirmed person %d at (%.2f, %.2f)", p.id, p.x, p.y);
    }
  }
  else
  {
    people_.push_back(Person{next_id_++, x, y, z, 1});
    RCLCPP_INFO(get_logger(), "new candidate %d at (%.2f, %.2f)", people_.back().id, x, y);
  }

  mergeCloseTracks();
}

// Two tracks can drift to within M of each other (e.g. the first detection of a
// person was noisy and started a second track). Merge them, weighting by count.
// Called with mutex_ held.
void PersonTracker::mergeCloseTracks()
{
  bool merged = true;
  while (merged)
  {
    merged = false;
    for (size_t i = 0; i < people_.size() && !merged; ++i)
    {
      for (size_t j = i + 1; j < people_.size() && !merged; ++j)
      {
        Person &a = people_[i];
        Person &b = people_[j];
        if (std::hypot(a.x - b.x, a.y - b.y) < merge_dist_)
        {
          int n = a.count + b.count;
          a.x = (a.x * a.count + b.x * b.count) / n;
          a.y = (a.y * a.count + b.y * b.count) / n;
          a.z = (a.z * a.count + b.z * b.count) / n;
          a.count = n;
          RCLCPP_INFO(get_logger(), "merged track %d into %d", b.id, a.id);
          people_.erase(people_.begin() + j);
          merged = true;
        }
      }
    }
  }
}

void PersonTracker::publishMarkers()
{
  visualization_msgs::msg::MarkerArray arr;
  auto now = this->now();

  visualization_msgs::msg::Marker clear;
  clear.header.frame_id = map_frame_;
  clear.header.stamp = now;
  clear.action = visualization_msgs::msg::Marker::DELETEALL;
  arr.markers.push_back(clear);

  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto &p : people_)
  {
    bool confirmed = p.count >= min_detections_;

    visualization_msgs::msg::Marker m;
    m.header.frame_id = map_frame_;
    m.header.stamp = now;
    m.ns = confirmed ? "people" : "candidates";
    m.id = p.id;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.pose.orientation.w = 1.0;
    if (confirmed)
    {
      m.type = visualization_msgs::msg::Marker::CYLINDER;
      m.scale.x = m.scale.y = 0.5;
      m.scale.z = 1.7;
      m.pose.position.x = p.x;
      m.pose.position.y = p.y;
      m.pose.position.z = 0.85;
      m.color.r = 0.1;
      m.color.g = 0.9;
      m.color.b = 0.2;
      m.color.a = 0.8;
    }
    else
    {
      m.type = visualization_msgs::msg::Marker::SPHERE;
      m.scale.x = m.scale.y = m.scale.z = 0.25;
      m.pose.position.x = p.x;
      m.pose.position.y = p.y;
      m.pose.position.z = 0.3;
      m.color.r = 0.6;
      m.color.g = 0.6;
      m.color.b = 0.6;
      m.color.a = 0.8;
    }
    arr.markers.push_back(m);

    if (confirmed)
    {
      visualization_msgs::msg::Marker t = m;
      t.ns = "labels";
      t.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      t.pose.position.z = 2.0;
      t.scale.x = t.scale.y = 0.0;
      t.scale.z = 0.35;
      t.color.r = t.color.g = t.color.b = 0.0;
      t.color.a = 1.0;
      char buf[96];
      std::snprintf(buf, sizeof(buf), "P%d (%.2f, %.2f) n=%d", p.id, p.x, p.y, p.count);
      t.text = buf;
      arr.markers.push_back(t);
    }
  }

  if (!raw_points_.empty())
  {
    visualization_msgs::msg::Marker raw;
    raw.header.frame_id = map_frame_;
    raw.header.stamp = now;
    raw.ns = "raw_detections";
    raw.id = 0;
    raw.type = visualization_msgs::msg::Marker::SPHERE_LIST;
    raw.action = visualization_msgs::msg::Marker::ADD;
    raw.pose.orientation.w = 1.0;
    raw.scale.x = raw.scale.y = raw.scale.z = 0.06;
    raw.color.r = 1.0;
    raw.color.g = 0.3;
    raw.color.b = 0.0;
    raw.color.a = 0.7;
    for (const auto &q : raw_points_)
    {
      geometry_msgs::msg::Point pt;
      pt.x = q[0];
      pt.y = q[1];
      pt.z = q[2];
      raw.points.push_back(pt);
    }
    arr.markers.push_back(raw);
  }

  marker_pub_->publish(arr);
}

std::vector<Person> PersonTracker::GetPeople(bool confirmed_only)
{
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<Person> out;
  for (const auto &p : people_)
  {
    if (!confirmed_only || p.count >= min_detections_)
      out.push_back(p);
  }
  return out;
}

void PersonTracker::PrintFinalReport()
{
  std::vector<Person> all = GetPeople(false);
  int rejected = 0;
  std::printf("\n================ PEOPLE FOUND ================\n");
  std::printf("  %-4s %10s %10s %12s\n", "id", "x [m]", "y [m]", "detections");
  int k = 0;
  for (const auto &p : all)
  {
    if (p.count < min_detections_)
    {
      ++rejected;
      continue;
    }
    std::printf("  P%-3d %10.2f %10.2f %12d\n", p.id, p.x, p.y, p.count);
    ++k;
  }
  std::printf("  total: %d person(s)  (%d candidate(s) with < %d detections ignored)\n",
              k, rejected, min_detections_);
  std::printf("==============================================\n\n");
  std::fflush(stdout);
}

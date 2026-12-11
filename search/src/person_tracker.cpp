
#include "search/person_tracker.hpp"
#include "search/projector.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>


using std::placeholders::_1;

PersonTracker::PersonTracker(const rclcpp::NodeOptions &options)
    : Node("person_tracker", options)
{

  detections_topic_ = declare_parameter<std::string>("detections_topic", "/detections");
  map_frame_ = declare_parameter<std::string>("map_frame", "map");

  merge_dist_ = declare_parameter<double>("merge_distance", 0.6); // M in the assignment
  // Two tracks closer than this are the same person, unless both were seen in the same
  // image (then they are two people standing close). One person seen from two places
  // gave tracks 0.6-1.0 m apart.
  track_merge_dist_ = declare_parameter<double>("track_merge_distance", 1.5);
  min_detections_ = declare_parameter<int>("min_detections", 5);  // >=2 required by spec; 3 let a chair through
  min_height_ = declare_parameter<double>("min_height", 0.1);     // sanity check on z in map
  max_height_ = declare_parameter<double>("max_height", 2.2);
  min_score_ = declare_parameter<double>("min_score", 0.0); // extra filter (detector already filters)

  // Geometry (Person 2, projector.cpp): depth matching, median depth, pinhole, TF to map
  ProjectorConfig cfg;
  cfg.depth_topic = declare_parameter<std::string>("depth_topic", cfg.depth_topic);
  cfg.info_topic = declare_parameter<std::string>("camera_info_topic", cfg.info_topic);
  cfg.map_frame = map_frame_;
  cfg.box_fraction = declare_parameter<double>("box_fraction", cfg.box_fraction);
  cfg.min_depth = declare_parameter<double>("min_range", cfg.min_depth);
  cfg.max_depth = declare_parameter<double>("max_range", 8.0); // set to your measured range
  cfg.body_offset = declare_parameter<double>("body_offset", cfg.body_offset);
  cfg.max_stamp_diff = declare_parameter<double>("max_stamp_diff", cfg.max_stamp_diff);
  cfg.max_person_width = declare_parameter<double>("max_person_width", cfg.max_person_width);
  cfg.min_person_height = declare_parameter<double>("min_person_height", cfg.min_person_height);
  cfg.min_aspect = declare_parameter<double>("min_aspect", cfg.min_aspect);
  initProjector(this, cfg);

  det_sub_ = create_subscription<vision_msgs::msg::Detection2DArray>(
      detections_topic_, 10, std::bind(&PersonTracker::detectionsCallback, this, _1));

  marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("people_markers", 10);
  marker_timer_ = create_wall_timer(std::chrono::milliseconds(500),
                                    std::bind(&PersonTracker::publishMarkers, this));
  pending_timer_ = create_wall_timer(std::chrono::milliseconds(50),
                                     std::bind(&PersonTracker::processPending, this));

  RCLCPP_INFO(get_logger(), "PersonTracker ready: detections=%s depth=%s info=%s, M=%.2f, min_det=%d",
              detections_topic_.c_str(), cfg.depth_topic.c_str(), cfg.info_topic.c_str(),
              merge_dist_, min_detections_);
}

PersonTracker::~PersonTracker()
{
  shutdownProjector();
}

void PersonTracker::detectionsCallback(const vision_msgs::msg::Detection2DArray::SharedPtr msg)
{
  if (msg->detections.empty())
    return;
  // The depth image taken with this color image usually arrives later (~0.6 s in
  // the sim), so park the detections until it does.
  pending_.emplace_back(msg, rclcpp::Clock(RCL_STEADY_TIME).now());
  processPending();
}

void PersonTracker::processPending()
{
  const auto now = rclcpp::Clock(RCL_STEADY_TIME).now();
  while (!pending_.empty())
  {
    auto [msg, received] = pending_.front();
    rclcpp::Time stamp(msg->header.stamp);
    DepthMatch status = depthStatus(stamp);
    if (status == DepthMatch::WAIT && (now - received).seconds() < 2.0)
      break; // depth images arrive in stamp order: later detections must wait too
    pending_.pop_front();
    if (status == DepthMatch::READY)
      handleDetections(*msg);
    else
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "no depth image for detections at %.3f, skipped", stamp.seconds());
  }
}

void PersonTracker::handleDetections(const vision_msgs::msg::Detection2DArray &msg)
{
  // the header is the color image header, copied unchanged by the detector:
  // its stamp is when the image was taken, which toMap uses for depth and TF
  rclcpp::Time stamp(msg.header.stamp);

  for (const auto &det : msg.detections)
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

    // Person 2's geometry: box -> median depth -> optical frame -> map
    auto p = toMap(det, stamp);
    if (!p)
      continue; // toMap logs why (throttled)

    // sanity check: the point should be at a plausible height for a person
    if (p->z < min_height_ || p->z > max_height_)
    {
      RCLCPP_DEBUG(get_logger(), "rejecting point at height %.2f", p->z);
      continue;
    }

    RCLCPP_INFO(get_logger(), "person: px=(%.0f,%.0f) %.0fx%.0f -> map=(%.2f,%.2f)",
                det.bbox.center.position.x, det.bbox.center.position.y,
                det.bbox.size_x, det.bbox.size_y, p->x, p->y);

    addObservation(p->x, p->y, p->z, stamp.nanoseconds());
  }
}

void PersonTracker::addObservation(double x, double y, double z, int64_t frame)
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
    p.frames.insert(frame);
    if (p.count == min_detections_)
    {
      RCLCPP_INFO(get_logger(), "*** Confirmed person %d at (%.2f, %.2f)", p.id, p.x, p.y);
    }
  }
  else
  {
    people_.push_back(Person{next_id_++, x, y, z, 1, {frame}});
    RCLCPP_INFO(get_logger(), "new candidate %d at (%.2f, %.2f)", people_.back().id, x, y);
  }
}

// One person seen from two places (e.g. while driving past, then from a waypoint) can
// give two tracks up to ~1 m apart. Merge tracks closer than track_merge_distance,
// weighting by count, but never two tracks seen in the same image: those are two people.
// Called with mutex_ held.
// Called with mutex_ held. Works on a copy, so tracks stay apart while the search runs
// and are only combined when we show or report them (by then we know every image each
// track was seen in).
std::vector<Person> PersonTracker::mergedPeople(bool log)
{
  std::vector<Person> out = people_;
  bool merged = true;
  while (merged)
  {
    merged = false;
    for (size_t i = 0; i < out.size() && !merged; ++i)
    {
      for (size_t j = i + 1; j < out.size() && !merged; ++j)
      {
        Person &a = out[i];
        Person &b = out[j];
        bool seen_together = false;
        for (int64_t f : b.frames)
          if (a.frames.count(f)) { seen_together = true; break; }
        if (!seen_together && std::hypot(a.x - b.x, a.y - b.y) < track_merge_dist_)
        {
          int n = a.count + b.count;
          a.x = (a.x * a.count + b.x * b.count) / n;
          a.y = (a.y * a.count + b.y * b.count) / n;
          a.z = (a.z * a.count + b.z * b.count) / n;
          a.count = n;
          a.frames.insert(b.frames.begin(), b.frames.end());
          if (log)
            RCLCPP_INFO(get_logger(), "merged track %d into %d", b.id, a.id);
          out.erase(out.begin() + j);
          merged = true;
        }
      }
    }
  }
  return out;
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
  for (const auto &p : mergedPeople(false))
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
  for (const auto &p : mergedPeople(false))
  {
    if (!confirmed_only || p.count >= min_detections_)
      out.push_back(p);
  }
  return out;
}

void PersonTracker::PrintFinalReport()
{
  std::vector<Person> all;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    all = mergedPeople(true);
  }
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

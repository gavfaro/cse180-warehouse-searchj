// Person 2: geometry. Turns a 2D person detection into a point in the map frame.
//
// Usage (the PersonTracker does this):
//   initProjector(this, cfg);                   // once, in the node's constructor
//   auto p = toMap(det, rclcpp::Time(msg->header.stamp));
//   if (p) { ... p->x, p->y, p->z are in map ... }
#pragma once

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <vision_msgs/msg/detection2_d.hpp>
#include <optional>
#include <string>

struct ProjectorConfig
{
    std::string depth_topic = "/rgbd_camera/depth_image";
    std::string info_topic = "/rgbd_camera/camera_info";
    std::string map_frame = "map";
    size_t depth_queue = 30;          // depth images kept, 3 s at 10 Hz
    double max_stamp_diff = 0.05;     // max |depth stamp - detection stamp| [s]
    double box_fraction = 0.5;        // central 50% of the box is used for the depth
    double min_valid_fraction = 0.2;  // need this share of valid pixels in that region
    double min_depth = 0.3;           // camera near clip [m]
    double max_depth = 10.0;          // farther depths are not trusted [m]
    double body_offset = 0.15;        // camera sees the front of the body, push to its center [m]
    double tf_timeout = 0.1;          // wait this long for the transform [s]
    double max_person_width = 0.8;    // reject boxes wider than this at the measured depth [m]
    double min_person_height = 0.8;   // reject boxes shorter than this at the measured depth [m]
    double min_aspect = 1.8;          // reject boxes with height/width below this (chairs)
};

// Creates the depth and camera_info subscriptions and the TF listener on node.
// node must outlive the projector (call shutdownProjector() before destroying it).
void initProjector(rclcpp::Node *node, const ProjectorConfig &cfg = ProjectorConfig());

// Map-frame position of the person in det, or nothing if any step fails
// (no matching depth image, no valid depth in the box, no intrinsics yet, TF failed).
// stamp must be the detection header stamp, which is the color image stamp.
std::optional<geometry_msgs::msg::Point> toMap(const vision_msgs::msg::Detection2D &det,
                                               const rclcpp::Time &stamp);

// Is the depth image for a detection taken at stamp available?
// In the sim the depth images arrive ~0.6 s after the color images (slower bridge),
// so a detection usually arrives BEFORE its depth image: callers wait (WAIT) and retry.
enum class DepthMatch
{
    READY,   // the matching depth image is in the queue: call toMap now
    WAIT,    // not here yet, but newer depth images have not passed stamp: retry later
    MISSING  // depth images newer than stamp arrived, so this one was dropped: give up
};
DepthMatch depthStatus(const rclcpp::Time &stamp);

// Stamp of the newest depth image received, false if none yet (used for testing).
bool latestDepthStamp(rclcpp::Time &stamp);

// Releases the subscriptions and TF objects.
void shutdownProjector();

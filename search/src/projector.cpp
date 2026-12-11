// Person 2: geometry. See projector.hpp for how to use it.
#include <algorithm>
#include "search/projector.hpp"
#include "search/projector_math.hpp"

#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <cmath>
#include <deque>
#include <mutex>
#include <string>

// variables shared by the callbacks and toMap
namespace
{
rclcpp::Node *pnode = nullptr;
ProjectorConfig cfg;
rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depthSub;
rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr infoSub;
std::shared_ptr<tf2_ros::Buffer> tfBuffer;
std::shared_ptr<tf2_ros::TransformListener> tfListener;
std::deque<sensor_msgs::msg::Image::SharedPtr> depthQueue; // oldest at the front
Intrinsics K;
bool haveK = false;
std::string opticalFrame; // read from camera_info / image headers
std::mutex mtx;           // in case the node runs in a MultiThreadedExecutor
}

// the depth callback only stores the image, newest at the back
void depthCallback(const sensor_msgs::msg::Image::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(mtx);
    depthQueue.push_back(msg);
    while (depthQueue.size() > cfg.depth_queue)
        depthQueue.pop_front();
}

// intrinsics are constant, so read them once
void infoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(mtx);
    if (haveK)
        return;
    // K is row major: [fx 0 cx; 0 fy cy; 0 0 1]
    K.fx = msg->k[0];
    K.cx = msg->k[2];
    K.fy = msg->k[4];
    K.cy = msg->k[5];
    if (K.fx <= 0.0 || K.fy <= 0.0)
        return; // not filled in yet
    haveK = true;
    opticalFrame = msg->header.frame_id;
    RCLCPP_INFO(pnode->get_logger(), "Camera %ux%u in %s: fx=%.1f fy=%.1f cx=%.1f cy=%.1f",
                msg->width, msg->height, opticalFrame.c_str(), K.fx, K.fy, K.cx, K.cy);
}

// depth image whose stamp is closest to stamp, if it is within cfg.max_stamp_diff.
// The detector is slower than the camera, so the newest depth image is usually
// newer than the detection; using it would project with the wrong depth.
sensor_msgs::msg::Image::SharedPtr findDepth(const rclcpp::Time &stamp)
{
    sensor_msgs::msg::Image::SharedPtr best;
    double bestDt = cfg.max_stamp_diff;
    for (const auto &img : depthQueue)
    {
        double dt = std::fabs((rclcpp::Time(img->header.stamp) - stamp).seconds());
        if (dt <= bestDt)
        {
            bestDt = dt;
            best = img;
        }
    }
    return best;
}

void initProjector(rclcpp::Node *node, const ProjectorConfig &config)
{
    pnode = node;
    cfg = config;
    tfBuffer = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    tfListener = std::make_shared<tf2_ros::TransformListener>(*tfBuffer);
    // sensor data QoS (best effort) matches both reliable and best effort publishers
    depthSub = node->create_subscription<sensor_msgs::msg::Image>(
        cfg.depth_topic, rclcpp::SensorDataQoS(), &depthCallback);
    infoSub = node->create_subscription<sensor_msgs::msg::CameraInfo>(
        cfg.info_topic, rclcpp::SensorDataQoS(), &infoCallback);
}

std::optional<geometry_msgs::msg::Point> toMap(const vision_msgs::msg::Detection2D &det,
                                               const rclcpp::Time &stamp)
{
    auto &clk = *pnode->get_clock();
    auto log = pnode->get_logger();

    sensor_msgs::msg::Image::SharedPtr depth;
    Intrinsics k;
    {
        std::lock_guard<std::mutex> lock(mtx);
        if (!haveK)
        {
            RCLCPP_WARN_THROTTLE(log, clk, 2000, "toMap: no camera_info yet");
            return std::nullopt;
        }
        k = K;
        depth = findDepth(stamp);
    }
    if (!depth)
    {
        RCLCPP_WARN_THROTTLE(log, clk, 2000, "toMap: no depth image within %.2f s of %.3f",
                             cfg.max_stamp_diff, stamp.seconds());
        return std::nullopt;
    }

    // 1. depth: median of the valid pixels in the central part of the box.
    // Color and depth come from the same Gazebo rgbd sensor, so box pixels
    // index the depth image directly (same 320x240 size, same frame).
    double u = det.bbox.center.position.x;
    double v = det.bbox.center.position.y;
    auto d = medianDepth(depth->data, depth->encoding, depth->step,
                         depth->width, depth->height,
                         u, v, det.bbox.size_x, det.bbox.size_y,
                         cfg.box_fraction, cfg.min_depth, cfg.max_depth,
                         cfg.min_valid_fraction);
    if (!d)
    {
        RCLCPP_WARN_THROTTLE(log, clk, 2000, "toMap: no valid depth in box (encoding %s)",
                             depth->encoding.c_str());
        return std::nullopt;
    }

    // sanity check: a person is ~0.5 m wide. A box much wider than that at this depth
    // means the depth is not on the person (seen in the practice world right next to a
    // person: a 113 px box at d = 2.07 m is 1.05 m wide), so do not place it on the map.
    double width = metricWidth(det.bbox.size_x, *d, k.fx);
    if (width > cfg.max_person_width)
    {
        RCLCPP_DEBUG(log, "toMap: box %.0fx%.0f at d=%.2f is %.2f m wide, rejected",
                     det.bbox.size_x, det.bbox.size_y, *d, width);
        return std::nullopt;
    }

    // sanity check: a standing person is ~1.7 m tall. A box much shorter than that at
    // this depth is not a whole person (seen in the demo world: a chair detected as a
    // 21x24 px box about 5 m away, i.e. ~0.55 m tall). Skip the check when the box is
    // cut off by the top or bottom of the image (person very close).
    double top = v - det.bbox.size_y / 2.0, bottom = v + det.bbox.size_y / 2.0;
    bool clipped = top <= 2.0 || bottom >= double(depth->height) - 2.0;
    double height = metricWidth(det.bbox.size_y, *d, k.fy);  // same formula, vertical
    if (!clipped && height < cfg.min_person_height)
    {
        RCLCPP_INFO(log, "box %.0fx%.0f at d=%.2f is only %.2f m tall, not a person: rejected",
                    det.bbox.size_x, det.bbox.size_y, *d, height);
        return std::nullopt;
    }

    // shape check: a standing person's box is tall and thin. In all our runs, people's
    // boxes had height/width >= 2.0, chairs <= 1.52. A box cut off by the image edge
    // (person close) can be squarer, so it is not checked.
    double aspect = det.bbox.size_y / std::max(det.bbox.size_x, 1.0);
    if (!clipped && aspect < cfg.min_aspect)
    {
        RCLCPP_INFO(log, "box %.0fx%.0f has height/width %.2f, too square for a standing person: rejected",
                    det.bbox.size_x, det.bbox.size_y, aspect);
        return std::nullopt;
    }

    // 2. back-projection in the optical frame (z forward, x right, y down)
    OpticalPoint pc = backProject(k, u, v, *d + cfg.body_offset);

    // 3. optical frame -> map with TF2, at the time the image was taken,
    // so a robot that is spinning does not smear the point into an arc
    geometry_msgs::msg::PointStamped pOpt;
    pOpt.header = depth->header; // frame: oakd_rgb_camera_optical_frame
    pOpt.point.x = pc.x;
    pOpt.point.y = pc.y;
    pOpt.point.z = pc.z;

    geometry_msgs::msg::TransformStamped optToMap;
    try
    {
        optToMap = tfBuffer->lookupTransform(cfg.map_frame, pOpt.header.frame_id,
                                             rclcpp::Time(pOpt.header.stamp),
                                             rclcpp::Duration::from_seconds(cfg.tf_timeout));
    }
    catch (const tf2::ExtrapolationException &ex)
    {
        // stamp older than the TF buffer, or newer than the last /tf (e.g. AMCL lag)
        RCLCPP_WARN_THROTTLE(log, clk, 2000, "toMap: TF extrapolation: %s", ex.what());
        return std::nullopt;
    }
    catch (const tf2::TransformException &ex)
    {
        RCLCPP_WARN_THROTTLE(log, clk, 2000, "toMap: TF failed: %s", ex.what());
        return std::nullopt;
    }

    geometry_msgs::msg::PointStamped pMap;
    tf2::doTransform(pOpt, pMap, optToMap);

    RCLCPP_DEBUG(log, "box (%.0f,%.0f) %.0fx%.0f d=%.2f -> optical (%.2f,%.2f,%.2f) -> map (%.2f,%.2f)",
                 u, v, det.bbox.size_x, det.bbox.size_y, *d, pc.x, pc.y, pc.z, pMap.point.x, pMap.point.y);
    return pMap.point;
}

DepthMatch depthStatus(const rclcpp::Time &stamp)
{
    std::lock_guard<std::mutex> lock(mtx);
    if (findDepth(stamp))
        return DepthMatch::READY;
    if (depthQueue.empty())
        return DepthMatch::WAIT;
    rclcpp::Time newest(depthQueue.back()->header.stamp);
    if ((newest - stamp).seconds() > cfg.max_stamp_diff)
        return DepthMatch::MISSING; // depth stream already went past this stamp
    return DepthMatch::WAIT;
}

bool latestDepthStamp(rclcpp::Time &stamp)
{
    std::lock_guard<std::mutex> lock(mtx);
    if (depthQueue.empty())
        return false;
    stamp = rclcpp::Time(depthQueue.back()->header.stamp);
    return true;
}

void shutdownProjector()
{
    depthSub.reset();
    infoSub.reset();
    tfListener.reset();
    tfBuffer.reset();
    depthQueue.clear();
    pnode = nullptr;
}

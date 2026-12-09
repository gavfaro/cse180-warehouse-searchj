// Person 2: standalone test for the projector, no tracker or navigation needed.
//
// Normal mode: projects every "person" box on /detections and draws it.
// Fake mode (-p fake:=true): no detector needed. Pretends there is a person
// box in the middle of the image twice a second. Drive with teleop so a
// person is in the center of the camera view and check the printed map point.
#include "search/projector.hpp"

#include <rclcpp/rclcpp.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <chrono>
#include <deque>
#include <memory>

using namespace std::chrono_literals;

const std::string DETECTION_TOPIC = "detections";
const std::string PERSON_CLASS = "person";

// variables the callbacks share
rclcpp::Node::SharedPtr node;
rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markerPub;
int markerId = 0;
// detections wait here until their depth image arrives (~0.6 s later in the sim)
std::deque<vision_msgs::msg::Detection2DArray::SharedPtr> pending;

// draws one red sphere per projected detection on /raw_detections
void draw(const geometry_msgs::msg::Point &p)
{
    visualization_msgs::msg::Marker m;
    m.header.frame_id = "map";
    m.header.stamp = node->now();
    m.ns = "raw_detections";
    m.id = markerId++;
    m.type = visualization_msgs::msg::Marker::SPHERE;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.pose.position = p;
    m.pose.position.z = 0.0;
    m.pose.orientation.w = 1.0;
    m.scale.x = m.scale.y = m.scale.z = 0.15;
    m.color.r = 1.0;
    m.color.a = 0.8;
    visualization_msgs::msg::MarkerArray arr;
    arr.markers.push_back(m);
    markerPub->publish(arr);
}

void project(const vision_msgs::msg::Detection2D &det, const rclcpp::Time &stamp)
{
    auto p = toMap(det, stamp);
    if (!p)
        return; // toMap already printed why
    RCLCPP_INFO(node->get_logger(), "stamp %.3f box (%.0f,%.0f) %.0fx%.0f -> map x=%.2f y=%.2f",
                stamp.seconds(), det.bbox.center.position.x, det.bbox.center.position.y,
                det.bbox.size_x, det.bbox.size_y, p->x, p->y);
    draw(*p);
}

void handle(const vision_msgs::msg::Detection2DArray &msg)
{
    // the header is the color image header, copied unchanged by the detector
    rclcpp::Time stamp(msg.header.stamp);
    for (const auto &det : msg.detections)
    {
        if (det.results.empty() || det.results[0].hypothesis.class_id != PERSON_CLASS)
            continue;
        project(det, stamp);
    }
}

void detectionCallback(const vision_msgs::msg::Detection2DArray::SharedPtr msg)
{
    if (!msg->detections.empty())
        pending.push_back(msg);
}

// every 50 ms: project the detections whose depth image has arrived
void processPending()
{
    while (!pending.empty())
    {
        DepthMatch status = depthStatus(rclcpp::Time(pending.front()->header.stamp));
        if (status == DepthMatch::WAIT)
            break;
        if (status == DepthMatch::READY)
            handle(*pending.front());
        else
            RCLCPP_WARN(node->get_logger(), "no depth image for a detection, skipped");
        pending.pop_front();
    }
}

// fake mode: a 40x100 box in the middle of the 320x240 image
void fakeTick()
{
    rclcpp::Time stamp;
    if (!latestDepthStamp(stamp))
    {
        RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 2000,
                             "No depth image received yet: is the sim running and use_sim_time set?");
        return;
    }
    vision_msgs::msg::Detection2D det;
    det.bbox.center.position.x = 160.0;
    det.bbox.center.position.y = 120.0;
    det.bbox.size_x = 40.0;
    det.bbox.size_y = 100.0;
    project(det, stamp);
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    node = rclcpp::Node::make_shared("geometry_test");
    bool fake = node->declare_parameter<bool>("fake", false);

    initProjector(node.get());
    markerPub = node->create_publisher<visualization_msgs::msg::MarkerArray>("raw_detections", 10);

    rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr sub;
    rclcpp::TimerBase::SharedPtr timer;
    if (fake)
    {
        RCLCPP_INFO(node->get_logger(), "Fake mode: projecting the image center every 0.5 s");
        timer = node->create_wall_timer(500ms, &fakeTick);
    }
    else
    {
        sub = node->create_subscription<vision_msgs::msg::Detection2DArray>(
            DETECTION_TOPIC, 10, &detectionCallback);
        timer = node->create_wall_timer(50ms, &processPending);
    }

    rclcpp::spin(node);

    // release ROS objects before shutdown
    timer.reset();
    sub.reset();
    markerPub.reset();
    shutdownProjector();
    node.reset();
    rclcpp::shutdown();
    return 0;
}

// Person 2: the math behind the projection, kept free of ROS subscriptions
// so it can be unit tested without Gazebo.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <optional>
#include <string>
#include <vector>

// Pinhole intrinsics, read from camera_info K = [fx 0 cx; 0 fy cy; 0 0 1]
struct Intrinsics
{
    double fx = 0.0;
    double fy = 0.0;
    double cx = 0.0;
    double cy = 0.0;
};

// A point in the camera optical frame: x right, y down, z forward (out of the lens)
struct OpticalPoint
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

// Depth of one pixel in metres, or a negative number when there is no return.
// 32FC1: metres, no return is NaN or +inf (what Gazebo publishes).
// 16UC1: millimetres, no return is 0 (what a real OAK-D / RealSense publishes).
inline double pixelDepth(const std::vector<uint8_t> &data, const std::string &encoding,
                         uint32_t step, int u, int v)
{
    if (encoding == "32FC1")
    {
        float d;
        std::memcpy(&d, &data[v * step + u * sizeof(float)], sizeof(float));
        if (!std::isfinite(d) || d <= 0.0f)
            return -1.0;
        return d;
    }
    if (encoding == "16UC1" || encoding == "mono16")
    {
        uint16_t mm;
        std::memcpy(&mm, &data[v * step + u * sizeof(uint16_t)], sizeof(uint16_t));
        if (mm == 0)
            return -1.0;
        return mm / 1000.0;
    }
    return -1.0; // unknown encoding
}

// Median of the valid depths in the central part of a box.
// (cu, cv) is the box center and (w, h) its size, in pixels.
// frac = 0.5 keeps the central 50% of the width and of the height, which
// keeps the background around the person's outline out of the estimate.
// If fewer than minValidFrac of those pixels (or fewer than 5) are valid, the box
// mostly sees nothing and the median is not trusted.
inline std::optional<double> medianDepth(const std::vector<uint8_t> &data, const std::string &encoding,
                                         uint32_t step, int imgW, int imgH,
                                         double cu, double cv, double w, double h,
                                         double frac, double minD, double maxD,
                                         double minValidFrac = 0.0)
{
    int u0 = std::max(0, (int)std::floor(cu - 0.5 * frac * w));
    int u1 = std::min(imgW - 1, (int)std::ceil(cu + 0.5 * frac * w));
    int v0 = std::max(0, (int)std::floor(cv - 0.5 * frac * h));
    int v1 = std::min(imgH - 1, (int)std::ceil(cv + 0.5 * frac * h));
    if (u0 > u1 || v0 > v1)
        return std::nullopt;

    std::vector<double> depths;
    for (int v = v0; v <= v1; v++)
    {
        for (int u = u0; u <= u1; u++)
        {
            double d = pixelDepth(data, encoding, step, u, v);
            if (d >= minD && d <= maxD) // skips no-return (negative) and out-of-range
                depths.push_back(d);
        }
    }
    size_t total = (size_t)(u1 - u0 + 1) * (v1 - v0 + 1);
    if (depths.empty() || (minValidFrac > 0.0 && (depths.size() < 5 || depths.size() < minValidFrac * total)))
        return std::nullopt;

    // median: the middle element after a partial sort
    size_t mid = depths.size() / 2;
    std::nth_element(depths.begin(), depths.begin() + mid, depths.end());
    return depths[mid];
}

// Back-projection with the pinhole model, in the optical frame:
// X = (u - cx) d / fx,  Y = (v - cy) d / fy,  Z = d
inline OpticalPoint backProject(const Intrinsics &K, double u, double v, double d)
{
    OpticalPoint p;
    p.x = (u - K.cx) * d / K.fx;
    p.y = (v - K.cy) * d / K.fy;
    p.z = d;
    return p;
}

// Width in metres that a box w_px pixels wide would have at depth d (pinhole: X = u*d/fx).
// A person is ~0.5 m wide. If the box comes out much wider, the depth is not on the
// person: e.g. right next to a person the box is huge and its central pixels see past
// them. Such detections are rejected instead of being placed at the wrong spot.
inline double metricWidth(double w_px, double d, double fx)
{
    return w_px * d / fx;
}

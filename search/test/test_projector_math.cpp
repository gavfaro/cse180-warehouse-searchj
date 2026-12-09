// Unit tests for the projection math. Run: colcon test --packages-select search
#include <gtest/gtest.h>
#include "search/projector_math.hpp"

// TB4 sim camera: 320x240, horizontal FOV 1.25 rad -> fx = 160 / tan(0.625)
static Intrinsics simK()
{
    Intrinsics K;
    K.fx = K.fy = 160.0 / std::tan(0.625);
    K.cx = 160.0;
    K.cy = 120.0;
    return K;
}

static std::vector<uint8_t> floatImage(int w, int h, float value)
{
    std::vector<uint8_t> data(w * h * sizeof(float));
    for (int i = 0; i < w * h; i++)
        std::memcpy(&data[i * sizeof(float)], &value, sizeof(float));
    return data;
}

static void setFloat(std::vector<uint8_t> &data, int w, int u, int v, float value)
{
    std::memcpy(&data[(v * w + u) * sizeof(float)], &value, sizeof(float));
}

TEST(BackProject, CenterPixelIsOnTheOpticalAxis)
{
    OpticalPoint p = backProject(simK(), 160.0, 120.0, 4.0);
    EXPECT_NEAR(p.x, 0.0, 1e-9);
    EXPECT_NEAR(p.y, 0.0, 1e-9);
    EXPECT_NEAR(p.z, 4.0, 1e-9);
}

TEST(BackProject, RightEdgeIsAtHalfTheFov)
{
    // u = 320 is the right image edge: the ray is 0.625 rad to the right (+x)
    OpticalPoint p = backProject(simK(), 320.0, 120.0, 2.0);
    EXPECT_NEAR(std::atan2(p.x, p.z), 0.625, 1e-9);
    EXPECT_NEAR(p.z, 2.0, 1e-9);
}

TEST(BackProject, LowerPixelIsBelow)
{
    // image v grows downward, and so does optical y
    OpticalPoint p = backProject(simK(), 160.0, 200.0, 3.0);
    EXPECT_GT(p.y, 0.0);
}

TEST(MedianDepth, IgnoresNoReturnPixels32F)
{
    int w = 320, h = 240;
    auto img = floatImage(w, h, std::numeric_limits<float>::infinity());
    // person: 3 m in a 20x40 patch, with some NaN holes
    for (int v = 100; v < 140; v++)
        for (int u = 150; u < 170; u++)
            setFloat(img, w, u, v, (u % 5 == 0) ? NAN : 3.0f);
    auto d = medianDepth(img, "32FC1", w * 4, w, h, 160, 120, 20, 40, 0.5, 0.3, 10.0);
    ASSERT_TRUE(d.has_value());
    EXPECT_NEAR(*d, 3.0, 1e-6);
}

TEST(MedianDepth, CentralHalfSkipsBackground)
{
    int w = 320, h = 240;
    auto img = floatImage(w, h, 8.0f); // wall behind
    // person fills the central half of a 40x80 box, wall around it
    for (int v = 100; v <= 140; v++)
        for (int u = 150; u <= 170; u++)
            setFloat(img, w, u, v, 2.5f);
    auto d = medianDepth(img, "32FC1", w * 4, w, h, 160, 120, 40, 80, 0.5, 0.3, 10.0);
    ASSERT_TRUE(d.has_value());
    EXPECT_NEAR(*d, 2.5, 1e-6);
}

TEST(MedianDepth, AllNoReturnGivesNothing)
{
    int w = 320, h = 240;
    auto img = floatImage(w, h, NAN);
    EXPECT_FALSE(medianDepth(img, "32FC1", w * 4, w, h, 160, 120, 40, 80, 0.5, 0.3, 10.0));
}

TEST(MedianDepth, Millimetres16U)
{
    int w = 4, h = 4;
    std::vector<uint8_t> img(w * h * 2, 0); // 0 = no return
    uint16_t mm = 1500;
    std::memcpy(&img[(1 * w + 1) * 2], &mm, 2);
    auto d = medianDepth(img, "16UC1", w * 2, w, h, 1.5, 1.5, 4, 4, 0.5, 0.3, 10.0);
    ASSERT_TRUE(d.has_value());
    EXPECT_NEAR(*d, 1.5, 1e-9);
}

TEST(MedianDepth, TooFewValidPixelsIsRejected)
{
    int w = 320, h = 240;
    auto img = floatImage(w, h, NAN);
    // only 10% of the central region has a return: probably not a person
    for (int v = 100; v < 104; v++)
        for (int u = 150; u <= 170; u++)
            setFloat(img, w, u, v, 3.0f);
    EXPECT_FALSE(medianDepth(img, "32FC1", w * 4, w, h, 160, 120, 40, 80, 0.5, 0.3, 10.0, 0.2));
    EXPECT_TRUE(medianDepth(img, "32FC1", w * 4, w, h, 160, 120, 40, 80, 0.5, 0.3, 10.0, 0.0));
}

TEST(MetricWidth, SeparatesPeopleFromCloseRangeMistakes)
{
    double fx = simK().fx;
    // real detections of a person in the practice world
    EXPECT_LT(metricWidth(22, 4.90, fx), 0.8);
    EXPECT_LT(metricWidth(54, 2.00, fx), 0.8);
    EXPECT_LT(metricWidth(64, 1.23, fx), 0.8);
    // the duplicate: a huge box right next to the person, depth seen past them
    EXPECT_GT(metricWidth(113, 2.07, fx), 0.8);
    EXPECT_GT(metricWidth(122, 1.86, fx), 0.8);
}

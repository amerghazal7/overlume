// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Amer Ghazal

#include "overlume/scene.h"

#include <cmath>
#include <fstream>
#include <sstream>
#include <string>

#include <gtest/gtest.h>

namespace {

struct Probe {
    double lat, lon, heading_rad;
    const char* map_x;
    const char* map_y;
};

// The same numbers as tests/fixtures/geo_anchor_cpp_pin_0.json, which bake_environment.py's
// --selfcheck also reads; the test fails if the file stops carrying them.
constexpr Probe kProbes[] = {
    {25.1972, 55.2744, 0.0, "0.0", "0.0"},
    {25.2072, 55.2744, 0.0, "1111.9492664458", "0.0"},
    {25.1972, 55.2844, 0.0, "0.0", "-1006.1449129341"},
    {25.1822, 55.2944, 0.0, "-1667.9238996684", "-2012.2898258689"},
    {25.2019, 55.2784, 0.35, "628.9333093667", "-198.8540967831"},
};

}

TEST(GeoAnchor, WgsToMapReproducesThePinFixture) {
    const std::string path =
        std::string(OVERLUME_TEST_DATA_DIR) + "/tests/fixtures/geo_anchor_cpp_pin_0.json";
    std::ifstream file(path);
    ASSERT_TRUE(file) << "missing fixture: " << path;
    std::stringstream ss;
    ss << file.rdbuf();
    const std::string json = ss.str();

    for (const Probe& p : kProbes) {
        EXPECT_NE(json.find(std::string("\"map_x\": ") + p.map_x), std::string::npos) << p.map_x;
        EXPECT_NE(json.find(std::string("\"map_y\": ") + p.map_y), std::string::npos) << p.map_y;
        const overlume::GeoAnchor anchor{25.1972, 55.2744, p.heading_rad, 0.0};
        const overlume::Vec3 got = overlume::wgs_to_map(anchor, p.lat, p.lon, 7.5);
        EXPECT_NEAR(got.x, std::stod(p.map_x), 1e-6) << "lat=" << p.lat << " lon=" << p.lon;
        EXPECT_NEAR(got.y, std::stod(p.map_y), 1e-6) << "lat=" << p.lat << " lon=" << p.lon;
        EXPECT_EQ(got.z, 7.5);
    }
}

TEST(GeoAnchor, MapToWgsInvertsWgsToMapWithHeadingAndIgnoresOriginHeight) {
    const overlume::GeoAnchor anchor{25.1972, 55.2744, 0.35, 120.0};
    for (const Probe& p : kProbes) {
        const overlume::Vec3 xy = overlume::wgs_to_map(anchor, p.lat, p.lon, 0.0);
        double lat = 0, lon = 0;
        ASSERT_TRUE(overlume::map_to_wgs(anchor, xy, &lat, &lon));
        EXPECT_NEAR(lat, p.lat, 1e-9);
        EXPECT_NEAR(lon, p.lon, 1e-9);
    }
    double lat = 0;
    EXPECT_FALSE(overlume::map_to_wgs(anchor, {1, 2, 3}, &lat, nullptr));
    EXPECT_FALSE(overlume::map_to_wgs(anchor, {1, 2, 3}, nullptr, &lat));
}

TEST(GeoAnchor, ProjectToCameraUvIsTheBowlProjection) {
    const overlume::CameraExtrinsics ext{{1, 0, 0, 0, 1, 0, 0, 0, 1}, {0, 0, 0}};
    const overlume::CameraIntrinsics in{400, 400, 160, 120, {0, 0, 0, 0, 0}};
    float u = -1, v = -1;
    ASSERT_TRUE(overlume::project_to_camera_uv(ext, in, 320, 240, {0, 0, 5}, &u, &v));
    EXPECT_NEAR(u, 0.5f, 1e-6f);
    EXPECT_NEAR(v, 0.5f, 1e-6f);
    ASSERT_TRUE(overlume::project_to_camera_uv(ext, in, 320, 240, {1, 0.5, 5}, &u, &v));
    EXPECT_NEAR(u, (400.0 * 0.2 + 160.0) / 320.0, 1e-6);
    EXPECT_NEAR(v, (400.0 * 0.1 + 120.0) / 240.0, 1e-6);

    u = v = -1;
    EXPECT_FALSE(overlume::project_to_camera_uv(ext, in, 320, 240, {0, 0, -5}, &u, &v));
    EXPECT_FALSE(overlume::project_to_camera_uv(ext, in, 320, 240, {50, 0, 1}, &u, &v));
    EXPECT_EQ(u, -1);
    EXPECT_EQ(v, -1);
    EXPECT_FALSE(overlume::project_to_camera_uv(ext, in, 320, 240, {0, 0, 5}, nullptr, &v));
}

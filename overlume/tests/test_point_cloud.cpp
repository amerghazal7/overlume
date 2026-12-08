// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Amer Ghazal

#include "overlume/api.h"
#include "overlume/scene.h"

#include "point_cloud_test_hooks.hpp"
#include "test_paths.hpp"

#include <cstdint>
#include <vector>

#include <gtest/gtest.h>

namespace {

std::vector<uint8_t> render_once(overlume::VisualRenderer* r, const overlume::CameraPose& pose) {
    std::vector<uint8_t> pixels(320u * 240u * 3u);
    overlume::FrameView view{pixels.data(), 320, 240};
    EXPECT_TRUE(overlume::render_frame(r, pose, view));
    return pixels;
}

std::vector<overlume::PointCloudPoint> make_points(uint32_t n) {
    std::vector<overlume::PointCloudPoint> pts(n);
    for (uint32_t i = 0; i < n; ++i) {
        pts[i].position = {static_cast<double>(i) * 0.01, 0.0, 0.0};
        pts[i].rgba = 0xFF0000FFu;
    }
    return pts;
}

}

TEST(PointCloud, ChunkedUnderTheUint16IndexCeilingLikeEveryPolyline) {
    overlume::RenderConfig cfg{320, 240, 1, kThemeDir, "dark_adas"};
    auto* r = overlume::create_renderer(cfg);
    if (!r) GTEST_SKIP() << "no GPU/EGL";

    constexpr uint32_t kN = 40000;
    std::vector<overlume::PointCloudPoint> pts = make_points(kN);
    overlume::PointCloud pc{};
    pc.points = pts.data();
    pc.point_count = kN;
    pc.last_update_sec = 0.0;
    overlume::SceneGraph s{};
    s.sim_time_sec = 0.0;
    s.point_clouds = &pc;
    s.point_cloud_count = 1;
    overlume::set_scene(r, s);

    overlume::CameraPose pose{{0, -20, 20}, {2, 0, 0}, 60.0};
    render_once(r, pose);

    const size_t meshCount = overlume::testing::point_cloud_mesh_count(r, 0);
    EXPECT_GT(meshCount, 1u) << "a cloud past kMaxPointsPerMesh must split across multiple meshes";
    const size_t vertexCount = overlume::testing::point_cloud_vertex_count(r, 0);
    EXPECT_EQ(vertexCount, static_cast<size_t>(kN) + (meshCount - 1));

    overlume::destroy_renderer(r);
}

TEST(PointCloud, SmallCloudIsOneMesh) {
    overlume::RenderConfig cfg{320, 240, 1, kThemeDir, "dark_adas"};
    auto* r = overlume::create_renderer(cfg);
    if (!r) GTEST_SKIP() << "no GPU/EGL";

    std::vector<overlume::PointCloudPoint> pts = make_points(50);
    overlume::PointCloud pc{};
    pc.points = pts.data();
    pc.point_count = static_cast<uint32_t>(pts.size());
    pc.last_update_sec = 0.0;
    overlume::SceneGraph s{};
    s.sim_time_sec = 0.0;
    s.point_clouds = &pc;
    s.point_cloud_count = 1;
    overlume::set_scene(r, s);
    render_once(r, overlume::CameraPose{{0, -10, 10}, {0.25, 0, 0}, 60.0});

    EXPECT_EQ(overlume::testing::point_cloud_mesh_count(r, 0), 1u);
    EXPECT_EQ(overlume::testing::point_cloud_vertex_count(r, 0), 50u);
    overlume::destroy_renderer(r);
}

TEST(PointCloud, SlotReleasedWhenCloudCountDrops) {
    overlume::RenderConfig cfg{320, 240, 1, kThemeDir, "dark_adas"};
    auto* r = overlume::create_renderer(cfg);
    if (!r) GTEST_SKIP() << "no GPU/EGL";

    std::vector<overlume::PointCloudPoint> pts = make_points(10);
    overlume::PointCloud pc{};
    pc.points = pts.data();
    pc.point_count = static_cast<uint32_t>(pts.size());
    overlume::SceneGraph s{};
    s.point_clouds = &pc;
    s.point_cloud_count = 1;
    overlume::set_scene(r, s);
    render_once(r, overlume::CameraPose{{0, -10, 10}, {0, 0, 0}, 60.0});
    ASSERT_EQ(overlume::testing::point_cloud_mesh_count(r, 0), 1u);

    overlume::SceneGraph empty{};
    overlume::set_scene(r, empty);
    render_once(r, overlume::CameraPose{{0, -10, 10}, {0, 0, 0}, 60.0});
    EXPECT_EQ(overlume::testing::point_cloud_mesh_count(r, 0), 0u)
        << "a slot past the new (lower) point_cloud_count must be torn down, not left dangling";

    overlume::destroy_renderer(r);
}

TEST(PointCloud, MaterialAlphaFollowsStaleness) {
    overlume::RenderConfig cfg{320, 240, 1, kThemeDir, "dark_adas"};
    auto* r = overlume::create_renderer(cfg);
    if (!r) GTEST_SKIP() << "no GPU/EGL";

    std::vector<overlume::PointCloudPoint> pts = make_points(10);
    overlume::PointCloud pc{};
    pc.points = pts.data();
    pc.point_count = static_cast<uint32_t>(pts.size());
    pc.last_update_sec = 0.0;
    overlume::SceneGraph s{};
    s.sim_time_sec = 0.0;
    s.point_clouds = &pc;
    s.point_cloud_count = 1;
    overlume::set_scene(r, s);
    render_once(r, overlume::CameraPose{{0, -10, 10}, {0, 0, 0}, 60.0});
    EXPECT_FLOAT_EQ(overlume::testing::point_cloud_material_alpha(r), 1.0f);

    overlume::SceneGraph stale = s;
    stale.sim_time_sec = 5.0;
    overlume::set_scene(r, stale);
    render_once(r, overlume::CameraPose{{0, -10, 10}, {0, 0, 0}, 60.0});
    EXPECT_FLOAT_EQ(overlume::testing::point_cloud_material_alpha(r), 0.0f);

    overlume::destroy_renderer(r);
}

// A point is given as sRGB bytes and must reach the frame close to them. Read as linear light
// (no sRGB decode in the material) every mid-tone lifts and the colour washes out: (0, 205, 230)
// came out near (55, 156, 179) and (60, 110, 255) near (99, 136, 190).
TEST(PointCloud, PointsDrawCloseToTheirSrgbColour) {
    overlume::RenderConfig cfg{320, 240, 1, kThemeDir, "dark_adas"};
    auto* r = overlume::create_renderer(cfg);
    if (!r) GTEST_SKIP() << "no GPU/EGL";

    const uint8_t colours[][3] = {{60, 110, 255}, {0, 205, 230}, {90, 225, 95},
                                  {250, 215, 50}, {240, 70, 50}, {128, 128, 128}};
    for (const auto& c : colours) {
        // A 0.8 m patch at 1 cm pitch, 3 m from the eye: denser than the pixel grid, so the
        // centre pixel is covered by points alone, and near enough that fog adds nothing.
        std::vector<overlume::PointCloudPoint> pts;
        for (int i = -40; i <= 40; ++i) {
            for (int j = -40; j <= 40; ++j) {
                overlume::PointCloudPoint p{};
                p.position = {0.01 * i, 0.01 * j, 0.5};
                p.rgba = static_cast<uint32_t>(c[0]) | (static_cast<uint32_t>(c[1]) << 8) |
                         (static_cast<uint32_t>(c[2]) << 16) | (255u << 24);
                pts.push_back(p);
            }
        }
        overlume::PointCloud pc{};
        pc.points = pts.data();
        pc.point_count = static_cast<uint32_t>(pts.size());
        overlume::SceneGraph s{};
        s.point_clouds = &pc;
        s.point_cloud_count = 1;
        overlume::set_scene(r, s);
        const std::vector<uint8_t> px =
            render_once(r, overlume::CameraPose{{0, -0.01, 3.5}, {0, 0, 0.5}, 60.0});
        const uint8_t* centre = &px[(120u * 320u + 160u) * 3u];
        // The channels that carry the colour must land within 40 (a software GLES rasteriser
        // draws full blue 32 low). The ACES tone mapper lifts the weak channels of a
        // saturated colour (0 draws near 100), so those are not held.
        for (int ch = 0; ch < 3; ++ch) {
            if (c[ch] < 100) continue;
            EXPECT_NEAR(centre[ch], c[ch], 40)
                << "colour (" << +c[0] << ", " << +c[1] << ", " << +c[2] << ") drew as ("
                << +centre[0] << ", " << +centre[1] << ", " << +centre[2] << ")";
        }
    }
    overlume::destroy_renderer(r);
}

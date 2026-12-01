// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Amer Ghazal

// Example: feed the Overlume library from ROS 2 and publish the rendered frame.
//   TF map->base_link          -> ego pose
//   sensor_msgs/PointCloud2    -> point cloud (x, y, z float32 fields, in base_link)
//   nav_msgs/OccupancyGrid     -> ground grid (in the map frame)
//   nav_msgs/Path              -> path ribbon (in the map frame)
//   sensor_msgs/Image          <- the rendered frame, at a fixed rate
// Only the POD public headers are included: the library is clang/libc++ and this node is
// gcc/libstdc++, so nothing from the C++ standard library may cross the boundary.

#include <algorithm>
#include <cmath>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "overlume/api.h"
#include "overlume/scene.h"

namespace {

constexpr size_t kMaxCloudPoints = 100000;
constexpr uint8_t kUnknownCell = 255;  // the library's "unknown" ground-grid cell value

double YawOf(const geometry_msgs::msg::Quaternion& q) {
    return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

uint32_t PackRgba(uint8_t r, uint8_t g, uint8_t b) {
    return uint32_t(r) | (uint32_t(g) << 8) | (uint32_t(b) << 16) | (uint32_t(255) << 24);
}

}  // namespace

class OverlumeNode : public rclcpp::Node {
public:
    OverlumeNode()
        : rclcpp::Node("overlume_node"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_) {
        const auto cloud_topic = declare_parameter<std::string>("cloud_topic", "/points");
        const auto grid_topic = declare_parameter<std::string>("grid_topic", "/ogm");
        const auto path_topic = declare_parameter<std::string>("path_topic", "/path");
        const auto image_topic = declare_parameter<std::string>("image_topic", "/rendering/image");
        map_frame_ = declare_parameter<std::string>("map_frame", "map");
        base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
        width_ = static_cast<uint32_t>(declare_parameter<int>("width", 640));
        height_ = static_cast<uint32_t>(declare_parameter<int>("height", 360));
        const double fps = declare_parameter<double>("fps", 10.0);
        const auto theme = declare_parameter<std::string>("theme", "dark_adas");
        const auto theme_dir = declare_parameter<std::string>("theme_dir", OVERLUME_THEMES_DIR);

        overlume::RenderConfig cfg{};
        cfg.width = width_;
        cfg.height = height_;
        cfg.quality = 1;
        cfg.theme_assets_dir = theme_dir.c_str();
        cfg.initial_theme = theme.c_str();
        renderer_ = overlume::create_renderer(cfg);
        if (!renderer_) {
            // No GPU/EGL: stay up, publish nothing. The smoke test treats this as a skip.
            RCLCPP_ERROR(get_logger(),
                         "overlume: no renderer (no GPU/EGL?); not publishing frames");
        }
        rgb_.resize(size_t(width_) * height_ * 3);

        cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
            cloud_topic, rclcpp::SensorDataQoS(),
            [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) { OnCloud(*m); });
        grid_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
            grid_topic, rclcpp::QoS(1).reliable(),
            [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m) { OnGrid(*m); });
        path_sub_ = create_subscription<nav_msgs::msg::Path>(
            path_topic, 10, [this](nav_msgs::msg::Path::ConstSharedPtr m) { OnPath(*m); });
        image_pub_ =
            create_publisher<sensor_msgs::msg::Image>(image_topic, rclcpp::SensorDataQoS());
        timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / std::max(fps, 0.1)),
                                   [this] { Render(); });
    }

    ~OverlumeNode() override {
        if (renderer_) overlume::destroy_renderer(renderer_);
    }

private:
    double Now() { return now().seconds(); }

    void OnCloud(const sensor_msgs::msg::PointCloud2& m) {
        int ox = -1, oy = -1, oz = -1;
        for (const auto& f : m.fields) {
            if (f.datatype != sensor_msgs::msg::PointField::FLOAT32) continue;
            if (f.name == "x") ox = int(f.offset);
            if (f.name == "y") oy = int(f.offset);
            if (f.name == "z") oz = int(f.offset);
        }
        const size_t n = size_t(m.width) * m.height;
        if (ox < 0 || oy < 0 || oz < 0 || m.point_step == 0 || m.data.size() < n * m.point_step)
            return;
        const size_t stride = std::max<size_t>(1, n / kMaxCloudPoints);
        // Kept in base_link; Render() places it with the ego pose of that frame.
        local_cloud_.clear();
        for (size_t i = 0; i < n; i += stride) {
            const uint8_t* p = m.data.data() + i * m.point_step;
            float x, y, z;
            std::memcpy(&x, p + ox, 4);
            std::memcpy(&y, p + oy, 4);
            std::memcpy(&z, p + oz, 4);
            if (std::isfinite(x) && std::isfinite(y) && std::isfinite(z))
                local_cloud_.push_back({x, y, z});
        }
    }

    void OnGrid(const nav_msgs::msg::OccupancyGrid& m) {
        if (m.info.width == 0 || m.info.height == 0 ||
            m.data.size() != size_t(m.info.width) * m.info.height)
            return;
        grid_cells_.resize(m.data.size());
        for (size_t i = 0; i < m.data.size(); ++i) {  // -1 unknown, 0..100 occupancy percent
            const int8_t v = m.data[i];
            grid_cells_[i] = (v >= 0 && v <= 100) ? uint8_t(v) : kUnknownCell;
        }
        grid_ = {};
        grid_.kind = 0;
        grid_.origin = {m.info.origin.position.x, m.info.origin.position.y, 0.0};
        grid_.yaw_rad = YawOf(m.info.origin.orientation);
        grid_.resolution_m = m.info.resolution;
        grid_.width_cells = m.info.width;
        grid_.height_cells = m.info.height;
        have_grid_ = true;
    }

    void OnPath(const nav_msgs::msg::Path& m) {
        path_points_.clear();
        for (const auto& ps : m.poses) {
            path_points_.push_back({ps.pose.position.x, ps.pose.position.y, ps.pose.position.z});
        }
    }

    void Render() {
        if (!renderer_) return;
        overlume::SceneGraph scene{};
        scene.sim_time_sec = Now();

        // Ego: pose of base_link in the map frame.
        double ex = 0, ey = 0, ez = 0, yaw = 0;
        try {
            const auto tf = tf_buffer_.lookupTransform(map_frame_, base_frame_, tf2::TimePointZero);
            ex = tf.transform.translation.x;
            ey = tf.transform.translation.y;
            ez = tf.transform.translation.z;
            yaw = YawOf(tf.transform.rotation);
            scene.ego = {{ex, ey, ez}, yaw, 0.0, 1};
        } catch (const tf2::TransformException& e) {
            scene.ego.valid = 0;  // the library draws the world without an ego until TF arrives
        }

        // Cloud: base_link -> map by the ego pose (yaw and translation).
        const double c = std::cos(yaw), s = std::sin(yaw);
        cloud_points_.clear();
        for (const auto& p : local_cloud_) {
            const uint8_t shade = uint8_t(std::clamp(120.0 + 40.0 * p.z, 60.0, 255.0));
            cloud_points_.push_back({{ex + c * p.x - s * p.y, ey + s * p.x + c * p.y, ez + p.z},
                                     PackRgba(shade, shade, 255)});
        }
        const overlume::PointCloud cloud{cloud_points_.data(), uint32_t(cloud_points_.size()),
                                         scene.sim_time_sec};
        if (!cloud_points_.empty()) {
            scene.point_clouds = &cloud;
            scene.point_cloud_count = 1;
        }

        // The library fades layers that are not refreshed (about 1 s), so the last message of each
        // input is held by stamping it with the render time. A dead input therefore stays on
        // screen.
        grid_.cells = grid_cells_.data();
        grid_.last_update_sec = scene.sim_time_sec;
        if (have_grid_) {
            scene.grids = &grid_;
            scene.grid_count = 1;
        }

        const overlume::PathRibbon path{overlume::PathRole::LOCAL, path_points_.data(),
                                        uint32_t(path_points_.size()), scene.sim_time_sec};
        if (path_points_.size() >= 2) {
            scene.paths = &path;
            scene.path_count = 1;
        }

        overlume::set_scene(renderer_, scene);

        // Chase camera: 12 m behind and 6 m above the ego, looking at it.
        overlume::CameraPose cam{};
        cam.eye[0] = ex - 12.0 * c;
        cam.eye[1] = ey - 12.0 * s;
        cam.eye[2] = ez + 6.0;
        cam.target[0] = ex;
        cam.target[1] = ey;
        cam.target[2] = ez;
        cam.vfov_deg = 50.0;

        sensor_msgs::msg::Image img;
        const overlume::FrameView view{rgb_.data(), width_, height_};
        if (!overlume::render_frame(renderer_, cam, view)) return;
        img.header.stamp = now();
        img.header.frame_id = map_frame_;
        img.width = view.width;
        img.height = view.height;
        img.encoding = "rgb8";
        img.step = view.width * 3;
        img.data = rgb_;
        image_pub_->publish(std::move(img));
    }

    std::string map_frame_, base_frame_;
    uint32_t width_ = 0, height_ = 0;
    overlume::VisualRenderer* renderer_ = nullptr;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;

    std::vector<uint8_t> rgb_;
    std::vector<overlume::Vec3> local_cloud_;
    std::vector<overlume::PointCloudPoint> cloud_points_;
    std::vector<uint8_t> grid_cells_;
    overlume::GroundGridLayer grid_{};
    bool have_grid_ = false;
    std::vector<overlume::Vec3> path_points_;

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_sub_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<OverlumeNode>());
    rclcpp::shutdown();
    return 0;
}

// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Amer Ghazal

#pragma once
#include <cstdint>
#include <cstddef>
#include "overlume/api.h"

namespace overlume {

constexpr uint32_t kSceneVersion = 9;

struct Vec3 {
    double x, y, z;
};

enum class ObjectClass : uint8_t {
    CAR = 0,
    TRUCK_VAN = 1,
    BUS = 2,
    PEDESTRIAN = 3,
    CYCLIST = 4,
    UNKNOWN = 5
};
enum class PathRole : uint8_t { BEHAVIOR = 0, GLOBAL = 1, LOCAL = 2 };
enum class MarkerPrimitive : uint8_t {
    CUBE = 0,
    SPHERE = 1,
    CYLINDER = 2,
    ARROW = 3,
    LINE_STRIP = 4,
    LINE_LIST = 5,
    POINTS = 6,
    TEXT = 7,
    TRIANGLE_LIST = 8,
    MESH = 9
};

struct EgoState {
    Vec3 position;
    double heading_rad;
    double speed_mps;
    uint8_t valid;
};

struct TrackedObject {
    uint32_t id;
    ObjectClass cls;
    Vec3 position;
    double heading_rad;
    Vec3 dimensions;
    Vec3 velocity;
    const Vec3* predicted_path;
    uint32_t predicted_path_count;
    const char* label;
    double last_update_sec;
};

struct PathRibbon {
    PathRole role;
    const Vec3* points;
    uint32_t point_count;
    double last_update_sec;
};

enum class MapKind : uint8_t {
    OTHER = 0,
    CENTERLINE = 1,
    LEFT_BOUNDARY = 2,
    RIGHT_BOUNDARY = 3,
    CROSSWALK = 4,
    STOPLINE = 5,
    JUNCTION = 6,
    ROAD_EDGE = 7,
    ROAD_SURFACE = 8
};

struct MapElement {
    const Vec3* points;
    uint32_t point_count;
    uint8_t is_polygon;
    MapKind kind;
    uint32_t lane_id;
    double last_update_sec;
};

struct GroundGridLayer {
    uint8_t kind;
    Vec3 origin;
    double resolution_m;
    uint32_t width_cells, height_cells;
    const uint8_t* cells;
    double last_update_sec;
    double yaw_rad;
};

/// A metric terrain heightfield: one height per cell, drawn as a lit 3D surface.
/// Cell (i, j) is the cell i along the grid's +x axis and j along its +y axis; its centre
/// sits at origin + R(yaw_rad) * ((i + 0.5) * resolution_m, (j + 0.5) * resolution_m).
struct HeightGridLayer {
    /// World position of the corner of cell (0, 0). origin.z is the height-zero plane.
    Vec3 origin;
    /// Rotation of the grid's +x axis about world +z, radians.
    double yaw_rad;
    /// Cell edge length, metres.
    double resolution_m;
    uint32_t width_cells, height_cells;
    /// width_cells * height_cells values, row-major (row j runs along +y), metres above
    /// origin.z. NaN marks an unknown cell. The renderer copies this array during set_scene,
    /// so the caller keeps ownership. Null (or a zero dimension) draws nothing.
    const float* heights_m;
    double last_update_sec;
};

struct AlertPolygon {
    const Vec3* points;
    uint32_t point_count;
    uint8_t severity;
    double last_update_sec;
};

struct GenericMarker {
    MarkerPrimitive primitive;
    Vec3 position;
    double heading_rad;
    Vec3 scale;
    const Vec3* points;
    uint32_t point_count;
    const char* text;
    const char* mesh_path;
    float color[4];
    double last_update_sec;
};

struct PointCloudPoint {
    Vec3 position;
    uint32_t rgba;
};

struct PointCloud {
    const PointCloudPoint* points;
    uint32_t point_count;
    double last_update_sec;
};

struct TrajectoryCarpet {
    const PointCloudPoint* points;
    uint32_t point_count;
    double last_update_sec;
};

struct AlertChip {
    const char* text;
    Vec3 anchor;
};

struct Hud {
    double speed_mps;
    uint8_t active_mode;
    const AlertChip* chips;
    uint32_t chip_count;
};

struct SceneGraph {
    double sim_time_sec;

    EgoState ego;
    const TrackedObject* objects;
    uint32_t object_count;
    const PathRibbon* paths;
    uint32_t path_count;
    const MapElement* map_elements;
    uint32_t map_element_count;
    const GroundGridLayer* grids;
    uint32_t grid_count;
    const AlertPolygon* alerts;
    uint32_t alert_count;
    const GenericMarker* markers;
    uint32_t marker_count;
    Hud hud;
    const PointCloud* point_clouds;
    uint32_t point_cloud_count;
    const TrajectoryCarpet* trajectory_carpets;
    uint32_t trajectory_carpet_count;
    const HeightGridLayer* height_grids;
    uint32_t height_grid_count;
};

void set_scene(VisualRenderer*, const SceneGraph& scene);

bool set_theme(VisualRenderer*, const char* theme_name, double at_sec, double transition_sec);

bool set_ego_model(VisualRenderer*, const char* gltf_path, Vec3 fallback_dims);

uint32_t set_object_model_dir(VisualRenderer*, const char* dir);

bool theme_assets_loaded(VisualRenderer*);

struct HudColors {
    float text_color[3];
    float accent_color[3];
    float scale;
};

HudColors get_hud_colors(VisualRenderer*);

bool project_to_screen(VisualRenderer*, Vec3 world_point, float* out_x, float* out_y);

bool theme_parses(const char* dir, const char* theme_name);

struct GeoAnchor {
    double origin_lat_deg;
    double origin_lon_deg;
    double heading_rad;
    double origin_height_m;
};

/// Map-frame position of a WGS84 point under an anchor: equirectangular east/north on a sphere of
/// radius 6371000 m about the anchor origin, rotated by heading_rad; z is alt_m unchanged
/// (origin_height_m is not applied). This is the frame the baked environment is built in; the
/// streamed sources agree with it to within half a metre over 2 km. Needs no renderer.
Vec3 wgs_to_map(GeoAnchor anchor, double lat_deg, double lon_deg, double alt_m);

/// Inverse of wgs_to_map for x and y (z is ignored). Returns false for a null output pointer.
bool map_to_wgs(GeoAnchor anchor, Vec3 map_point, double* out_lat_deg, double* out_lon_deg);

constexpr uint32_t kMaxBowlCameras = 6;

struct CameraExtrinsics {
    double R[9];
    double t[3];
};

struct CameraIntrinsics {
    double fx, fy, cx, cy;
    double dist[5];
};

struct BowlConfig {
    uint32_t camera_count;
    const CameraExtrinsics* extrinsics;
    const CameraIntrinsics* intrinsics;
    const uint32_t* cam_width;
    const uint32_t* cam_height;
    double bowl_R0, bowl_k, bowl_Rmax;
    double feather_margin;
    uint8_t fill_blind_zone;
    uint8_t exposure_match;
    float sky_color[3];
    float exposure_compensation = 1.56f;
};

/// Where a calibrated camera sees a rig-frame point, as normalised image coordinates (u right,
/// v down, pixel / size): the projection the bowl itself uses (pinhole plus the five Brown-Conrady
/// coefficients in CameraIntrinsics::dist; R's columns are the camera's right, down and forward
/// axes in the rig frame, t its position). Returns false, leaving the outputs untouched, when the
/// point is behind the camera, lands outside the width x height image, or is too far off-axis for
/// the distortion model. Needs no renderer.
bool project_to_camera_uv(const CameraExtrinsics&, const CameraIntrinsics&, uint32_t width,
                          uint32_t height, Vec3 rig_point, float* out_u, float* out_v);

bool set_bowl_config(VisualRenderer*, const BowlConfig&);

bool set_bowl_visible(VisualRenderer*, bool visible);

bool set_self_view_masks(VisualRenderer*, bool enabled);

bool set_camera_motion_delta(VisualRenderer*, uint32_t cam_idx,
                             const double delta_4x4_row_major[16]);

bool set_camera_frame(VisualRenderer*, uint32_t cam_idx, const uint8_t* rgb, uint32_t width,
                      uint32_t height, uint64_t frame_id,
                      void (*release)(void*, size_t, void*) = nullptr, void* user = nullptr);

/// Hybrid (CUDA-parity) lidar splat layer: opaque square splats composited over the bowl.
/// Points are in RIG frame (same as BowlConfig); the library anchors them with the bowl's ego
/// transform. Colour comes from rgba (alpha ignored). size_px <= 0 selects the theme token
/// hybrid_splat.size_px. count == 0 or rig_points == nullptr clears the layer. Drawn only while
/// the bowl is visible. The points are copied. Call on the render_frame thread. Returns false
/// for a null renderer.
bool set_hybrid_splats(VisualRenderer*, const PointCloudPoint* rig_points, uint32_t count,
                       float size_px);

bool set_environment_source(VisualRenderer*, const char* source_uri, GeoAnchor anchor);

enum class EnvironmentSourceState : uint8_t {
    NONE = 0,
    BAKED = 1,
    STREAMING = 2,
    STREAMING_FALLBACK = 3,
};

EnvironmentSourceState environment_source_state(VisualRenderer*);

bool set_environment_visible(VisualRenderer* r, bool visible);

bool environment_visible(VisualRenderer* r);

void set_quality(VisualRenderer*, uint32_t preset);

uint32_t get_quality(VisualRenderer*);

/// Plain-text credits of the open streaming source's raster overlays ("; " separated, HTML
/// stripped), written to `out` (NUL-terminated, truncated to `cap`); returns the length needed.
/// 0 and an empty string when no source or no overlay is open.
/// The length leaves the NUL out, as snprintf's does: a result >= cap means `out` was cut.
/// Call on the render_frame thread.
uint32_t environment_source_credits(VisualRenderer*, char* out, uint32_t cap);

}

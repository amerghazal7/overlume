// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Amer Ghazal

#include "theme.hpp"

#include <algorithm>
#include <cmath>

#include <yaml-cpp/yaml.h>

#include <stdexcept>

#include "overlume/scene.h"

namespace overlume::detail {
namespace {

Float3 to_float3(const YAML::Node& node) {
    if (!node || !node.IsSequence() || node.size() != 3) {
        throw std::runtime_error("theme: expected a 3-element sequence");
    }
    return Float3{node[0].as<float>(), node[1].as<float>(), node[2].as<float>()};
}

Theme parse(const YAML::Node& root) {
    Theme t;
    t.name = root["name"].as<std::string>();

    const YAML::Node palette = root["palette"];
    t.palette.ground = to_float3(palette["ground"]);
    t.palette.sky = to_float3(palette["sky"]);
    t.palette.fog = to_float3(palette["fog"]);
    t.palette.lane_paint = to_float3(palette["lane_paint"]);
    t.palette.ribbon_core = to_float3(palette["ribbon_core"]);
    t.palette.ribbon_glow = to_float3(palette["ribbon_glow"]);
    t.palette.ego = palette["ego"] ? to_float3(palette["ego"]) : Float3{0.82f, 0.80f, 0.76f};

    t.palette.ribbon_global =
        palette["ribbon_global"] ? to_float3(palette["ribbon_global"]) : t.palette.ribbon_core;
    t.palette.ribbon_local =
        palette["ribbon_local"] ? to_float3(palette["ribbon_local"]) : t.palette.ribbon_glow;

    t.palette.road = palette["road"] ? to_float3(palette["road"]) : t.palette.ground;
    t.palette.lane_centerline =
        palette["lane_centerline"] ? to_float3(palette["lane_centerline"]) : t.palette.lane_paint;
    t.palette.lane_boundary =
        palette["lane_boundary"] ? to_float3(palette["lane_boundary"]) : t.palette.lane_paint;
    t.palette.crosswalk =
        palette["crosswalk"] ? to_float3(palette["crosswalk"]) : t.palette.lane_paint;
    t.palette.road_edge =
        palette["road_edge"] ? to_float3(palette["road_edge"]) : t.palette.lane_paint;

    t.palette.building = palette["building"] ? to_float3(palette["building"]) : t.palette.road;

    const YAML::Node tints = palette["object_tints"];
    t.palette.object_tints.car = to_float3(tints["car"]);
    t.palette.object_tints.truck_van = to_float3(tints["truck_van"]);
    t.palette.object_tints.bus = to_float3(tints["bus"]);
    t.palette.object_tints.pedestrian = to_float3(tints["pedestrian"]);
    t.palette.object_tints.cyclist = to_float3(tints["cyclist"]);
    t.palette.object_tints.unknown = to_float3(tints["unknown"]);

    const YAML::Node alert = palette["alert"];
    t.palette.alert.info = to_float3(alert["info"]);
    t.palette.alert.warning = to_float3(alert["warning"]);
    t.palette.alert.critical = to_float3(alert["critical"]);

    t.material.roughness = root["material"]["roughness"].as<float>();
    t.material.metallic = root["material"]["metallic"].as<float>();

    t.emissive.ribbon_strength = root["emissive"]["ribbon_strength"].as<float>();

    const YAML::Node grid = root["grid"];
    t.grid.line_color = to_float3(grid["line_color"]);
    t.grid.fade_start_m = grid["fade_start_m"].as<float>();
    t.grid.fade_end_m = grid["fade_end_m"].as<float>();

    const YAML::Node hud = root["hud"];
    t.hud.text_color = to_float3(hud["text_color"]);
    t.hud.accent_color = to_float3(hud["accent_color"]);
    t.hud.scale = hud["scale"].as<float>();

    const YAML::Node pc = root["point_cloud"];
    t.point_cloud.point_size_px =
        (pc && pc["point_size_px"]) ? pc["point_size_px"].as<float>() : 2.0f;

    const YAML::Node hs = root["hybrid_splat"];
    t.hybrid_splat.size_px = (hs && hs["size_px"]) ? hs["size_px"].as<float>() : 7.0f;

    const YAML::Node sun = root["sun"];
    t.sun.direction = to_float3(sun["direction"]);
    t.sun.color = to_float3(sun["color"]);
    t.sun.intensity = sun["intensity"].as<float>();

    const YAML::Node ibl = root["ibl"];
    t.ibl.sky_color = to_float3(ibl["sky_color"]);
    t.ibl.ground_color = to_float3(ibl["ground_color"]);
    t.ibl.intensity = ibl["intensity"].as<float>();

    t.fog.density = root["fog"]["density"].as<float>();

    const YAML::Node ribbon = root["ribbon"];
    t.ribbon.width_m = (ribbon && ribbon["width_m"]) ? ribbon["width_m"].as<float>() : 0.24f;

    t.ribbon.lane_width_m =
        (ribbon && ribbon["lane_width_m"]) ? ribbon["lane_width_m"].as<float>() : 3.5f;
    const float marginDefault = (t.ribbon.lane_width_m - t.ribbon.width_m) / 2.0f;
    t.ribbon.margin_behavior_m = (ribbon && ribbon["margin_behavior_m"])
                                     ? ribbon["margin_behavior_m"].as<float>()
                                     : marginDefault;
    t.ribbon.margin_global_m = (ribbon && ribbon["margin_global_m"])
                                   ? ribbon["margin_global_m"].as<float>()
                                   : marginDefault;
    t.ribbon.margin_local_m =
        (ribbon && ribbon["margin_local_m"]) ? ribbon["margin_local_m"].as<float>() : marginDefault;

    t.ribbon.margin_velocity_m =
        (ribbon && ribbon["margin_velocity_m"]) ? ribbon["margin_velocity_m"].as<float>() : 1.05f;

    t.ribbon.opacity = std::clamp(
        (ribbon && ribbon["opacity"]) ? ribbon["opacity"].as<float>() : 1.0f, 0.0f, 1.0f);
    const auto fadeMetres = [&](const char* key) {
        const float v = (ribbon && ribbon[key]) ? ribbon[key].as<float>() : 0.0f;
        return (std::isfinite(v) && v > 0.0f) ? v : 0.0f;
    };
    t.ribbon.fade_start_m = fadeMetres("fade_start_m");
    t.ribbon.fade_end_m = fadeMetres("fade_end_m");

    const YAML::Node objects = root["objects"];
    t.objects.opacity = std::clamp(
        (objects && objects["opacity"]) ? objects["opacity"].as<float>() : 1.0f, 0.0f, 1.0f);

    const YAML::Node alerts = root["alerts"];
    if (alerts && alerts["opacity"]) {
        const Float3 o = to_float3(alerts["opacity"]);
        const float v[3] = {o.r, o.g, o.b};
        for (size_t i = 0; i < 3; ++i) {
            if (std::isfinite(v[i])) t.alerts.opacity[i] = std::clamp(v[i], 0.0f, 1.0f);
        }
    }

    const auto parse_ramp = [&](const char* layer) {
        const YAML::Node node = root["ogm"] ? root["ogm"][layer] : YAML::Node();
        std::vector<OgmRampStop> stops;
        if (node && node["ramp"]) {
            for (const auto& s : node["ramp"]) {
                OgmRampStop stop;
                stop.value = s["value"].as<float>();
                stop.color = to_float3(s["color"]);
                stop.alpha = std::clamp(s["alpha"] ? s["alpha"].as<float>() : 1.0f, 0.0f, 1.0f);
                stops.push_back(stop);
            }
        }
        if (stops.empty()) {
            stops = {{0.0f, t.palette.ground, 1.0f}, {100.0f, t.palette.alert.warning, 1.0f}};
        }
        return bake_ogm_ramp(std::move(stops));
    };
    t.ogm.dynamic = parse_ramp("dynamic");
    t.ogm.geometric = parse_ramp("geometric");
    if (root["ogm"] && root["ogm"]["smoothing"])
        t.ogm.smoothing = root["ogm"]["smoothing"].as<bool>();

    const YAML::Node heightGrid = root["height_grid"];
    if (heightGrid && heightGrid["ramp"]) {
        for (const auto& s : heightGrid["ramp"]) {
            const float h = s["height_m"].as<float>();
            if (!std::isfinite(h)) continue;  // .nan/.inf would break the sort in bake_height_ramp
            t.height_grid.ramp.push_back({h, to_float3(s["color"])});
        }
    }
    if (t.height_grid.ramp.empty()) {
        t.height_grid.ramp = {{0.0f, t.palette.ground}, {2.5f, t.palette.alert.warning}};
    }
    t.height_grid.unknown_color = (heightGrid && heightGrid["unknown_color"])
                                      ? to_float3(heightGrid["unknown_color"])
                                      : t.palette.ground;
    const float roughness =
        (heightGrid && heightGrid["roughness"]) ? heightGrid["roughness"].as<float>() : 0.9f;
    // std::clamp passes NaN through (every comparison is false), so guard it like ground_bias_m.
    t.height_grid.roughness = std::isfinite(roughness) ? std::clamp(roughness, 0.0f, 1.0f) : 0.9f;
    const float groundBias = (heightGrid && heightGrid["ground_bias_m"])
                                 ? heightGrid["ground_bias_m"].as<float>()
                                 : -0.05f;
    t.height_grid.ground_bias_m = std::isfinite(groundBias) ? groundBias : -0.05f;

    const YAML::Node environment = root["environment"];
    const float tileRadius = (environment && environment["tile_radius_m"])
                                 ? environment["tile_radius_m"].as<float>()
                                 : kThemeDefaultTileRadiusM;
    t.environment.tile_radius_m =
        (std::isfinite(tileRadius) && tileRadius > 0.0f) ? tileRadius : kThemeDefaultTileRadiusM;
    t.environment.terrain_color = (environment && environment["terrain_color"])
                                      ? to_float3(environment["terrain_color"])
                                      : t.palette.ground;

    return t;
}

}

Theme::OgmRamp bake_ogm_ramp(std::vector<OgmRampStop> stops) {
    Theme::OgmRamp ramp;
    if (stops.empty()) return ramp;
    for (auto& s : stops) s.value = std::clamp(s.value, 0.0f, 100.0f);
    std::sort(stops.begin(), stops.end(),
              [](const OgmRampStop& a, const OgmRampStop& b) { return a.value < b.value; });
    for (size_t v = 1; v < Theme::OgmRamp::kEntries; ++v) {
        const float x = static_cast<float>(v);
        if (x < stops.front().value || x > stops.back().value) continue;
        size_t hi = 0;
        while (hi < stops.size() && stops[hi].value < x) ++hi;
        if (hi == 0 || stops[hi].value == x) {
            ramp.color[v] = stops[hi].color;
            ramp.alpha[v] = stops[hi].alpha;
            continue;
        }
        const OgmRampStop& a = stops[hi - 1];
        const OgmRampStop& b = stops[hi];
        const float w = (x - a.value) / (b.value - a.value);
        ramp.color[v] = {a.color.r + (b.color.r - a.color.r) * w,
                         a.color.g + (b.color.g - a.color.g) * w,
                         a.color.b + (b.color.b - a.color.b) * w};
        ramp.alpha[v] = a.alpha + (b.alpha - a.alpha) * w;
    }
    return ramp;
}

HeightRampTable bake_height_ramp(std::vector<HeightRampStop> stops) {
    HeightRampTable table;
    if (stops.empty()) return table;
    std::sort(stops.begin(), stops.end(), [](const HeightRampStop& a, const HeightRampStop& b) {
        return a.height_m < b.height_m;
    });
    table.min_m = stops.front().height_m;
    table.max_m = std::max(stops.back().height_m, table.min_m + 1e-3f);
    const float span = table.max_m - table.min_m;
    for (size_t k = 0; k < HeightRampTable::kEntries; ++k) {
        const float h = table.min_m + static_cast<float>(k) /
                                          static_cast<float>(HeightRampTable::kEntries - 1) * span;
        size_t hi = 0;
        while (hi < stops.size() && stops[hi].height_m < h) ++hi;
        if (hi == 0) {
            table.color[k] = stops.front().color;
        } else if (hi == stops.size()) {
            table.color[k] = stops.back().color;
        } else {
            // stops[hi - 1].height_m < h <= stops[hi].height_m, so the divisor is positive.
            const HeightRampStop& a = stops[hi - 1];
            const HeightRampStop& b = stops[hi];
            const float w = (h - a.height_m) / (b.height_m - a.height_m);
            table.color[k] = {a.color.r + (b.color.r - a.color.r) * w,
                              a.color.g + (b.color.g - a.color.g) * w,
                              a.color.b + (b.color.b - a.color.b) * w};
        }
    }
    return table;
}

std::optional<Theme> load_theme(const std::string& dir, const std::string& name) {
    if (dir.empty() || name.empty()) return std::nullopt;
    const std::string path = dir + "/" + name + ".yaml";
    try {
        const YAML::Node root = YAML::LoadFile(path);
        return parse(root);
    } catch (const std::exception&) {
        return std::nullopt;
    }
}

const Theme& kFallbackTheme() {
    static const Theme theme = [] {
        Theme t;
        t.name = "dark_adas";
        t.palette.ground = {0.055f, 0.055f, 0.078f};
        t.palette.sky = {0.028f, 0.036f, 0.085f};
        t.palette.fog = {0.028f, 0.036f, 0.085f};
        t.palette.lane_paint = {0.85f, 0.85f, 0.88f};
        t.palette.ribbon_core = {0.12f, 0.55f, 0.42f};
        t.palette.ribbon_glow = {0.12f, 0.55f, 0.42f};
        t.palette.ego = {0.82f, 0.80f, 0.76f};
        t.palette.ribbon_global = {0.22f, 0.30f, 0.42f};
        t.palette.ribbon_local = {0.777f, 0.467f, 0.108f};
        t.palette.road = {0.034f, 0.042f, 0.078f};
        t.palette.lane_centerline = {0.238f, 0.244f, 0.279f};
        t.palette.lane_boundary = {0.85f, 0.85f, 0.88f};
        t.palette.crosswalk = {0.42f, 0.36f, 0.22f};
        t.palette.road_edge = {0.720f, 0.520f, 0.090f};
        t.palette.building = {0.130f, 0.135f, 0.180f};
        t.palette.object_tints.car = {0.187f, 0.295f, 0.511f};
        t.palette.object_tints.truck_van = {0.28f, 0.32f, 0.55f};
        t.palette.object_tints.bus = {0.75f, 0.55f, 0.20f};
        t.palette.object_tints.pedestrian = {0.85f, 0.25f, 0.25f};
        t.palette.object_tints.cyclist = {0.80f, 0.50f, 0.15f};
        t.palette.object_tints.unknown = {0.45f, 0.45f, 0.50f};
        t.palette.alert.info = {0.20f, 0.55f, 0.85f};
        t.palette.alert.warning = {0.85f, 0.60f, 0.15f};
        t.palette.alert.critical = {0.90f, 0.20f, 0.15f};
        t.material.roughness = 0.85f;
        t.material.metallic = 0.0f;
        t.emissive.ribbon_strength = 0.0f;
        t.grid.line_color = {0.130f, 0.130f, 0.180f};
        t.grid.fade_start_m = 15.0f;
        t.grid.fade_end_m = 40.0f;
        t.hud.text_color = {0.90f, 0.92f, 0.95f};
        t.hud.accent_color = {0.12f, 0.60f, 0.45f};
        t.hud.scale = 1.0f;
        t.point_cloud.point_size_px = 2.0f;
        t.hybrid_splat.size_px = 7.0f;
        t.sun.direction = {-0.6f, -0.2f, -0.5f};
        t.sun.color = {0.85f, 0.65f, 0.55f};
        t.sun.intensity = 350000.0f;
        t.ibl.sky_color = {0.028f, 0.036f, 0.085f};
        t.ibl.ground_color = {0.030f, 0.030f, 0.045f};
        t.ibl.intensity = 350000.0f;
        t.fog.density = 0.010f;
        t.ribbon.width_m = 0.24f;
        t.ribbon.lane_width_m = 3.5f;
        t.ribbon.margin_behavior_m = 1.3f;
        t.ribbon.margin_global_m = 0.3f;
        t.ribbon.margin_local_m = 0.8f;
        t.ribbon.margin_velocity_m = 1.05f;
        t.ribbon.opacity = 1.0f;
        t.ribbon.fade_start_m = 0.0f;
        t.ribbon.fade_end_m = 0.0f;
        t.objects.opacity = 1.0f;
        t.environment.tile_radius_m = kThemeDefaultTileRadiusM;
        t.environment.terrain_color = t.palette.ground;
        t.ogm.dynamic = bake_ogm_ramp(
            {{0.0f, t.palette.ground, 1.0f}, {100.0f, t.palette.alert.warning, 1.0f}});
        t.ogm.geometric = t.ogm.dynamic;
        t.height_grid.ramp = {{-1.0f, {0.02f, 0.10f, 0.40f}},
                              {0.0f, {0.055f, 0.055f, 0.078f}},
                              {0.5f, {0.06f, 0.22f, 0.05f}},
                              {1.5f, {0.55f, 0.20f, 0.02f}},
                              {2.5f, {0.35f, 0.04f, 0.02f}}};
        t.height_grid.unknown_color = t.palette.ground;
        t.height_grid.roughness = 0.9f;
        t.height_grid.ground_bias_m = -0.05f;
        return t;
    }();
    return theme;
}

}

namespace overlume {

bool theme_parses(const char* dir, const char* theme_name) {
    if (dir == nullptr || theme_name == nullptr) return false;
    return detail::load_theme(dir, theme_name).has_value();
}

}

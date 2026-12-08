// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Amer Ghazal

#include "overlume/scene.h"

#include <cmath>

namespace overlume {

namespace {
constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
constexpr double kEarthRadiusM = 6371000.0;
}

Vec3 wgs_to_map(GeoAnchor anchor, double lat_deg, double lon_deg, double alt_m) {
    const double lat0_rad = anchor.origin_lat_deg * kDegToRad;
    const double east =
        kEarthRadiusM * std::cos(lat0_rad) * (lon_deg - anchor.origin_lon_deg) * kDegToRad;
    const double north = kEarthRadiusM * (lat_deg - anchor.origin_lat_deg) * kDegToRad;

    const double s = std::sin(anchor.heading_rad), c = std::cos(anchor.heading_rad);
    return Vec3{east * s + north * c, -east * c + north * s, alt_m};
}

bool map_to_wgs(GeoAnchor anchor, Vec3 map_point, double* out_lat_deg, double* out_lon_deg) {
    if (!out_lat_deg || !out_lon_deg) return false;
    const double s = std::sin(anchor.heading_rad), c = std::cos(anchor.heading_rad);
    const double east = map_point.x * s - map_point.y * c;
    const double north = map_point.x * c + map_point.y * s;

    const double lat0_rad = anchor.origin_lat_deg * kDegToRad;
    *out_lat_deg = anchor.origin_lat_deg + north / (kEarthRadiusM * kDegToRad);
    *out_lon_deg = anchor.origin_lon_deg + east / (kEarthRadiusM * kDegToRad * std::cos(lat0_rad));
    return true;
}

}

<div align="center">

<img src="docs/assets/hero.gif" alt="Overlume rendering one live scene as a chase camera behind the ego vehicle swings out to the verge and back, crossfading from the dark theme to the light theme and back: tracked objects with predicted paths, traffic that brakes and waits for a pedestrian on the crosswalk then pulls away, LiDAR returns, HD-map lanes and crosswalks that stay on the ground to the horizon, path ribbons, trajectory carpet, occupancy grids, generic markers and a critical alert." width="860">

# Overlume

**Real-time third-person rendering for robots. Overlume turns live sensor and autonomy data into one picture a person can read, through a small POD-only C++ API.**

[![lint](https://github.com/amerghazal7/overlume/actions/workflows/lint.yml/badge.svg)](https://github.com/amerghazal7/overlume/actions/workflows/lint.yml)
[![build](https://github.com/amerghazal7/overlume/actions/workflows/build.yml/badge.svg)](https://github.com/amerghazal7/overlume/actions/workflows/build.yml)
[![License](https://img.shields.io/badge/license-Apache--2.0-blue.svg)](LICENSE)

[Hello frame](#hello-frame) ·
[Gallery](#gallery) ·
[Features](#features) ·
[Quick start](#quick-start) ·
[Install](#install) ·
[ROS 2 example](#ros-2-example-node) ·
[Architecture](#architecture) ·
[Docs](#documentation) ·
[Contributing](#contributing)

</div>

---

Overlume is a ROS-free C++ rendering library built on [Google Filament](https://github.com/google/filament), with a small example ROS 2 node that shows how to feed it. You give the library a plain-data scene: ego vehicle, tracked objects, paths, map, occupancy grids, alerts and point clouds. It renders the scene offscreen, with no display, and returns an RGB buffer.

- **POD-only public API.** Two headers, `api.h` and `scene.h`, with no `std::` types crossing the boundary. They are append-only, and `overlume/scripts/check_pod_header.sh` enforces this.
- **Headless.** Frames render into an EGL pbuffer, so no window system is needed.
- **Data-driven themes.** Two YAML themes ship, `dark_adas` and `light_clay`, with an animated crossfade between them.
- **Every element can be styled and switched off.** Each rendered element has style tokens and a disable knob.
- **Embeddable.** The library knows nothing about ROS or any robot stack: an integration converts its own data into the POD scene. A small [example node](ros/src/overlume_ros/README.md) shows how.

Version 1.3.0. The scene ABI is `kSceneVersion = 9`. On an RTX 3090 the measured render time is about 10 ms p50 at roughly 30 Hz.

## Hello frame

Condensed from [`examples/01_hello_frame.cpp`](examples/01_hello_frame.cpp). The full example adds error handling and writes a PNG.

```cpp
#include <overlume/api.h>
#include <overlume/scene.h>
#include <vector>

overlume::RenderConfig config{};
config.width = 640;
config.height = 480;
config.quality = 1;                                 // 0 low, 1 med, 2 high
config.theme_assets_dir = "overlume/assets/themes"; // the example takes this as an argument
config.initial_theme = "dark_adas";

overlume::VisualRenderer* renderer = overlume::create_renderer(config);  // nullptr if no GPU/EGL

overlume::CameraPose pose{};
pose.eye[0] = -4.0;   pose.eye[1] = 0.0;    pose.eye[2] = 3.5;
pose.target[0] = 2.0; pose.target[1] = 0.0; pose.target[2] = -0.5;
pose.vfov_deg = 80.0;

std::vector<uint8_t> rgb(static_cast<size_t>(config.width) * config.height * 3);
overlume::FrameView view{rgb.data(), config.width, config.height};
bool ok = overlume::render_frame(renderer, pose, view);  // rgb now holds the frame

overlume::destroy_renderer(renderer);
```

[`examples/`](examples/README.md) holds six runnable examples, and each one writes a PNG headlessly: `01_hello_frame`, `02_scene_population`, `03_themes`, `04_virtual_camera`, `05_environment` and `06_overlays_and_pointcloud`.

## Gallery

These are golden frames from the test suite: the library renders them headlessly and the gate compares every run against them. The one exception is the hybrid frame, which an integrating node composites.

<table>
  <tr>
    <td align="center" width="33%"><img src="overlume/tests/goldens/objects_mixed_dark_adas.png" alt="Tracked objects" width="260"><br><sub><b>Tracked objects</b><br>classes, labels, predicted paths</sub></td>
    <td align="center" width="33%"><img src="overlume/tests/goldens/ribbons_three_roles_dark_adas.png" alt="Path ribbons" width="260"><br><sub><b>Path ribbons</b><br>behavior, global and local roles</sub></td>
    <td align="center" width="33%"><img src="overlume/tests/goldens/ogm_offroad_light_clay.png" alt="Occupancy grids" width="260"><br><sub><b>Occupancy grids</b><br>per-layer colour ramps</sub></td>
  </tr>
  <tr>
    <td align="center"><img src="overlume/tests/goldens/alerts_warning_dark_adas.png" alt="Alert polygons" width="260"><br><sub><b>Alert polygons</b><br>info, warning, critical</sub></td>
    <td align="center"><img src="overlume/tests/goldens/markers_parity_dark_adas.png" alt="Generic markers" width="260"><br><sub><b>Generic markers</b><br>RViz-marker parity</sub></td>
    <td align="center"><img src="overlume/tests/goldens/bowl_test_town_dark_adas.png" alt="Surround-view bowl" width="260"><br><sub><b>Surround-view bowl</b><br>up to 6 camera feeds</sub></td>
  </tr>
  <tr>
    <td align="center"><img src="overlume/tests/goldens/hybrid_test_town_merged_node.png" alt="Hybrid mode" width="260"><br><sub><b>Hybrid mode</b><br>bowl plus colourised lidar (node frame; pre-fix capture, re-shoot pending)</sub></td>
    <td align="center"><img src="overlume/tests/goldens/environment_stream_dark_adas.png" alt="Streamed environment" width="260"><br><sub><b>Streamed buildings</b><br>Cesium 3D Tiles</sub></td>
    <td align="center"><img src="overlume/tests/goldens/transition_t0_4.png" alt="Theme crossfade" width="260"><br><sub><b>Theme crossfade</b><br>dark_adas to light_clay</sub></td>
  </tr>
</table>

<details>
<summary>More: HD map, ego, baked buildings, both themes, environment sources compared</summary>

<table>
  <tr>
    <td align="center"><img src="overlume/tests/goldens/junction_cleanup_dark_adas.png" alt="HD-map junction" width="260"><br><sub><b>HD-map elements</b></sub></td>
    <td align="center"><img src="overlume/tests/goldens/ego_clay_box_dark_adas.png" alt="Ego clay box" width="260"><br><sub><b>Ego clay-box fallback</b></sub></td>
    <td align="center"><img src="overlume/tests/goldens/environment_test_town_dark_adas.png" alt="Baked environment" width="260"><br><sub><b>Baked OSM buildings</b></sub></td>
  </tr>
  <tr>
    <td align="center"><img src="overlume/tests/goldens/map_ego_offset_dark_adas.png" alt="dark_adas theme" width="260"><br><sub><b>dark_adas</b></sub></td>
    <td align="center"><img src="overlume/tests/goldens/map_ego_offset_light_clay.png" alt="light_clay theme" width="260"><br><sub><b>light_clay</b></sub></td>
    <td align="center"><img src="overlume/tests/goldens/centerline_dots_dark_adas.png" alt="Centerline dots" width="260"><br><sub><b>Centerlines</b></sub></td>
  </tr>
</table>

<img src="docs/runbooks/env_source_captures/env_source_contact_sheet.png" alt="Contact sheet comparing the baked, Cesium OSM Buildings and Google Photorealistic 3D Tiles environment sources.">

</details>

## Features

| Element | What you get |
|---|---|
| Ego vehicle | A glTF model via `set_ego_model`, or a clay-box fallback |
| Tracked objects | CAR, TRUCK_VAN, BUS, PEDESTRIAN, CYCLIST and UNKNOWN, each with a predicted path, a label and a staleness fade. CC0 models ship for car, truck/van and pedestrian; the other classes use a clay box |
| Path ribbons | BEHAVIOR, GLOBAL and LOCAL roles, with opacity and metre-based fade |
| HD-map elements | Centerlines, boundaries, crosswalks, stop lines, junctions, road edges and road surface |
| Occupancy grids | Per-layer colour ramps (`ogm.dynamic`, `ogm.geometric`) with yaw, smooth reconstruction (`ogm.smoothing`) |
| Alert polygons | Info, warning and critical severities, coloured by the theme |
| Generic markers | CUBE, SPHERE, CYLINDER, ARROW, LINE_STRIP, LINE_LIST, POINTS, TEXT, TRIANGLE_LIST and MESH (parity with RViz markers) |
| Point clouds | Per-point RGBA. An integration can colourise lidar from the cameras |
| Trajectory carpet | `TrajectoryCarpet` scene layer |
| Surround-view bowl | Stitches up to 6 camera feeds onto a bowl mesh, with feathering and exposure compensation |
| Environment | Baked OSM clay buildings or streamed Cesium 3D Tiles, switchable live |
| Scene dressing | Ground grid, sky, fog, sun shadows and image-based lighting, all set by theme tokens |
| HUD | A speed and mode readout plus leader-line callouts, composited by the integration |
| Quality | Presets 0 low, 1 med and 2 high via `set_quality`, left to the integration |

<details>
<summary><b>Public API summary</b></summary>

**Core** (`api.h`): `create_renderer`, `destroy_renderer`, `render_frame`.

**Scene** (`scene.h`):

| Area | Functions |
|---|---|
| Scene | `set_scene(SceneGraph)` |
| Theme | `set_theme(name, at_sec, transition_sec)`, `theme_assets_loaded`, `theme_parses`, `get_hud_colors` |
| Models | `set_ego_model(gltf, fallback_dims)`, `set_object_model_dir` |
| Projection | `project_to_screen` |
| Surround view | `set_bowl_config`, `set_bowl_visible`, `set_self_view_masks`, `set_camera_motion_delta`, `set_camera_frame` (up to `kMaxBowlCameras = 6`) |
| Environment | `set_environment_source(uri, GeoAnchor)`, `environment_source_state` (NONE, BAKED, STREAMING, STREAMING_FALLBACK), `set_environment_visible`, `environment_visible` |
| Quality | `set_quality`, `get_quality` |

A struct change bumps `kSceneVersion`; adding a free function bumps nothing. The library takes a raw `CameraPose`. Camera presets live in the integration.

</details>

### Themes

Themes are YAML token files in `overlume/assets/themes/`. The tokens cover:

- the palette: sky, ground, fog, lane, ribbon, ego, road, building, object tints and alerts
- material, emissive and grid fade
- HUD, sun, IBL and fog
- ribbon widths and fades, and object opacity
- environment tile radius and OGM ramps

`set_theme(..., transition_sec)` switches theme with a crossfade.

### Environment sources

- **Offline bake.** `overlume/scripts/bake_environment.py` turns OSM building footprints into chunked clay buildings. See the [runbook](docs/runbooks/environment_bake.md).
- **Cesium ion 3D Tiles streaming.** The URI form is `ion://<asset>?key=val`. Built-in presets:
  - Cesium OSM Buildings: `ion://96188`
  - Google Photorealistic 3D Tiles: `ion://2275207?materials=original&cache=off`

  Streaming supports terrain following, a geo-anchor from NavSatFix, automatic fallback to the baked source, and live switching with no restart. It needs `CESIUM_ION_TOKEN` set in your environment. See the [runbook](docs/runbooks/cesium.md).
- **Mapbox buildings streaming.** `mapbox://buildings` streams Mapbox's landmark models and extruded building footprints around the vehicle in the theme's clay; `mapbox://buildings?materials=original` keeps Mapbox's own look. Like `ion://`, it falls back to the baked source on network loss and switches live. It draws Mapbox's attribution on screen and needs `MAPBOX_TOKEN` set in your environment. See the [runbook](docs/runbooks/mapbox.md).
- **Terrain and imagery.** A streamed source can open a second tileset, its terrain, with satellite imagery draped on it: `mapbox://buildings,terrain?imagery=satellite` (Mapbox terrain-DEM and Mapbox Satellite) or `ion://96188?terrain=1&imagery=2` (Cesium World Terrain and Bing Maps Aerial). The terrain replaces the ground plane, the buildings stand on it, and the imagery's credit joins the attribution line. See the [runbook](docs/runbooks/terrain_imagery.md).

## Install

Prebuilt packages of the library (shared, with Filament, cesium-native and the
C++ runtime baked in and only the `overlume::*` API exported; plus an optional
static product) are published for Linux x86_64/aarch64, macOS universal2,
iOS, Windows x64/arm64 and Android (four ABIs). Every channel below installs
the same release; `<ver>` is the version of the release you want (the latest is
on the [Releases](https://github.com/amerghazal7/overlume/releases) page).
Building from source is under [Quick start](#quick-start).

Release signing key: GPG `89281DE0 3F68406F 29C62CCF 8A1D000F 68FE6404`
(`packaging/keys/overlume-release.asc`, also served at
<https://amerghazal7.github.io/overlume/overlume-release.asc>).

**Linux, apt (Debian 11+, Ubuntu 20.04+; x86_64 and arm64).** Needs glibc 2.28
or newer; the package pulls in `libegl1`, `libgles2`, `libgl1`:

```bash
sudo mkdir -p /etc/apt/keyrings
sudo curl -fsSL https://amerghazal7.github.io/overlume/overlume-release.asc -o /etc/apt/keyrings/overlume.asc
echo "deb [arch=amd64,arm64 signed-by=/etc/apt/keyrings/overlume.asc] https://amerghazal7.github.io/overlume/apt stable main" \
    | sudo tee /etc/apt/sources.list.d/overlume.list
sudo apt-get update
sudo apt-get install overlume          # runtime + headers + themes + CMake/pkg-config files
sudo apt-get install overlume-static   # optional, see "Static component" below
```

The repository keeps the newest releases, so `sudo apt-get install overlume=<ver>`
pins an older one.

**Linux, dnf/yum (RHEL, Alma, Rocky 8+, Fedora 36+).**

```bash
sudo curl -fsSL -o /etc/yum.repos.d/overlume.repo https://amerghazal7.github.io/overlume/overlume.repo
sudo dnf install overlume              # and optionally: overlume-static
```

`overlume.repo` has `gpgcheck=1` and `repo_gpgcheck=1`; dnf asks you to accept
the key on first use, compare it with the fingerprint above.

**macOS 13+ (Homebrew).**

```bash
brew install amerghazal7/overlume/overlume
```

This installs the universal2 (arm64 + x86_64) tarball under the Homebrew prefix.
The `.pkg` (installs to `/usr/local`) and the `.tar.gz` are also release assets.
Until Apple signing secrets are provisioned the `.pkg` is unsigned and not
notarised (Gatekeeper warns on a double-click; `sudo installer -pkg <file> -target /`
works regardless).

**iOS 15+ (Swift Package Manager).** In Xcode use File > Add Package
Dependencies with `https://github.com/amerghazal7/overlume-swift`, or in a
`Package.swift`:

```swift
.package(url: "https://github.com/amerghazal7/overlume-swift", from: "<ver>"),
// target dependency:
.product(name: "Overlume", package: "overlume-swift"),
```

The package is a binary target over the release's `Overlume-<ver>.xcframework.zip`
(device arm64, simulator arm64 + x86_64); its headers are C++ (POD structs), so
use it from Objective-C++ or Swift's C++ interoperability. The XCFramework has
no macOS slice: on a Mac use Homebrew, the `.pkg` or the `.tar.gz` above.

**Android (Gradle, Maven Central).** API 26+, arm64-v8a, armeabi-v7a, x86_64, x86:

```kotlin
// app/build.gradle.kts
android { buildFeatures { prefab = true } }
dependencies { implementation("io.github.amerghazal7:overlume:<ver>") }
```

```cmake
# app/src/main/cpp/CMakeLists.txt
find_package(overlume REQUIRED CONFIG)
target_link_libraries(app PRIVATE overlume::overlume)         # shared (libc++_shared or c++_static apps)
# or the static module: overlume::overlume_static
```

**Windows 10+ (x64, arm64).** Download `overlume-<ver>-windows-x64.exe` (or
`overlume-<ver>-windows-arm64.exe`) from the release and run it; it installs the runtime (DLL, headers,
themes, CMake files) and optionally the static libraries, and can add
`<prefix>\bin` to `PATH`. Silent install: `overlume-<ver>-windows-x64.exe /S /D=C:\overlume`.
Or unpack `overlume-<ver>-windows-x64.zip` anywhere and point CMake at it.
Binaries are MSVC `/MD`; until Windows signing secrets are provisioned the
installer is unsigned (SmartScreen warns).

**vcpkg (Linux, macOS, Windows).** The release carries an overlay port that
wraps the prebuilt archives (`overlume`, plus `overlume[static]` on Linux and
macOS or the `x64-windows-static-md` triplet on Windows):

```bash
curl -fsSLO https://github.com/amerghazal7/overlume/releases/download/v<ver>/overlume-<ver>-vcpkg-port.zip
unzip overlume-<ver>-vcpkg-port.zip -d overlume-vcpkg-port
vcpkg install overlume --overlay-ports=overlume-vcpkg-port/ports
```

then `-DCMAKE_TOOLCHAIN_FILE=$VCPKG_ROOT/scripts/buildsystems/vcpkg.cmake` and
`find_package(overlume CONFIG REQUIRED)`.

**Conan 2.**

```bash
curl -fsSLO https://github.com/amerghazal7/overlume/releases/download/v<ver>/overlume-<ver>-conan-recipe.zip
unzip overlume-<ver>-conan-recipe.zip -d overlume-conan
conan create overlume-conan --version <ver> -o "overlume/*:shared=True" --build=missing
```

(`shared=False` for the static product; on Linux that needs `-s compiler=clang
-s compiler.version=18 -s compiler.libcxx=libc++`.) Consume it from a
`conanfile.txt` with `overlume/<ver>` and the `CMakeDeps`/`CMakeToolchain`
generators, then `find_package(overlume CONFIG REQUIRED)`.

**Manual archives, verified.** Every release asset is listed in `SHA256SUMS`,
which is signed (`SHA256SUMS.asc`). On Linux an unpacked archive needs the
run-time libraries the packages depend on (`sudo apt-get install libegl1 libgles2 libgl1`,
or `dnf install mesa-libEGL mesa-libGLES libglvnd-glx`). Verify before unpacking:

```bash
V=<ver>; B=https://github.com/amerghazal7/overlume/releases/download/v$V
curl -fsSLO $B/overlume-$V-linux-x86_64.tar.gz -O $B/SHA256SUMS -O $B/SHA256SUMS.asc
curl -fsSL https://amerghazal7.github.io/overlume/overlume-release.asc | gpg --import
gpg --verify SHA256SUMS.asc SHA256SUMS            # "Good signature", key 89281DE0...68FE6404
sha256sum -c --ignore-missing SHA256SUMS          # shasum -a 256 -c on macOS
tar -xzf overlume-$V-linux-x86_64.tar.gz -C /opt   # relocatable: any prefix works
```

**Use it from CMake** (every channel; for a manual archive add
`-DCMAKE_PREFIX_PATH=/opt/overlume-<ver>-linux-x86_64`):

```cmake
find_package(overlume 1.0 REQUIRED)                       # shared
target_link_libraries(app PRIVATE overlume::overlume)
```

Linux and macOS also ship pkg-config (`pkg-config --cflags --libs overlume`).
Set `RenderConfig::theme_assets_dir = nullptr` to use the installed
themes (found next to the library, also from a relocated archive). With no GPU
or EGL device `create_renderer` returns `nullptr` rather than crashing.

**Static component.** `overlume-static` (apt/dnf), `overlume[static]` (vcpkg),
the `static` CMake component and the Windows installer's "Static libraries"
checkbox give `liboverlume.a` plus its dependency archives:

```cmake
find_package(overlume 1.0 REQUIRED COMPONENTS static)
target_link_libraries(app PRIVATE overlume::overlume_static)
```

On Linux the static archive was built with clang and libc++ 18 and does not
bring a C++ runtime: the consumer must use **clang >= 18 with
`-stdlib=libc++`** (CMake refuses a gcc/libstdc++ consumer at configure time
with a clear message). Ubuntu 22.04 and EL9 ship no libc++ 18 and are
unsupported for static; the shared library works with any compiler. On
Windows the static archive is `/MD` Release: link it from a Release or
RelWithDebInfo consumer, with a VS 2022 >= 17.14 linker for x64 and VS 2026
(VC runtime >= 14.51) for arm64.

Known limits of the current releases: no Metal frame has been rendered on a
hosted macOS runner (the macOS and iOS packages ship without a verified Metal render; see
open item 13 in [`docs/status.md`](docs/status.md) and
[`docs/runbooks/release.md`](docs/runbooks/release.md)), and
Apple notarisation and Windows Authenticode signing run only once their
secrets exist. Third-party licenses of everything shipped inside the
binaries are in [`NOTICE`](NOTICE).

## Quick start

> [!IMPORTANT]
> **Install Git LFS first.** Goldens, fixtures, fonts, models and the images in `docs/` are stored in Git LFS. Run `git lfs install` before you clone, or `git lfs pull` in a clone you already have. Without LFS those files are 130-byte pointers, and the golden stage of the gate fails.

```bash
git clone git@github.com:amerghazal7/overlume.git && cd overlume

# 1. Toolchain: clang-18 / libc++-18, installed without root and cached in ~/.cache (safe to re-run)
overlume/scripts/setup_toolchain_cesium.sh

# 2. Library
cmake --toolchain "$PWD/overlume/cmake/toolchain-clang-libcxx.cmake" \
    -B overlume/build -S overlume -DOVERLUME_ENABLE_CESIUM=ON
cmake --build overlume/build -j

# 3. Render your first frame headlessly to a PNG
overlume/build/examples/01_hello_frame
```

**Requirements**

| | |
|---|---|
| OS | Ubuntu 22.04 (glibc 2.35) |
| GPU | Any GPU with EGL. Hosted CI runs only the CPU-only tests |
| Library | clang-18 / libc++-18 (installed by the script) and CMake 3.18 or newer. Filament is pinned to the sha256-verified 1.56.5 prebuilt SDK, because newer releases need glibc 2.38 or later |
| Example node | ROS 2 Humble (optional) |

> [!NOTE]
> The library is built with clang/libc++ and a ROS node with gcc/libstdc++. The two never meet at a `std::` boundary, which is why the public API is POD-only. See [ADR-0003](docs/adr/0003-pod-boundary-clang-libcxx-lib.md) and [`overlume/README.md`](overlume/README.md).

## ROS 2 example node

`ros/src/overlume_ros/` is a deliberately small example (one source file) showing how to feed the library from ROS 2 Humble: TF for the ego pose, one `PointCloud2`, one `OccupancyGrid` and one `Path` in, a `sensor_msgs/Image` at a fixed rate out. It builds against an installed library (the apt package, or a prefix staged with `cmake --install overlume/build --prefix <dir> --component overlume` and passed as `OVERLUME_DIR=<dir>/lib/cmake/overlume`):

```bash
ros/colcon_build.sh && source ros/install/setup.bash
ros2 launch overlume_ros overlume_node.launch.py
```

See [`ros/src/overlume_ros/README.md`](ros/src/overlume_ros/README.md). The example is not a robot integration. Topic profiles, calibration, adapters for a particular autonomy stack and replay tests against recorded data belong in a downstream integration repository (see "Repository boundary" in [`AGENTS.md`](AGENTS.md)).

## Architecture

```mermaid
flowchart LR
  subgraph Int["Integration (your node, gcc/libstdc++)"]
    A["Convert your data<br/>to the POD scene"]
  end
  subgraph Lib["overlume library (clang/libc++, Filament)"]
    R["POD API<br/>set_scene / render_frame"]
  end
  A -- "SceneGraph (POD)" --> R
  R -- "RGB frame" --> O["your image topic"]
```

## Testing

```bash
tools/ci_visual_mode.sh
```

The pre-merge gate runs six stages:

1. POD header check
2. library ctest suite
3. example node (colcon build and test against a prefix staged from the library build)
4. tools pytest suite
5. golden suite
6. examples

The gate needs a GPU with EGL; run it in the foreground. Hosted CI (`lint`, `build`) runs the CPU-only subset with Cesium switched off. See [`docs/runbooks/ci_gate.md`](docs/runbooks/ci_gate.md).

Golden images are promoted by a human. A failing golden is a finding to investigate, not a file to overwrite.

## Documentation

- [Docs index](docs/README.md): architecture, ADRs, runbooks, plans and the status ledger.
- [`docs/status.md`](docs/status.md): shipped epics, open items and known gaps.
- [Examples guide](examples/README.md).
- [API reference](https://amerghazal7.github.io/overlume/): published to GitHub Pages on every push to `main`, or build it locally with `cmake --build overlume/build --target docs` (Doxygen). It is a symbol listing only.

## Roadmap

- **Bus and cyclist models.** These classes fall back to a clay box until models ship.

## Contributing

Contributions are welcome. [CONTRIBUTING.md](CONTRIBUTING.md) covers the toolchain, the gate, the golden-promotion convention and what a PR should include. Participation is governed by the [Code of Conduct](CODE_OF_CONDUCT.md) (Contributor Covenant 2.1). To report a vulnerability, see [SECURITY.md](SECURITY.md). Release notes are in [CHANGELOG.md](CHANGELOG.md).

No test needs a token or network access. Keep tokens such as `CESIUM_ION_TOKEN` in your environment, and never commit them.

## Provenance

Overlume was created by Amer Ghazal as a personal open-source project and is maintained by him. It was integrated at Micropolis Robotics on a deployed robot; the robot-specific integration lives in a private overlay. Copyright 2026 Amer Ghazal, Apache-2.0.

## License

Apache-2.0. See [LICENSE](LICENSE), and [NOTICE](NOTICE) for third-party attributions.

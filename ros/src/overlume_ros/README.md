# overlume_ros

A small example showing how to feed the Overlume library from ROS 2. It is one plain `rclcpp`
node in one source file (`src/overlume_node.cpp`), meant to be read and copied, not a product.

| Input | Type | Becomes |
|---|---|---|
| TF `map` to `base_link` | `tf2` | ego pose and the chase camera |
| `/points` | `sensor_msgs/PointCloud2` (float32 `x y z`, in `base_link`) | point cloud |
| `/ogm` | `nav_msgs/OccupancyGrid` (in `map`) | ground grid |
| `/path` | `nav_msgs/Path` (in `map`) | path ribbon |
| `/rendering/image` | `sensor_msgs/Image` (`rgb8`), output | the rendered frame, at `fps` |

Parameters: `cloud_topic`, `grid_topic`, `path_topic`, `image_topic`, `map_frame`, `base_frame`,
`width`, `height`, `fps`, `theme`, `theme_dir`.

Each input is held: the last grid, cloud and path stay on screen (the library would otherwise fade a
layer that is not refreshed within about a second). The grid subscription is volatile and reliable,
so it matches a default publisher; a latched publisher that sends once must send again after this
node starts.

The library is clang/libc++ and this node is gcc/libstdc++, so the node includes only the POD
public headers (`overlume/api.h`, `overlume/scene.h`) and links `overlume::overlume` found with
`find_package(overlume CONFIG REQUIRED)`.

## Build and run

With the `overlume` package installed (or `-Doverlume_DIR=<prefix>/lib/cmake/overlume` for a
prefix staged with `cmake --install overlume/build --prefix <dir> --component overlume`):

```sh
ros/colcon_build.sh
source ros/install/setup.bash
ros2 launch overlume_ros overlume_node.launch.py
```

Without a GPU/EGL the node logs `no renderer` and publishes nothing. `colcon test` runs one smoke
test that publishes TF, then a grid, then a cloud and path, and expects each to change the frame
compared with the one before; it skips cleanly without a GPU/EGL.

Robot- or stack-specific integration (topic profiles, calibration, adapters, replay tests against
recorded data) does not belong here; see "Repository boundary" in `AGENTS.md`.

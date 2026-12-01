# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Amer Ghazal

"""Smoke test: launch the node, feed it TF + a grid + a cloud + a path, expect a non-flat frame.

Skips (does not fail) when the node reports that it has no renderer (no GPU/EGL), the same way the
library's own tests skip.
"""
import os
import random
import struct
import subprocess
import tempfile
import time

import pytest
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, PointCloud2, PointField
from tf2_msgs.msg import TFMessage

NODE = os.environ["OVERLUME_NODE_EXE"]


def _cloud(stamp):
    pts = [(x * 0.5, y * 0.5, 0.2 * ((x + y) % 3)) for x in range(-20, 20) for y in range(-20, 20)]
    msg = PointCloud2()
    msg.header.frame_id = "base_link"
    msg.header.stamp = stamp
    msg.height, msg.width = 1, len(pts)
    msg.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                  for i, n in enumerate("xyz")]
    msg.point_step = 12
    msg.row_step = 12 * len(pts)
    msg.is_dense = True
    msg.data = b"".join(struct.pack("<fff", *p) for p in pts)
    return msg


def _grab(node, frames, tf_pub, cloud_pub, path_pub, path, with_cloud, seconds=2.0):
    """Publish TF (and optionally cloud + path) for a while; return the newest frame's bytes."""
    frames.clear()
    end = time.time() + seconds
    while time.time() < end:
        stamp = node.get_clock().now().to_msg()
        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id, tf.child_frame_id = "map", "base_link"
        tf.transform.rotation.w = 1.0
        tf_pub.publish(TFMessage(transforms=[tf]))
        if with_cloud:
            cloud_pub.publish(_cloud(stamp))
            path_pub.publish(path)
        rclpy.spin_once(node, timeout_sec=0.1)
    return bytes(frames[-1].data) if frames else None


def _differs(a, b, tol=8):
    return sum(1 for x, y in zip(a, b) if abs(x - y) > tol)


def test_each_input_changes_the_frame():
    os.environ["ROS_DOMAIN_ID"] = str(random.randint(100, 200))
    log = tempfile.TemporaryFile("w+")
    proc = subprocess.Popen([NODE, "--ros-args", "-p", "fps:=5.0"], stdout=log, stderr=log)
    rclpy.init()
    node = rclpy.create_node("overlume_smoke_test")
    frames = []
    node.create_subscription(Image, "/rendering/image", frames.append, qos_profile_sensor_data)
    tf_pub = node.create_publisher(TFMessage, "/tf", 10)
    grid_pub = node.create_publisher(OccupancyGrid, "/ogm", 1)  # default (volatile) QoS
    cloud_pub = node.create_publisher(PointCloud2, "/points", 1)
    path_pub = node.create_publisher(Path, "/path", 1)

    grid = OccupancyGrid()
    grid.header.frame_id = "map"
    grid.info.resolution = 0.5
    grid.info.width = grid.info.height = 40
    grid.info.origin.position.x = grid.info.origin.position.y = -10.0
    grid.info.origin.orientation.w = 1.0
    grid.data = [100 if (i % 40 + i // 40) % 7 == 0 else 0 for i in range(1600)]

    path = Path()
    path.header.frame_id = "map"
    for i in range(20):
        ps = PoseStamped()
        ps.pose.position.x = float(i)
        ps.pose.orientation.w = 1.0
        path.poses.append(ps)

    args = (node, frames, tf_pub, cloud_pub, path_pub, path)
    try:
        # Wait for the first frame (the node starts a renderer, which can take a while).
        deadline = time.time() + 60
        while time.time() < deadline and not frames and proc.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.2)
            log.seek(0)
            if "no renderer" in log.read():
                pytest.skip("no GPU/EGL")
        log.seek(0)
        if "no renderer" in log.read():
            pytest.skip("no GPU/EGL")
        assert frames, "no frame arrived within 60 s"

        tf_only = _grab(*args, with_cloud=False)
        assert tf_only, "no frame with TF only"

        # The grid is published once, with default QoS: it must arrive and stay on screen.
        grid_deadline = time.time() + 30
        while grid_pub.get_subscription_count() == 0 and time.time() < grid_deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        grid_pub.publish(grid)
        with_grid = _grab(*args, with_cloud=False, seconds=3.0)
        assert _differs(tf_only, with_grid) > 500, "the grid did not change the frame"

        with_all = _grab(*args, with_cloud=True)
        assert _differs(with_grid, with_all) > 500, "the cloud and path did not change the frame"
    finally:
        proc.terminate()
        proc.wait(10)
        node.destroy_node()
        rclpy.shutdown()

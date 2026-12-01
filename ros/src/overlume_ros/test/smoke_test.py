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
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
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


def test_frame_is_not_flat():
    os.environ["ROS_DOMAIN_ID"] = str(random.randint(100, 200))
    log = tempfile.TemporaryFile("w+")
    proc = subprocess.Popen([NODE, "--ros-args", "-p", "fps:=5.0"], stdout=log, stderr=log)
    rclpy.init()
    node = rclpy.create_node("overlume_smoke_test")
    frames = []
    node.create_subscription(Image, "/rendering/image", frames.append, qos_profile_sensor_data)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
    tf_pub = node.create_publisher(TFMessage, "/tf", 10)
    grid_pub = node.create_publisher(OccupancyGrid, "/ogm", latched)
    cloud_pub = node.create_publisher(PointCloud2, "/points", 1)
    path_pub = node.create_publisher(Path, "/path", 1)

    grid = OccupancyGrid()
    grid.header.frame_id = "map"
    grid.info.resolution = 0.5
    grid.info.width = grid.info.height = 40
    grid.info.origin.position.x = grid.info.origin.position.y = -10.0
    grid.info.origin.orientation.w = 1.0
    grid.data = [100 if (i % 40 + i // 40) % 7 == 0 else 0 for i in range(1600)]
    grid_pub.publish(grid)

    path = Path()
    path.header.frame_id = "map"
    for i in range(20):
        ps = PoseStamped()
        ps.pose.position.x = float(i)
        ps.pose.orientation.w = 1.0
        path.poses.append(ps)

    try:
        deadline = time.time() + 60
        while time.time() < deadline and not frames and proc.poll() is None:
            stamp = node.get_clock().now().to_msg()
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id, tf.child_frame_id = "map", "base_link"
            tf.transform.rotation.w = 1.0
            tf_pub.publish(TFMessage(transforms=[tf]))
            cloud_pub.publish(_cloud(stamp))
            path_pub.publish(path)
            rclpy.spin_once(node, timeout_sec=0.2)
        log.seek(0)
        if "no renderer" in log.read():
            pytest.skip("no GPU/EGL")
        assert frames, "no frame arrived within 60 s"
        d = bytes(frames[0].data)
        assert len(d) == frames[0].width * frames[0].height * 3
        assert len(set(zip(d[0::3], d[1::3], d[2::3]))) > 1, "frame is a single flat colour"
    finally:
        proc.terminate()
        proc.wait(10)
        node.destroy_node()
        rclpy.shutdown()

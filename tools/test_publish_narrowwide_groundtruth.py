#!/usr/bin/env python3
"""Run with sourced ROS: /usr/bin/python3 -m unittest discover -s tools -p 'test_*.py'."""
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from publish_narrowwide_groundtruth import Trajectory, pose_matrix


class TrajectoryTest(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.file = Path(self.directory.name) / 'gt.txt'

    def save(self, rows):
        np.savetxt(self.file, rows, fmt='%.12f')

    def test_interpolation_and_right_extrinsic(self):
        q = Rotation.from_euler('z', 90, degrees=True).as_quat()
        self.save([[100, 0, 0, 0, 0, 0, 0, 1.00000007], [100.1, 2, 0, 0, *q]])
        trajectory = Trajectory(self.file)
        pose = trajectory.sample(100.05, .06)
        np.testing.assert_allclose(pose[:3, 3], [1, 0, 0], atol=1e-9)
        np.testing.assert_allclose(pose[:3, :3], Rotation.from_euler('z', 45, degrees=True).as_matrix(), atol=1e-9)
        extrinsic = pose_matrix([1, 0, 0], [0, 0, 0, 1])
        transformed = Trajectory(self.file, .5, extrinsic)
        np.testing.assert_allclose(transformed.poses[1, :3, 3], [2, 1, 0], atol=1e-9)
        self.assertAlmostEqual(transformed.times[0], 100.5)
        self.assertIsNone(trajectory.sample(99, .06))
        self.assertIsNone(trajectory.sample(101, .06))

    def test_invalid_rows_and_gaps(self):
        row = [100, 0, 0, 0, 0, 0, 0, 1]
        for rows in ([row], [row, row], [row, [101, 0, 0, 0, 0, 0, 0, 0]],
                     [row, [101, np.nan, 0, 0, 0, 0, 0, 1]]):
            self.save(rows)
            with self.assertRaises(ValueError):
                Trajectory(self.file)
        self.save([row, [101, 1, 0, 0, 0, 0, 0, 1]])
        trajectory = Trajectory(self.file)
        self.assertIsNone(trajectory.sample(100.5, .06))
        self.assertIsNone(trajectory.sample(100.99, .06))
        self.assertIsNotNone(trajectory.sample(101, .06))


class RosPublisherTest(unittest.TestCase):
    def test_clock_alignment_pause_seek_and_tf(self):
        import rclpy
        from geometry_msgs.msg import PoseStamped
        from nav_msgs.msg import Odometry, Path as PathMessage
        from rosgraph_msgs.msg import Clock
        from tf2_msgs.msg import TFMessage
        from rclpy.qos import QoSProfile, DurabilityPolicy

        rclpy.init()
        node = rclpy.create_node('groundtruth_publisher_test')
        received, paths, transforms = [], [], []
        subscriptions = [
            node.create_subscription(Odometry, '/groundtruth/odom', received.append, 100),
            node.create_subscription(PathMessage, '/groundtruth/path', paths.append,
                                     QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
            node.create_subscription(TFMessage, '/tf', transforms.append, 100),
        ]
        clock = node.create_publisher(Clock, '/clock', 10)
        lio = node.create_publisher(Odometry, '/lio/odom', 10)

        def pump(seconds=.15):
            until = time.monotonic() + seconds
            while time.monotonic() < until:
                rclpy.spin_once(node, timeout_sec=.01)

        def set_clock(stamp):
            message = Clock()
            message.clock.sec, message.clock.nanosec = divmod(round(stamp * 1e9), 1_000_000_000)
            clock.publish(message)
            pump()

        def align(x):
            message = Odometry()
            message.header.frame_id = 'world'
            message.header.stamp.sec, message.header.stamp.nanosec = 100, 50_000_000
            message.pose.pose.position.x = float(x)
            q = Rotation.from_euler('z', 90, degrees=True).as_quat()
            (message.pose.pose.orientation.x, message.pose.pose.orientation.y,
             message.pose.pose.orientation.z, message.pose.pose.orientation.w) = map(float, q)
            lio.publish(message)
            pump()

        with tempfile.TemporaryDirectory() as directory:
            file = Path(directory) / 'gt.txt'
            np.savetxt(file, [[100 + i * .1, i, 0, 0, 0, 0, 0, 1] for i in range(5)])
            with (Path(directory) / 'node.log').open('w+') as log:
                process = subprocess.Popen([sys.executable, str(Path(__file__).with_name(
                    'publish_narrowwide_groundtruth.py')), '--file', str(file), '--publish-tf'],
                    stdout=log, stderr=subprocess.STDOUT)
                try:
                    until = time.monotonic() + 8
                    while not clock.get_subscription_count() or not lio.get_subscription_count():
                        if process.poll() is not None or time.monotonic() > until:
                            log.seek(0)
                            self.fail('Publisher startup failed: ' + log.read())
                        pump(.05)
                    set_clock(100.05)
                    self.assertFalse(received, 'must wait for first LIO alignment')
                    align(10)
                    set_clock(100.2)
                    self.assertTrue(received)
                    p = received[-1].pose.pose.position
                    np.testing.assert_allclose([p.x, p.y, p.z], [10, 1.5, 0], atol=1e-6)
                    self.assertEqual(received[-1].header.frame_id, 'world')
                    self.assertEqual(received[-1].header.stamp.nanosec, 200_000_000)
                    count = len(received)
                    pump(.6)
                    self.assertEqual(len(received), count, 'paused bag repeated odometry')
                    self.assertEqual(len(paths[-1].poses), 2)
                    self.assertEqual(transforms[-1].transforms[-1].child_frame_id, 'groundtruth_imu')
                    set_clock(100.4)  # Forward seek fills the path through the latest sample.
                    pump(.6)
                    self.assertEqual(len(paths[-1].poses), 4)
                    set_clock(100.05)  # Backward seek discards the old alignment and path.
                    self.assertEqual(len(paths[-1].poses), 0)
                    align(20)
                    set_clock(100.2)
                    pump(.6)
                    self.assertEqual(len(paths[-1].poses), 2)
                    self.assertAlmostEqual(received[-1].pose.pose.position.x, 20)
                finally:
                    process.send_signal(signal.SIGINT)
                    process.wait(timeout=5)
                    node.destroy_node()
                    rclpy.shutdown()
                self.assertEqual(process.returncode, 0)


if __name__ == '__main__':
    unittest.main()

#!/usr/bin/env python3
"""Publish TUM ground truth against bag time, optionally aligned to LIO world.

Run with /usr/bin/python3 after sourcing ROS 2. Input columns:
timestamp_seconds x y z qx qy qz qw. This is visualization, not ATE alignment.
"""

import argparse
from bisect import bisect_left, bisect_right
from pathlib import Path
import sys
import time

import numpy as np
from scipy.spatial.transform import Rotation, Slerp


def pose_matrix(position, quaternion):
    transform = np.eye(4)
    transform[:3, :3] = Rotation.from_quat(quaternion).as_matrix()
    transform[:3, 3] = position
    return transform


class Trajectory:
    def __init__(self, filename, time_offset=0.0, gt_from_imu=None):
        rows = np.loadtxt(filename, ndmin=2)
        if rows.shape[1] != 8 or len(rows) < 2 or not np.isfinite(rows).all():
            raise ValueError("Expected at least two finite TUM rows: t x y z qx qy qz qw")
        self.times = rows[:, 0] + time_offset
        if (self.times < 0).any() or (np.diff(self.times) <= 0).any():
            raise ValueError("Ground-truth timestamps must be nonnegative and strictly increasing")
        if (np.linalg.norm(rows[:, 4:8], axis=1) < 1e-8).any():
            raise ValueError("Ground truth contains a zero quaternion")
        # Normalize small quaternion norm errors in the supplied files.
        rotations = Rotation.from_quat(rows[:, 4:8])
        self.poses = np.repeat(np.eye(4)[None], len(rows), axis=0)
        self.poses[:, :3, :3] = rotations.as_matrix()
        self.poses[:, :3, 3] = rows[:, 1:4]
        if gt_from_imu is not None:
            self.poses = self.poses @ gt_from_imu
        self.rotations = Rotation.from_matrix(self.poses[:, :3, :3])
        self.slerp = Slerp(self.times, self.rotations)

    def sample(self, stamp, max_diff):
        """Interpolate a matched pose without extrapolating beyond truth coverage."""
        if stamp < self.times[0] or stamp > self.times[-1]:
            return None
        right = min(bisect_left(self.times, stamp), len(self.times) - 1)
        left = max(0, right - 1)
        if min(abs(self.times[left] - stamp), abs(self.times[right] - stamp)) > max_diff:
            return None
        if right != left and self.times[right] - self.times[left] > 2 * max_diff:
            # Allow exact samples at the edges of gaps, but don't interpolate through them.
            if abs(self.times[right] - stamp) < 1e-6:
                return self.poses[right].copy()
            return None
        pose = np.eye(4)
        pose[:3, :3] = self.slerp(stamp).as_matrix()
        for axis in range(3):
            pose[axis, 3] = np.interp(stamp, self.times, self.poses[:, axis, 3])
        return pose


def parse_args(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--file", type=Path, required=True, help="Ground-truth TUM text file")
    parser.add_argument("--alignment", choices=["first-pose", "none"], default="first-pose")
    parser.add_argument("--lio-topic", default="/lio/odom")
    parser.add_argument("--frame-id", default="world")
    parser.add_argument("--topic-prefix", default="/groundtruth")
    parser.add_argument("--time-offset", type=float, default=0.0,
                        help="Seconds added to truth timestamps; default preserves sensor time")
    parser.add_argument("--max-diff", type=float, default=0.06,
                        help="Matching tolerance in seconds; interpolation gaps limited to twice this")
    parser.add_argument("--path-rate", type=float, default=2.0, help="Maximum path publication rate (Hz)")
    parser.add_argument("--gt-from-imu", type=float, nargs=7,
                        metavar=("TX", "TY", "TZ", "QX", "QY", "QZ", "QW"),
                        help="Optional T_GTbody_IMU, applied on the right of each truth pose")
    parser.add_argument("--publish-tf", action="store_true", help="Publish frame-id -> groundtruth_imu")
    args = parser.parse_args(argv)
    if not np.isfinite([args.time_offset, args.max_diff, args.path_rate]).all() or \
            args.max_diff <= 0 or args.path_rate <= 0:
        parser.error("time-offset must be finite; max-diff and path-rate must be finite and positive")
    if args.gt_from_imu is not None and (not np.isfinite(args.gt_from_imu).all() or
            np.linalg.norm(args.gt_from_imu[3:]) < 1e-8):
        parser.error("gt-from-imu must contain finite values and a nonzero quaternion")
    return args


def main():
    import rclpy
    from rclpy.clock import Clock, ClockType
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from rclpy.utilities import remove_ros_args
    from geometry_msgs.msg import PoseStamped, TransformStamped
    from nav_msgs.msg import Odometry, Path as PathMessage
    from tf2_ros import TransformBroadcaster

    args = parse_args(remove_ros_args(sys.argv)[1:])
    extrinsic = None
    if args.gt_from_imu is not None:
        extrinsic = pose_matrix(args.gt_from_imu[:3], args.gt_from_imu[3:])
    try:
        trajectory = Trajectory(args.file, args.time_offset, extrinsic)
    except (OSError, ValueError) as error:
        raise SystemExit(f"Cannot load ground truth: {error}") from error

    class Publisher(Node):
        def __init__(self):
            super().__init__("narrowwide_groundtruth", parameter_overrides=[
                Parameter("use_sim_time", value=True)])
            if not self.get_parameter("use_sim_time").value:
                raise ValueError("This publisher requires use_sim_time=true and a bag /clock")
            prefix = args.topic_prefix.rstrip("/")
            self.odom_pub = self.create_publisher(Odometry, prefix + "/odom", 20)
            self.path_pub = self.create_publisher(PathMessage, prefix + "/path", QoSProfile(
                depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.broadcaster = TransformBroadcaster(self) if args.publish_tf else None
            self.last_clock = None
            self.reset()
            self.subscription = self.create_subscription(Odometry, args.lio_topic, self.align, 100)
            # Steady timer also observes clock rollback while simulated time is paused.
            self.timer = self.create_timer(.02, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
            self.get_logger().info(
                f"Loaded {len(trajectory.times)} poses, {trajectory.times[0]:.6f}.."
                f"{trajectory.times[-1]:.6f}; alignment={args.alignment}; waiting for /clock")

        def reset(self):
            self.transform = np.eye(4) if args.alignment == "none" else None
            self.cursor = 0
            self.path = PathMessage()
            self.path.header.frame_id = args.frame_id
            self.last_path_stamp = None
            self.path_dirty = False
            self.warned_time = False

        def check_clock(self):
            stamp = self.get_clock().now().nanoseconds
            if self.last_clock is not None and stamp < self.last_clock:
                self.reset()
                self.path_pub.publish(self.path)
                self.get_logger().info("Bag time rolled back: cleared path and alignment")
            self.last_clock = stamp
            return stamp * 1e-9

        def align(self, message):
            self.check_clock()
            if self.transform is not None:
                return
            if message.header.frame_id != args.frame_id:
                self.get_logger().warning("LIO frame differs from --frame-id; refusing alignment", once=True)
                return
            stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
            truth = trajectory.sample(stamp, args.max_diff)
            if truth is None:
                return
            p, q = message.pose.pose.position, message.pose.pose.orientation
            try:
                estimate = pose_matrix([p.x, p.y, p.z], [q.x, q.y, q.z, q.w])
            except ValueError:
                return
            if not np.isfinite(estimate).all():
                return
            self.transform = estimate @ np.linalg.inv(truth)
            self.cursor = bisect_left(trajectory.times, stamp)
            self.get_logger().info(f"Fixed first-pose alignment to {args.lio_topic} at {stamp:.6f}")

        def tick(self):
            now = self.check_clock()
            if now <= 0:
                return
            if now > trajectory.times[-1] + 1 and not self.warned_time:
                self.get_logger().warning("/clock is beyond ground-truth coverage; check sequence and timestamps")
                self.warned_time = True
            if self.transform is None:
                return
            end = bisect_right(trajectory.times, now)
            if end <= self.cursor:
                self.publish_path()
                return
            for index in range(self.cursor, end):
                transform = self.transform @ trajectory.poses[index]
                pose = PoseStamped()
                ns = round(float(trajectory.times[index]) * 1e9)
                pose.header.stamp.sec, pose.header.stamp.nanosec = divmod(ns, 1_000_000_000)
                pose.header.frame_id = args.frame_id
                pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(float, transform[:3, 3])
                q = Rotation.from_matrix(transform[:3, :3]).as_quat()
                (pose.pose.orientation.x, pose.pose.orientation.y,
                 pose.pose.orientation.z, pose.pose.orientation.w) = map(float, q)
                self.path.poses.append(pose)
            self.cursor = end
            # On a forward seek, fill the path but publish only the latest odometry.
            pose = self.path.poses[-1]
            odom = Odometry()
            odom.header = pose.header
            odom.child_frame_id = "groundtruth_imu"
            odom.pose.pose = pose.pose
            self.odom_pub.publish(odom)
            self.path.header = pose.header
            self.path_dirty = True
            self.publish_path()
            if self.broadcaster:
                tf = TransformStamped()
                tf.header = pose.header
                tf.child_frame_id = odom.child_frame_id
                tf.transform.translation.x = pose.pose.position.x
                tf.transform.translation.y = pose.pose.position.y
                tf.transform.translation.z = pose.pose.position.z
                tf.transform.rotation = pose.pose.orientation
                self.broadcaster.sendTransform(tf)

        def publish_path(self):
            # Flush a final pending path even if /clock pauses immediately.
            now = time.monotonic()
            if self.path_dirty and (self.last_path_stamp is None or
                                   now - self.last_path_stamp >= 1 / args.path_rate):
                self.path_pub.publish(self.path)
                self.last_path_stamp = now
                self.path_dirty = False

    rclpy.init(args=sys.argv)
    node = None
    try:
        node = Publisher()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Record Super-LIO mapping data: poses, body-frame scans and LiDAR-frame scans.

Subscribes to /lio/odom and /lio/cloud_world_dense.  Each dense world scan is
paired with the IMU pose of the same stamp and saved twice: in the IMU/body
frame and in the LiDAR sensor frame.  Trajectories are written in TUM format.
"""
import argparse
import csv
import math
import signal
import sys
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2


def quat_to_rot(qx, qy, qz, qw):
    return Rotation.from_quat([qx, qy, qz, qw]).as_matrix()


def load_extrinsic(config_path):
    cfg = yaml.safe_load(Path(config_path).read_text())['/**']['ros__parameters']['lio']
    values = list(cfg['extrinsic']['lidar_imu'])
    t = np.asarray(values[:3], dtype=float)
    R = np.zeros((3, 3), dtype=float)
    for column in range(3):
        for row in range(3):
            R[row, column] = values[3 + 3 * column + row]
    T = np.eye(4, dtype=float)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def write_pcd(path, xyz, intensity):
    xyz = np.asarray(xyz, dtype=np.float64)
    intensity = np.asarray(intensity, dtype=np.float64)
    keep = np.isfinite(xyz).all(axis=1) & np.isfinite(intensity)
    xyz = xyz[keep].astype('<f4')
    intensity = intensity[keep].astype('<f4')
    n = len(xyz)
    header = (
        "VERSION 0.7\n"
        "FIELDS x y z intensity\n"
        "SIZE 4 4 4 4\n"
        "TYPE F F F F\n"
        "COUNT 1 1 1 1\n"
        f"WIDTH {n}\n"
        "HEIGHT 1\n"
        "VIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {n}\n"
        "DATA binary\n"
    ).encode()
    data = np.empty(n, dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('intensity', '<f4')])
    data['x'], data['y'], data['z'], data['intensity'] = xyz[:, 0], xyz[:, 1], xyz[:, 2], intensity
    with Path(path).open('wb') as stream:
        stream.write(header)
        stream.write(data.tobytes())
    return n


def cloud_xyz_intensity(message):
    fields = {field.name: field for field in message.fields}
    count = message.width * message.height
    raw = np.frombuffer(message.data, dtype=np.uint8)
    if count == 0 or message.point_step == 0:
        return np.empty((0, 3), dtype=float), np.empty((0,), dtype=float)
    raw = raw[:count * message.point_step].reshape(count, message.point_step)

    def field(name):
        info = fields[name]
        return np.ascontiguousarray(raw[:, info.offset:info.offset + 4]).view('<f4').reshape(-1).astype(float)

    xyz = np.column_stack([field('x'), field('y'), field('z')])
    intensity = field('intensity') if 'intensity' in fields else np.zeros(count, dtype=float)
    return xyz, intensity


class MappingRecorder(Node):
    def __init__(self, args, extrinsic):
        super().__init__('super_lio_mapping_recorder')
        self.args = args
        self.extrinsic = extrinsic
        self.output = Path(args.output)
        self.scan_dir_lidar = self.output / 'local_scans_lidar'
        self.scan_dir_body = self.output / 'local_scans_body'
        self.scan_dir_lidar.mkdir(parents=True, exist_ok=True)
        self.scan_dir_body.mkdir(parents=True, exist_ok=True)
        self.traj_imu = (self.output / 'trajectory_imu.tum').open('w')
        self.traj_lidar = (self.output / 'trajectory_lidar.tum').open('w')
        self.index_file = (self.output / 'scan_index.csv').open('w', newline='')
        self.index_writer = csv.writer(self.index_file)
        self.index_writer.writerow(['index', 'timestamp_ns', 'timestamp_s',
                                    'lidar_scan', 'body_scan', 'points'])
        self.poses = {}
        self.pending = {}
        self.scan_count = 0
        self.pose_count = 0
        self.point_count = 0
        self.first_stamp = None
        self.last_stamp = None
        qos = QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Odometry, args.odom_topic, self.on_odom, qos)
        self.create_subscription(PointCloud2, args.cloud_topic, self.on_cloud, qos)

    def stamp_ns(self, stamp):
        return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)

    def on_odom(self, message):
        p, q = message.pose.pose.position, message.pose.pose.orientation
        R = quat_to_rot(q.x, q.y, q.z, q.w)
        T_W_I = np.eye(4)
        T_W_I[:3, :3] = R
        T_W_I[:3, 3] = [p.x, p.y, p.z]
        T_W_L = T_W_I @ self.extrinsic
        stamp_ns = self.stamp_ns(message.header.stamp)
        stamp = stamp_ns / 1e9
        self.poses[stamp_ns] = T_W_I
        self.pose_count += 1
        if self.first_stamp is None:
            self.first_stamp = stamp
        self.last_stamp = stamp
        q_imu = Rotation.from_matrix(T_W_I[:3, :3]).as_quat()
        q_lidar = Rotation.from_matrix(T_W_L[:3, :3]).as_quat()
        self.traj_imu.write(f"{stamp:.9f} {T_W_I[0,3]:.9f} {T_W_I[1,3]:.9f} {T_W_I[2,3]:.9f} "
                            f"{q_imu[0]:.9f} {q_imu[1]:.9f} {q_imu[2]:.9f} {q_imu[3]:.9f}\n")
        self.traj_lidar.write(f"{stamp:.9f} {T_W_L[0,3]:.9f} {T_W_L[1,3]:.9f} {T_W_L[2,3]:.9f} "
                              f"{q_lidar[0]:.9f} {q_lidar[1]:.9f} {q_lidar[2]:.9f} {q_lidar[3]:.9f}\n")
        if self.pose_count % 100 == 0:
            self.traj_imu.flush()
            self.traj_lidar.flush()
        pending = self.pending.pop(stamp_ns, None)
        if pending is not None:
            self.save_scan(stamp_ns, pending, T_W_I)

    def on_cloud(self, message):
        stamp_ns = self.stamp_ns(message.header.stamp)
        pose = self.poses.get(stamp_ns)
        if pose is None:
            self.pending[stamp_ns] = message
            # Drop stale pending clouds if odometry is missing.
            if len(self.pending) > 20:
                self.pending.pop(min(self.pending))
            return
        self.save_scan(stamp_ns, message, pose)

    def save_scan(self, stamp_ns, message, T_W_I):
        xyz_world, intensity = cloud_xyz_intensity(message)
        if len(xyz_world) == 0:
            return
        T_W_L = T_W_I @ self.extrinsic
        world_to_imu = np.linalg.inv(T_W_I)
        world_to_lidar = np.linalg.inv(T_W_L)
        xyz_body = xyz_world @ world_to_imu[:3, :3].T + world_to_imu[:3, 3]
        xyz_lidar = xyz_world @ world_to_lidar[:3, :3].T + world_to_lidar[:3, 3]
        index = self.scan_count
        lidar_name = f'{index:06d}.pcd'
        body_name = f'{index:06d}.pcd'
        n = write_pcd(self.scan_dir_lidar / lidar_name, xyz_lidar, intensity)
        write_pcd(self.scan_dir_body / body_name, xyz_body, intensity)
        self.index_writer.writerow([index, stamp_ns, f'{stamp_ns / 1e9:.9f}',
                                    f'local_scans_lidar/{lidar_name}',
                                    f'local_scans_body/{body_name}', n])
        if index % 100 == 0:
            self.index_file.flush()
        self.scan_count += 1
        self.point_count += n

    def close(self):
        self.traj_imu.flush()
        self.traj_lidar.flush()
        self.index_file.flush()
        metadata = {
            'source_bag': str(self.args.bag),
            'config': str(self.args.config),
            'odom_topic': self.args.odom_topic,
            'cloud_topic': self.args.cloud_topic,
            'output': str(self.output),
            'world_frame': 'world',
            'body_frame': 'imu',
            'lidar_frame': 'livox',
            'T_world_from_imu': 'trajectory_imu.tum',
            'T_world_from_lidar': 'trajectory_lidar.tum',
            'T_imu_from_lidar': self.extrinsic.tolist(),
            'pose_count': self.pose_count,
            'scan_count': self.scan_count,
            'point_count': self.point_count,
            'first_stamp_s': self.first_stamp,
            'last_stamp_s': self.last_stamp,
            'unmatched_pending_clouds': len(self.pending),
            'local_scan_dir_lidar': 'local_scans_lidar',
            'local_scan_dir_body': 'local_scans_body',
        }
        (self.output / 'metadata.yaml').write_text(yaml.safe_dump(metadata, sort_keys=False))
        self.traj_imu.close()
        self.traj_lidar.close()
        self.index_file.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--bag', default='')
    parser.add_argument('--odom-topic', default='/lio/odom')
    parser.add_argument('--cloud-topic', default='/lio/cloud_world_dense')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    extrinsic = load_extrinsic(args.config)
    rclpy.init()
    node = MappingRecorder(args, extrinsic)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()

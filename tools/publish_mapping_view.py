#!/usr/bin/env python3
"""Publish saved mapping data for RViz: global map, trajectory and one local scan."""
import argparse
from pathlib import Path

import numpy as np
import yaml

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from nav_msgs.msg import Path as RosPath
from geometry_msgs.msg import PoseStamped
from tf2_ros import StaticTransformBroadcaster
from geometry_msgs.msg import TransformStamped


def read_pcd(path):
    header = {}
    with Path(path).open('rb') as stream:
        while True:
            line = stream.readline()
            if not line:
                raise RuntimeError('PCD header ended before DATA')
            text = line.decode('ascii', errors='replace').strip()
            if text.startswith('#'):
                continue
            key, *values = text.split()
            header[key] = values
            if key == 'DATA':
                break
        data = stream.read()
    fields = header['FIELDS']
    if header['DATA'] != ['binary'] or header['SIZE'] != ['4'] * len(fields) or header['TYPE'] != ['F'] * len(fields):
        raise RuntimeError('only contiguous float32 binary PCD is supported')
    points = int(header['POINTS'][0])
    arr = np.frombuffer(data, dtype='<f4')
    arr = arr[:points * len(fields)].reshape(points, len(fields))
    return arr


def cloud_message(xyz, frame_id, stamp):
    xyz = np.ascontiguousarray(xyz[:, :3], dtype='<f4')
    message = PointCloud2()
    message.header.frame_id = frame_id
    message.header.stamp = stamp
    message.height = 1
    message.width = len(xyz)
    message.fields = [
        PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
    ]
    message.point_step = 12
    message.row_step = 12 * len(xyz)
    message.is_dense = True
    message.data = xyz.tobytes()
    return message


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map', type=Path, required=True)
    parser.add_argument('--trajectory', type=Path, required=True)
    parser.add_argument('--local-scan', type=Path, required=True)
    parser.add_argument('--imu-trajectory', type=Path, required=True)
    parser.add_argument('--frame', default='world')
    args = parser.parse_args()

    rclpy.init()
    node = Node('narrowwide_mapping_view')
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
    map_pub = node.create_publisher(PointCloud2, '/mapping/global_map', qos)
    path_pub = node.create_publisher(RosPath, '/mapping/trajectory', qos)
    scan_pub = node.create_publisher(PointCloud2, '/mapping/local_scan', qos)
    tf_pub = StaticTransformBroadcaster(node)

    stamp = node.get_clock().now().to_msg()
    map_points = read_pcd(args.map)
    map_pub.publish(cloud_message(map_points, args.frame, stamp))
    node.get_logger().info(f'published global map: {len(map_points)} points')

    poses = np.loadtxt(args.trajectory)
    path = RosPath()
    path.header.frame_id = args.frame
    path.header.stamp = stamp
    for row in poses:
        pose = PoseStamped()
        pose.header.frame_id = args.frame
        pose.header.stamp.sec = int(row[0])
        pose.header.stamp.nanosec = int(round((row[0] - int(row[0])) * 1e9))
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(float, row[1:4])
        pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z, pose.pose.orientation.w = map(float, row[4:8])
        path.poses.append(pose)
    path_pub.publish(path)
    node.get_logger().info(f'published trajectory: {len(poses)} poses')

    imu_poses = np.loadtxt(args.imu_trajectory)
    scan_points = read_pcd(args.local_scan)
    scan_pub.publish(cloud_message(scan_points, 'imu', stamp))
    # Use the trajectory pose of the selected local scan (same row index in this run).
    index = int(args.local_scan.stem)
    index = min(index, len(imu_poses) - 1)
    row = imu_poses[index]
    transform = TransformStamped()
    transform.header.stamp = stamp
    transform.header.frame_id = args.frame
    transform.child_frame_id = 'imu'
    transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z = map(float, row[1:4])
    transform.transform.rotation.x, transform.transform.rotation.y, transform.transform.rotation.z, transform.transform.rotation.w = map(float, row[4:8])
    tf_pub.sendTransform(transform)
    node.get_logger().info(f'published local scan {args.local_scan.name} in imu frame at world pose')

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

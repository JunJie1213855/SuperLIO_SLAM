#!/usr/bin/env python3
"""Replay a read-only SQLite ROS 2 bag and measure one LIO PID.

CPU percentages use 100% per logical core. System per-core percentages include
the replay driver and other processes. Run in a sourced ROS environment.
"""

import argparse
import csv
import json
import math
import os
from pathlib import Path
import re
import signal
import sqlite3
import subprocess
import sys
import time

import yaml


def process_sample(pid):
    fields = Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()
    clock = os.sysconf("SC_CLK_TCK")
    status = {}
    for line in Path(f"/proc/{pid}/status").read_text().splitlines():
        if line.startswith(("VmRSS:", "VmHWM:", "Threads:")):
            name, value, *_ = line.split()
            status[name.rstrip(":")] = int(value)
    return {
        "cpu_seconds": (int(fields[11]) + int(fields[12])) / clock,
        "rss_mib": status.get("VmRSS", 0) / 1024,
        "peak_rss_mib": status.get("VmHWM", 0) / 1024,
        "threads": status.get("Threads", 0),
    }


def system_sample():
    cpus = {}
    for line in Path("/proc/stat").read_text().splitlines():
        name, *values = line.split()
        if name.startswith("cpu") and name[3:].isdigit():
            ticks = list(map(int, values[:8]))
            cpus[name] = (sum(ticks), ticks[3] + ticks[4])
    return cpus


def timer_summary(log):
    summaries = {}
    for line in log.splitlines():
        mean = re.search(r"> \[ (.+?) \] average time usage: ([\d.eE+-]+) ms , called times: (\d+)", line)
        quantiles = re.search(r"> \[ (.+?) \] median: ([\d.eE+-]+) ms, p95: ([\d.eE+-]+) ms, max: ([\d.eE+-]+) ms", line)
        if mean:
            summaries.setdefault(mean[1].strip("[]"), {}).update(mean_ms=float(mean[2]), frames=int(mean[3]))
        if quantiles:
            summaries.setdefault(quantiles[1].strip("[]"), {}).update(
                median_ms=float(quantiles[2]), p95_ms=float(quantiles[3]), max_ms=float(quantiles[4]))
    return summaries


def flatten_parameters(parameters, prefix=""):
    """ROS accepts both nested YAML mappings and dotted parameter names."""
    result = {}
    for name, value in parameters.items():
        key = prefix + str(name)
        if isinstance(value, dict):
            result.update(flatten_parameters(value, key + "."))
        else:
            result[key] = value
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--executable", type=Path, required=True)
    parser.add_argument("--bag", type=Path, required=True)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--rate", type=float, default=1.0)
    parser.add_argument("--duration", type=float, default=0, help="Bag seconds; zero replays the complete bag")
    parser.add_argument("--domain-id", type=int, default=121)
    parser.add_argument("--sample-period", type=float, default=0.25)
    parser.add_argument("--node-log-level", default="info")
    parser.add_argument("--preload", action="store_true",
                        help="Load selected serialized messages before starting the measured node")
    args = parser.parse_args()
    if args.rate <= 0 or args.duration < 0 or args.sample_period <= 0:
        parser.error("rate/sample-period must be positive; duration must be nonnegative")
    args.executable = args.executable.resolve(strict=True)
    args.bag = args.bag.resolve(strict=True)
    args.config = args.config.resolve(strict=True)
    args.output.mkdir(parents=True, exist_ok=True)
    config = flatten_parameters(yaml.safe_load(args.config.read_text())["/**"]["ros__parameters"])
    lidar_topic = "/" + config["lio.ros.lidar_topic"].lstrip("/")
    imu_topic = "/" + config["lio.ros.imu_topic"].lstrip("/")
    metadata = yaml.safe_load((args.bag / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    files = metadata["relative_file_paths"]
    if len(files) != 1 or not files[0].endswith(".db3"):
        parser.error("this runner expects one SQLite .db3 file per bag")
    database = (args.bag / files[0]).resolve(strict=True)
    connection = sqlite3.connect(database.as_uri() + "?mode=ro", uri=True)
    topics = {name: (identifier, kind) for identifier, name, kind in connection.execute("select id,name,type from topics")}
    selected = [topics[imu_topic][0], topics[lidar_topic][0]]
    first, last = connection.execute("select min(timestamp),max(timestamp) from messages where topic_id in (?,?)", selected).fetchone()
    if args.duration:
        last = min(last, first + int(args.duration * 1e9))
    expected = dict(connection.execute(
        "select topic_id,count(*) from messages where topic_id in (?,?) and timestamp<=? group by topic_id",
        [*selected, last]))
    preloaded = None
    preload_bytes = 0
    if args.preload:
        preload_bytes = connection.execute(
            "select sum(length(data)) from messages where topic_id in (?,?) and timestamp<=?",
            [*selected, last]).fetchone()[0]
        available = next(int(line.split()[1]) * 1024 for line in Path("/proc/meminfo").read_text().splitlines()
                         if line.startswith("MemAvailable:"))
        if preload_bytes * 1.3 + 1024**3 > available:
            raise RuntimeError("Insufficient available RAM to preload this bag without memory pressure")
        print(f"Preloading {preload_bytes / 1024**3:.2f} GiB of selected CDR messages before measurement", flush=True)
        preloaded = list(connection.execute(
            "select topic_id,timestamp,data from messages where topic_id in (?,?) and timestamp<=? order by timestamp,id",
            [*selected, last]))
        print(f"Preload ready: {len(preloaded)} messages", flush=True)

    os.environ["ROS_DOMAIN_ID"] = str(args.domain_id)
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    generated = args.executable.parent / "rosidl_generator_py"
    if generated.exists():
        sys.path.insert(0, str(generated))
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rosidl_runtime_py.utilities import get_message
    from nav_msgs.msg import Odometry
    from super_lio_slam.msg import ObservationCount

    lidar_type = get_message(topics[lidar_topic][1])
    imu_type = get_message(topics[imu_topic][1])
    rclpy.init()
    node = rclpy.create_node("superlio_resource_benchmark")
    print(f"Benchmark domain={node.context.get_domain_id()}, RMW={os.environ.get('RMW_IMPLEMENTATION', 'default')}", flush=True)
    sensor_qos = QoSProfile(depth=2000, reliability=ReliabilityPolicy.BEST_EFFORT)
    output_qos = QoSProfile(depth=5000, reliability=ReliabilityPolicy.RELIABLE)
    imu_pub = node.create_publisher(imu_type, imu_topic, sensor_qos)
    lidar_qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)
    lidar_pub = node.create_publisher(lidar_type, lidar_topic, lidar_qos)
    poses = []
    observations = []

    def on_pose(message):
        p, q, v = message.pose.pose.position, message.pose.pose.orientation, message.twist.twist.linear
        stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        poses.append([stamp, p.x, p.y, p.z, q.x, q.y, q.z, q.w, v.x, v.y, v.z])

    def on_observation(message):
        stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        weakest = message.min_eigenvalue if math.isfinite(message.min_eigenvalue) else None
        observations.append([stamp, message.scan_id, message.iteration,
                             message.input_points, message.observation_count, weakest])

    subscriptions = [node.create_subscription(Odometry, "/lio/odom", on_pose, output_qos),
                     node.create_subscription(ObservationCount, "/lio/observation/count", on_observation, output_qos)]
    environment = os.environ.copy()
    environment["LD_LIBRARY_PATH"] = str(args.executable.parent) + ":" + environment.get("LD_LIBRARY_PATH", "")
    command = [str(args.executable), "--ros-args", "--params-file", str(args.config),
               "-p", "lio.ros.reliable_lidar:=true", "-p", "lio.eva.timer:=true", "-p", "lio.map.save_map:=false", "-p", "use_sim_time:=false",
               "--log-level", args.node_log_level]
    log_path = args.output / "node.log"
    resources = []
    process = None
    with log_path.open("w") as logfile:
        try:
            process = subprocess.Popen(command, stdout=logfile, stderr=subprocess.STDOUT, env=environment)
            discovery_deadline = time.monotonic() + 15
            while not imu_pub.get_subscription_count() or not lidar_pub.get_subscription_count():
                if process.poll() is not None:
                    raise RuntimeError(f"LIO exited during startup; see {log_path}")
                if time.monotonic() > discovery_deadline:
                    raise RuntimeError("LIO sensor subscriptions were not discovered")
                rclpy.spin_once(node, timeout_sec=0.02)
            cpu_count = len(os.sched_getaffinity(process.pid))
            print(f"Discovered subscriptions: IMU={imu_pub.get_subscription_count()}, LiDAR={lidar_pub.get_subscription_count()}", flush=True)
            initial = process_sample(process.pid)
            previous = initial
            system_previous = system_sample()
            started = previous_time = time.monotonic()
            sample_due = started + args.sample_period

            def sample(force=False):
                nonlocal previous, previous_time, sample_due, system_previous
                now = time.monotonic()
                if not force and now < sample_due:
                    return
                current = process_sample(process.pid)
                system_current = system_sample()
                elapsed = now - previous_time
                if elapsed < args.sample_period / 2:
                    return
                if elapsed > 0:
                    row = {"wall_s": now - started, "cpu_percent":
                           (current["cpu_seconds"] - previous["cpu_seconds"]) / elapsed * 100,
                           "rss_mib": current["rss_mib"], "peak_rss_mib": current["peak_rss_mib"],
                           "threads": current["threads"]}
                    for core, (total, idle) in system_current.items():
                        prior_total, prior_idle = system_previous[core]
                        row[f"system_{core}_percent"] = 100 * (1 - (idle - prior_idle) / (total - prior_total)) if total > prior_total else 0
                    resources.append(row)
                previous, previous_time = current, now
                system_previous = system_current
                sample_due = now + args.sample_period

            sent = {identifier: 0 for identifier in selected}
            messages = iter(preloaded) if preloaded is not None else connection.execute(
                "select topic_id,timestamp,data from messages where topic_id in (?,?) and timestamp<=? order by timestamp,id",
                [*selected, last])
            next_progress = 30.0
            for topic_id, timestamp, data in messages:
                due = started + (timestamp - first) / 1e9 / args.rate
                while time.monotonic() < due:
                    rclpy.spin_once(node, timeout_sec=min(0.005, max(0, due - time.monotonic())))
                    sample()
                if topic_id == selected[0]:
                    imu_pub.publish(data)
                else:
                    # Preserve CDR bytes and avoid constructing thousands of Python
                    # Livox point objects. rclpy publishes bytes as serialized messages.
                    lidar_pub.publish(data)
                sent[topic_id] += 1
                rclpy.spin_once(node, timeout_sec=0)
                sample()
                if process.poll() is not None:
                    raise RuntimeError(f"LIO exited during replay; see {log_path}")
                sensor_elapsed = (timestamp - first) / 1e9
                if sensor_elapsed >= next_progress:
                    print(f"{args.bag.name}: {sensor_elapsed:.0f}s/{(last-first)/1e9:.1f}s, "
                          f"clouds={sent[selected[1]]}, poses={len(poses)}", flush=True)
                    next_progress += 30
            drain_until = time.monotonic() + 1
            while time.monotonic() < drain_until:
                rclpy.spin_once(node, timeout_sec=0.01)
                sample()
            sample(force=True)
            elapsed = time.monotonic() - started
            final = process_sample(process.pid)
            cpu_percent = (final["cpu_seconds"] - initial["cpu_seconds"]) / elapsed * 100
            process.send_signal(signal.SIGINT)
            process.wait(timeout=15)
        finally:
            if process is not None and process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
            node.destroy_node()
            rclpy.shutdown()
            connection.close()
    log = log_path.read_text()
    frame_counts = re.search(r"LIO frames: synchronized=(\d+) observations=(\d+)", log)
    actual_rate = ((last - first) / 1e9) / max(elapsed - 1.0, 1e-9)
    target_rate_met = abs(actual_rate / args.rate - 1.0) <= 0.03
    scan_coverage_met = frame_counts is None or int(frame_counts[1]) >= sent[selected[1]] - 2
    result = {
        "bag": str(args.bag), "config": str(args.config), "executable": str(args.executable),
        "rate": args.rate, "bag_duration_s": (last - first) / 1e9, "wall_s": elapsed,
        "actual_replay_rate": actual_rate,
        "target_rate_met": target_rate_met,
        "scan_coverage_met": scan_coverage_met,
        "serialized_replay": True,
        "preloaded_replay": args.preload,
        "preload_bytes": preload_bytes,
        "logical_cpus": cpu_count, "rmw": os.environ.get("RMW_IMPLEMENTATION", "default"),
        "sent_imu": sent[selected[0]], "sent_lidar": sent[selected[1]],
        "all_inputs_published": sent == expected, "odometry_messages": len(poses),
        "synchronized_frames": int(frame_counts[1]) if frame_counts else None,
        "observation_scans": int(frame_counts[2]) if frame_counts else None,
        "cpu_mean_percent_one_core": cpu_percent,
        "cpu_peak_percent_one_core": max(row["cpu_percent"] for row in resources),
        "equivalent_cores_mean": cpu_percent / 100,
        "cpu_mean_percent_machine": cpu_percent / cpu_count,
        "rss_mean_mib": sum(row["rss_mib"] for row in resources) / len(resources),
        "rss_peak_mib": final["peak_rss_mib"],
        "max_threads": max(row["threads"] for row in resources),
        "timer": timer_summary(log), "returncode": process.returncode,
        "valid": bool(poses and sent == expected and process.returncode == 0
                      and target_rate_met and scan_coverage_met),
        "config_parameters": config,
    }
    (args.output / "summary.json").write_text(json.dumps(result, indent=2, ensure_ascii=False))
    (args.output / "trajectory.json").write_text(json.dumps(poses))
    (args.output / "observations.json").write_text(json.dumps(observations))
    with (args.output / "resources.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(resources[0]))
        writer.writeheader()
        writer.writerows(resources)
    print(json.dumps({key: value for key, value in result.items() if key != "config_parameters"}, indent=2), flush=True)
    if not result["valid"]:
        raise RuntimeError("Replay failed trajectory, scan coverage or target-rate validation; see summary.json")


if __name__ == "__main__":
    main()

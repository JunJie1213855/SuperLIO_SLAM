#!/usr/bin/python3
"""Plot the number of point-to-plane observations used by each SuperLIO increment."""

import argparse
from collections import deque
import threading


class CountHistory:
    """Bounded samples shared by the ROS executor and the GUI thread."""

    def __init__(self, capacity):
        self.samples = deque(maxlen=capacity)
        self.lock = threading.Lock()
        self.index = 0
        self.latest = None

    def append(self, msg):
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        with self.lock:
            if self.latest is not None:
                last_stamp, last_scan, _ = self.latest
                if stamp_ns < last_stamp or msg.scan_id < last_scan:
                    self.samples.clear()
                    self.index = 0
            self.index += 1
            self.samples.append((self.index, msg.observation_count, msg.input_points))
            self.latest = (stamp_ns, msg.scan_id, msg.iteration)

    def snapshot(self):
        with self.lock:
            return list(self.samples), self.latest


class ObservationPlot:
    def __init__(self, plt, history, topic):
        self.history = history
        self.figure, self.axes = plt.subplots(figsize=(11, 5))
        self.figure.canvas.manager.set_window_title("SuperLIO observation count")
        self.used, = self.axes.plot([], [], color="tab:blue", marker=".", markersize=3,
                                    label="Used point-to-plane observations")
        self.input, = self.axes.plot([], [], color="tab:gray", linestyle="--", alpha=0.7,
                                     label="Input downsampled points")
        self.axes.set_xlabel("Increment index (received; resets on time/scan rollback)")
        self.axes.set_ylabel("Count")
        self.axes.set_title(f"Waiting for {topic}")
        self.axes.grid(True, alpha=0.3)
        self.axes.legend(loc="upper left")
        self.figure.tight_layout()

    def refresh(self):
        samples, latest = self.history.snapshot()
        if not samples:
            return
        indices, used, inputs = zip(*samples)
        self.used.set_data(indices, used)
        self.input.set_data(indices, inputs)
        self.axes.set_xlim(max(0, indices[0] - 1), indices[-1] + 1)
        self.axes.set_ylim(0, max(1, max(inputs), max(used)) * 1.15)
        stamp_ns, scan_id, iteration = latest
        self.axes.set_title(
            f"Scan {scan_id} | Iteration {iteration} | "
            f"Used {used[-1]} / Input {inputs[-1]} | "
            f"Scan time {stamp_ns / 1e9:.6f} s")
        self.figure.canvas.draw_idle()


def positive_int(value):
    result = int(value)
    if result <= 0:
        raise argparse.ArgumentTypeError("must be a positive integer")
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--topic", default="/lio/observation/count",
                        help="ObservationCount topic (default: %(default)s)")
    parser.add_argument("--history", type=positive_int, default=2000,
                        help="maximum increments retained (default: %(default)s)")
    parser.add_argument("--refresh-ms", type=positive_int, default=100,
                        help="GUI refresh interval in milliseconds (default: %(default)s)")
    # Keep ROS arguments out of argparse while retaining remaps, domain setup and sim time.
    from rclpy.utilities import remove_ros_args
    import sys
    arguments = sys.argv if argv is None else [sys.argv[0], *argv]
    args = parser.parse_args(remove_ros_args(args=arguments)[1:])

    import matplotlib
    import matplotlib.pyplot as plt
    try:
        from matplotlib.backends.registry import backend_registry, BackendFilter
        interactive_backends = backend_registry.list_builtin(BackendFilter.INTERACTIVE)
    except ImportError:  # Ubuntu 22.04's matplotlib predates the backend registry.
        from matplotlib import rcsetup
        interactive_backends = rcsetup.interactive_bk
    if matplotlib.get_backend().lower() not in {b.lower() for b in interactive_backends}:
        parser.error("An interactive matplotlib backend/display is required (for example TkAgg or QtAgg).")

    import rclpy
    from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from super_lio_slam.msg import ObservationCount

    rclpy.init(args=arguments)
    node = rclpy.create_node("superlio_observation_count_plot")
    history = CountHistory(args.history)
    qos = QoSProfile(depth=1000, reliability=ReliabilityPolicy.BEST_EFFORT)
    subscription = node.create_subscription(ObservationCount, args.topic, history.append, qos)
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def spin():
        try:
            executor.spin()
        except (ExternalShutdownException, KeyboardInterrupt):
            pass

    worker = threading.Thread(target=spin, name="observation-count-ros", daemon=True)
    timer = None
    try:
        plot = ObservationPlot(plt, history, args.topic)

        def refresh():
            if not rclpy.ok():
                plt.close(plot.figure)
                return False
            plot.refresh()
            return True

        # GUI refresh can be slower than ROS reception; every received increment is buffered.
        timer = plot.figure.canvas.new_timer(interval=args.refresh_ms)
        timer.add_callback(refresh)
        timer.start()
        worker.start()
        node.get_logger().info(f"Plotting {args.topic}; retaining {args.history} increments")
        plt.show()
    except KeyboardInterrupt:
        pass
    finally:
        if timer is not None:
            timer.stop()
        executor.shutdown()
        if worker.is_alive():
            worker.join(timeout=2)
        node.destroy_subscription(subscription)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        plt.close("all")


if __name__ == "__main__":
    main()

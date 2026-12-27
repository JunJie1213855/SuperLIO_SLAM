"""Headless checks for count buffering and matplotlib drawing, without ROS."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace
import unittest

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

script = Path(__file__).resolve().parents[1] / "scripts" / "plot_observation_count.py"
spec = importlib.util.spec_from_file_location("count_plot", script)
plotter = importlib.util.module_from_spec(spec)
spec.loader.exec_module(plotter)


def message(scan, iteration, count, stamp=100):
    return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=stamp, nanosec=0)),
                           scan_id=scan, iteration=iteration, observation_count=count, input_points=1000)


class CountPlotTest(unittest.TestCase):
    def test_each_iteration_is_retained_and_history_is_bounded(self):
        history = plotter.CountHistory(3)
        for i in range(1, 6):
            history.append(message(7, i, 100 + i))
        samples, latest = history.snapshot()
        self.assertEqual(samples, [(3, 103, 1000), (4, 104, 1000), (5, 105, 1000)])
        self.assertEqual(latest, (100_000_000_000, 7, 5))

    def test_clock_rollback_and_frontend_restart_clear_old_history(self):
        history = plotter.CountHistory(10)
        history.append(message(7, 1, 10))
        history.append(message(1, 1, 0))
        self.assertEqual(history.snapshot()[0], [(1, 0, 1000)])
        history.append(message(2, 1, 11, stamp=90))
        self.assertEqual(history.snapshot()[0], [(1, 11, 1000)])

    def test_real_curve_contains_zero_counts_and_all_same_stamp_iterations(self):
        history = plotter.CountHistory(10)
        plot = plotter.ObservationPlot(plt, history, "/lio/observation/count")
        plot.refresh()
        history.append(message(7, 1, 0))
        history.append(message(7, 2, 600))
        plot.refresh()
        plot.figure.canvas.draw()
        self.assertEqual(list(plot.used.get_xdata()), [1, 2])
        self.assertEqual(list(plot.used.get_ydata()), [0, 600])
        self.assertIn("Iteration 2", plot.axes.get_title())
        self.assertEqual(plot.axes.get_ylim()[0], 0)
        plt.close(plot.figure)


if __name__ == "__main__":
    unittest.main()

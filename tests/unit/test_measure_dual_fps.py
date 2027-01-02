"""Offline tests for UVC timing, shutter attribution and DSI counter accounting."""
import csv
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
import measure_dual_fps as bench


class DualFpsTest(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.rx = Path(folder.name) / "run_rx.csv"
        with self.rx.open("w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["time_s"])
            # Two half-second pauses. Only the first overlaps a calibration.
            writer.writerows([i / 60] for i in range(481) if not (150 <= i < 180 or 390 <= i < 420))

    def status(self, samples):
        with self.rx.with_name("run_status.csv").open("w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["time_s", "shutter_calibrating", *bench.COUNTERS, *bench.MODE])
            for t, calibrating, submitted, dropped in samples:
                writer.writerow([t, calibrating, submitted, dropped, dropped, 0, *bench.MODE.values()])

    def test_shutter_and_rejected_frame(self):
        self.status([(0, False, 100, 5), (2, False, 220, 5), (2.75, True, 250, 5),
                     (4, False, 310, 5), (6, False, 430, 5), (8, False, 519, 6)])
        result = bench.summarize(self.rx)
        self.assertEqual([g["ffc_confirmed"] for g in result["long_gaps"]], [True, False])
        self.assertEqual(result["uvc_fps"], 52.5)
        self.assertEqual(result["windows_2s_excluding_confirmed_ffc"], 3)
        self.assertEqual(result["windows_below_55_fps"], 1)
        self.assertEqual(result["min_2s_fps"], 45)
        self.assertEqual(result["dsi_submitted_per_s"], 419 / 8)
        self.assertEqual(result["dsi_submitted_per_s_excluding_observed_ffc"], round(329 / 6, 3))
        self.assertEqual(result["dsi_overruns"], 1)

    def test_sparse_samples_do_not_assume_calibration(self):
        self.status([(0, False, 100, 5), (8, False, 519, 6)])
        result = bench.summarize(self.rx)
        self.assertEqual(result["uvc_fps_excluding_confirmed_ffc"], result["uvc_fps"])
        self.assertEqual(result["windows_below_55_fps"], 2)

    def test_counter_reset(self):
        self.status([(0, False, 100, 0), (4, False, 0, 0), (8, False, 120, 1)])
        with self.assertRaisesRegex(ValueError, "reset"):
            bench.summarize(self.rx)


if __name__ == "__main__":
    unittest.main()

import unittest

from tewa.tracking import AxisKalmanFilter, MAX_COAST_SEC, TrackerManager


class TestTracking(unittest.TestCase):
    def test_kalman_converges_on_constant_velocity(self) -> None:
        kf = AxisKalmanFilter(p0=0.0, r_var=100.0, q_accel=4.0)
        for step in range(1, 25):
            pos, vel = kf.update(z_meas=step * 10.0, dt=0.1, r_var=100.0)
        self.assertAlmostEqual(pos, 240.0, delta=2.0)
        self.assertAlmostEqual(vel, 100.0, delta=5.0)

    def test_tracker_manager_isolates_radars_and_resets_on_reregister(self) -> None:
        tm = TrackerManager()
        tm.process_message({"event": "radar", "radar_id": 1, "x": 0.0, "y": 0.0, "z": 10.0, "active": 1}, 10.0)
        tm.process_message({"event": "radar", "radar_id": 2, "x": 500.0, "y": 0.0, "z": 10.0, "active": 1}, 10.0)

        tm.process_message({"event": "detection", "radar_id": 1, "target_id": 101, "x": 1000.0, "y": 0.0, "z": 100.0, "vr": -50.0, "ts": 1000}, 10.0)
        tm.process_message({"event": "detection", "radar_id": 2, "target_id": 101, "x": 2000.0, "y": 0.0, "z": 100.0, "vr": -50.0, "ts": 1000}, 10.0)

        radars, targets = tm.snapshot(10.0)
        self.assertEqual(len(radars), 2)
        self.assertIn((1, 101), targets)
        self.assertIn((2, 101), targets)

        # Ponowna rejestracja radaru 1 usuwa stare ślady radaru 1, nie ruszając radaru 2
        removed = tm.process_message({"event": "radar", "radar_id": 1, "x": 0.0, "y": 0.0, "z": 10.0, "active": 1}, 11.0)
        self.assertEqual(removed, [(1, 101)])
        _, targets_after = tm.snapshot(11.0)
        self.assertNotIn((1, 101), targets_after)
        self.assertIn((2, 101), targets_after)

    def test_ignores_out_of_order_timestamps_and_caps_coasting(self) -> None:
        tm = TrackerManager()
        tm.process_message({"event": "detection", "radar_id": 1, "target_id": 101, "x": 100.0, "y": 0.0, "z": 0.0, "vr": 10.0, "ts": 2000}, 1.0)
        tm.process_message({"event": "detection", "radar_id": 1, "target_id": 101, "x": 110.0, "y": 0.0, "z": 0.0, "vr": 10.0, "ts": 2100}, 1.1)
        # Spóźniony pakiet z mniejszym ts powinien zostać zignorowany
        tm.process_message({"event": "detection", "radar_id": 1, "target_id": 101, "x": 50.0, "y": 0.0, "z": 0.0, "vr": 10.0, "ts": 1900}, 1.2)

        _, snap = tm.snapshot(1.1)
        self.assertEqual(snap[(1, 101)]["samples"], 2)

        # Ekstrapolacja ograniczona do MAX_COAST_SEC
        _, snap_coast = tm.snapshot(1.1 + MAX_COAST_SEC)
        _, snap_far = tm.snapshot(100.0)
        self.assertAlmostEqual(snap_coast[(1, 101)]["x"], snap_far[(1, 101)]["x"], places=6)

    def test_clear_trails(self) -> None:
        tm = TrackerManager()
        tm.process_message({"event": "detection", "radar_id": 1, "target_id": 101, "x": 100.0, "y": 0.0, "z": 0.0, "vr": 0.0, "ts": 1000}, 1.0)
        tm.process_message({"event": "detection", "radar_id": 1, "target_id": 101, "x": 110.0, "y": 0.0, "z": 0.0, "vr": 0.0, "ts": 1100}, 1.1)
        tm.clear_trails()
        _, snap = tm.snapshot(1.1)
        self.assertEqual(len(snap[(1, 101)]["trail"]), 0)


if __name__ == "__main__":
    unittest.main()

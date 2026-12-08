import math
import unittest

from tewa.threat_assessment import (
    CurvilinearThreatModel,
    CurvilinearTrajectoryPredictor,
    LinearThreatModel,
    ObjectState,
    TrajectoryPoint,
    _fit_natural_cubic_spline,
    normalize_threat_scores,
)


class TestThreatAssessment(unittest.TestCase):
    def setUp(self) -> None:
        self.model = LinearThreatModel()

    def test_stationary_da_approaching_with_offset(self) -> None:
        # DA w (0, 0), cel w (1000, 1000) leci z prędkością (-100, 0) m/s
        # CPA powinno być w (0, 1000), d_CPA = 1000 m, DCPA = 1000 m, TCPA = 10 s,
        # CPAIUOT = 10 s, TBH = 20 s.
        da = ObjectState(position=(0.0, 0.0), velocity=(0.0, 0.0))
        target = ObjectState(position=(1000.0, 1000.0), velocity=(-100.0, 0.0))

        res = self.model.evaluate(da, target, c_max=2000.0, tbh_max=40.0)
        m = res.metrics
        s = res.scores

        self.assertEqual(m.variant, "stationary_da")
        self.assertAlmostEqual(m.cpa[0], 0.0, places=6)
        self.assertAlmostEqual(m.cpa[1], 1000.0, places=6)
        self.assertAlmostEqual(m.d_cpa, 1000.0, places=6)
        self.assertAlmostEqual(m.dcpa, 1000.0, places=6)
        self.assertAlmostEqual(m.tcpa, 10.0, places=6)
        self.assertEqual(m.tcpa_status, "APPROACHING")
        self.assertAlmostEqual(m.cpaiuot, 10.0, places=6)
        self.assertAlmostEqual(m.tbh, 20.0, places=6)
        self.assertAlmostEqual(s.score_cpa, 0.5, places=6)
        self.assertAlmostEqual(s.score_tbh, 0.5, places=6)

    def test_stationary_da_direct_hit_dcpa_zero(self) -> None:
        da = ObjectState(position=(0.0, 0.0), velocity=(0.0, 0.0))
        target = ObjectState(position=(0.0, -500.0), velocity=(0.0, 50.0))

        res = self.model.evaluate(da, target, c_max=1000.0, tbh_max=20.0)
        m = res.metrics

        self.assertAlmostEqual(m.dcpa, 0.0, places=6)
        self.assertAlmostEqual(m.d_cpa, 500.0, places=6)
        self.assertAlmostEqual(m.tcpa, 10.0, places=6)
        self.assertAlmostEqual(m.cpaiuot, 0.0, places=6)
        self.assertAlmostEqual(m.tbh, 10.0, places=6)
        self.assertAlmostEqual(res.scores.score_cpa, 1.0, places=6)
        self.assertAlmostEqual(res.scores.score_tbh, 0.5, places=6)

    def test_stationary_da_receding_past_cpa(self) -> None:
        # Cel już minął CPA i oddala się mimo małej odległości (50 m)
        da = ObjectState(position=(0.0, 0.0), velocity=(0.0, 0.0))
        target = ObjectState(position=(50.0, 100.0), velocity=(50.0, 0.0))

        res = self.model.evaluate(da, target, c_max=1000.0, tbh_max=60.0)
        self.assertLess(res.metrics.tcpa, 0.0)
        self.assertEqual(res.metrics.tcpa_status, "PAST_CPA")
        self.assertEqual(res.scores.score_cpa, 0.0)
        self.assertEqual(res.scores.score_tbh, 0.0)

    def test_moving_da_relative_motion_and_polyline_tbh(self) -> None:
        da = ObjectState(position=(0.0, 0.0), velocity=(0.0, 10.0))
        target = ObjectState(position=(100.0, 100.0), velocity=(-10.0, 0.0))

        res = self.model.evaluate(da, target, c_max=500.0, tbh_max=40.0)
        m = res.metrics

        self.assertEqual(m.variant, "moving_da")
        self.assertAlmostEqual(m.tcpa, 10.0, places=6)
        self.assertAlmostEqual(m.dcpa, 0.0, places=6)
        self.assertAlmostEqual(m.d_1, 100.0, places=6)
        self.assertAlmostEqual(m.d_2, 0.0, places=6)
        self.assertAlmostEqual(m.d_3, 100.0, places=6)
        self.assertAlmostEqual(m.tbh, 20.0, places=6)
        self.assertEqual(m.tcpa_status, "APPROACHING")

    def test_moving_da_nonzero_dcpa_and_tbh(self) -> None:
        da = ObjectState(position=(0.0, 0.0), velocity=(0.0, 20.0))
        target = ObjectState(position=(100.0, 250.0), velocity=(-10.0, 0.0))

        m = self.model.compute_metrics(da, target)
        expected_dcpa = math.hypot(-20.0, 10.0)
        expected_d1 = 240.0
        expected_d3 = 120.0
        expected_tbh = (expected_d1 + expected_dcpa + expected_d3) / 20.0

        self.assertAlmostEqual(m.tcpa, 12.0, places=6)
        self.assertAlmostEqual(m.dcpa, expected_dcpa, places=6)
        self.assertAlmostEqual(m.cpaiuot, expected_dcpa / 10.0, places=6)
        self.assertAlmostEqual(m.tbh, expected_tbh, places=6)

    def test_no_relative_motion_edge_case(self) -> None:
        da = ObjectState(position=(0.0, 0.0), velocity=(10.0, 5.0))
        target = ObjectState(position=(200.0, 0.0), velocity=(10.0, 5.0))

        res = self.model.evaluate(da, target, c_max=1000.0, tbh_max=100.0)
        self.assertEqual(res.metrics.tcpa_status, "NO_RELATIVE_MOTION")
        self.assertAlmostEqual(res.metrics.dcpa, 200.0, places=6)
        self.assertEqual(res.scores.score_cpa, 0.0)
        self.assertEqual(res.scores.score_tbh, 0.0)

    def test_linear_model_aligns_asynchronous_timestamps(self) -> None:
        # Cel o t=0 w (1000, 1000) z v=(-100, 0), DA o t=2 w (0, 0) nieruchomy.
        # W t_ref = 2 cel jest już w (800, 1000), więc TCPA od t_ref wynosi 8 s (nie 10 s).
        da = ObjectState(position=(0.0, 0.0), velocity=(0.0, 0.0), timestamp=2.0)
        target = ObjectState(position=(1000.0, 1000.0), velocity=(-100.0, 0.0), timestamp=0.0)

        m = self.model.compute_metrics(da, target)
        self.assertAlmostEqual(m.tcpa, 8.0, places=6)
        self.assertAlmostEqual(m.d_cpa, 800.0, places=6)
        self.assertAlmostEqual(m.dcpa, 1000.0, places=6)

    def test_linear_model_uses_sog_cog_when_velocity_omitted(self) -> None:
        da = ObjectState(position=(0.0, 0.0))
        # Kurs 270° (zachód = -X) z SOG = 100 m/s
        target = ObjectState(position=(1000.0, 0.0), sog=100.0, cog_rad=1.5 * math.pi)

        m = self.model.compute_metrics(da, target)
        self.assertAlmostEqual(m.tcpa, 10.0, places=6)
        self.assertAlmostEqual(m.dcpa, 0.0, places=6)

    def test_normalization_clipping_nan_and_weights(self) -> None:
        s1 = normalize_threat_scores(dcpa=15000.0, tbh=200.0, c_max=10000.0, tbh_max=120.0)
        self.assertEqual(s1.score_cpa, 0.0)
        self.assertEqual(s1.score_tbh, 0.0)

        s2 = normalize_threat_scores(dcpa=0.0, tbh=0.0, c_max=10000.0, tbh_max=120.0)
        self.assertEqual(s2.score_cpa, 1.0)
        self.assertEqual(s2.score_tbh, 1.0)

        s_nan = normalize_threat_scores(dcpa=float("nan"), tbh=10.0, c_max=1000.0, tbh_max=100.0)
        self.assertEqual(s_nan.score_cpa, 0.0)
        self.assertEqual(s_nan.score_tbh, 0.0)

        s_weighted = normalize_threat_scores(
            dcpa=500.0, tbh=0.0, c_max=1000.0, tbh_max=100.0, w_cpa=0.25, w_tbh=0.75
        )
        self.assertAlmostEqual(s_weighted.combined_score, 0.25 * 0.5 + 0.75 * 1.0, places=6)

    def test_curvilinear_matches_linear_when_no_maneuver(self) -> None:
        da = ObjectState(position=(0.0, 0.0), velocity=(0.0, 0.0))
        target = ObjectState(position=(1000.0, 1000.0), velocity=(-100.0, 0.0))

        lin = LinearThreatModel().evaluate(da, target, c_max=2000.0, tbh_max=40.0)
        curv = CurvilinearThreatModel(horizon_s=40.0, sample_dt_s=2.0, resolution_s=0.1).evaluate(
            da, target, c_max=2000.0, tbh_max=40.0
        )

        self.assertAlmostEqual(curv.metrics.dcpa, lin.metrics.dcpa, delta=1.0)
        self.assertAlmostEqual(curv.metrics.tcpa, lin.metrics.tcpa, delta=0.5)
        self.assertAlmostEqual(curv.metrics.tbh, lin.metrics.tbh, delta=0.5)

    def test_curvilinear_receding_past_cpa_zero_threat(self) -> None:
        da = ObjectState(position=(0.0, 0.0), velocity=(0.0, 0.0))
        target = ObjectState(position=(50.0, 100.0), velocity=(50.0, 0.0))

        curv = CurvilinearThreatModel(horizon_s=40.0, sample_dt_s=2.0, resolution_s=0.5).evaluate(
            da, target, c_max=1000.0, tbh_max=60.0
        )
        self.assertEqual(curv.metrics.tcpa_status, "PAST_CPA")
        self.assertLess(curv.metrics.tcpa, 0.0)
        self.assertEqual(curv.scores.score_cpa, 0.0)
        self.assertEqual(curv.scores.score_tbh, 0.0)

    def test_curvilinear_no_relative_motion(self) -> None:
        da = ObjectState(position=(0.0, 0.0), velocity=(10.0, 5.0))
        target = ObjectState(position=(200.0, 0.0), velocity=(10.0, 5.0))

        curv = CurvilinearThreatModel(horizon_s=30.0, sample_dt_s=2.0, resolution_s=0.5).evaluate(
            da, target, c_max=1000.0, tbh_max=60.0
        )
        self.assertEqual(curv.metrics.tcpa_status, "NO_RELATIVE_MOTION")
        self.assertEqual(curv.scores.score_cpa, 0.0)
        self.assertEqual(curv.scores.score_tbh, 0.0)

    def test_curvilinear_asynchronous_trajectories_and_rot_cos(self) -> None:
        predictor = CurvilinearTrajectoryPredictor()
        target = ObjectState(
            position=(500.0, 500.0),
            velocity=(-20.0, 0.0),
            timestamp=0.0,
            cos=0.2,
            rot_rad_s=0.01,
        )
        traj = predictor.predict(target, t_horizon=20.0, dt=1.0)
        self.assertEqual(len(traj), 21)
        self.assertGreater(traj[-1].y, 500.0)

        traj_da = [TrajectoryPoint(t=float(t), x=0.0, y=0.0) for t in range(0, 31, 3)]
        traj_t = [TrajectoryPoint(t=float(t) + 0.5, x=100.0 - 10.0 * (t + 0.5), y=50.0) for t in range(0, 30, 2)]
        da_state = ObjectState(position=(0.0, 0.0), velocity=(0.0, 0.0), timestamp=0.0)
        t_state = ObjectState(position=(95.0, 50.0), velocity=(-10.0, 0.0), timestamp=0.5)

        curv_model = CurvilinearThreatModel(sample_dt_s=2.0, resolution_s=0.25)
        m = curv_model.compute_metrics_from_trajectories(da_state, t_state, traj_da, traj_t)
        self.assertAlmostEqual(m.dcpa, 50.0, delta=1.0)
        self.assertAlmostEqual(m.tcpa, 9.5, delta=0.5)

    def test_validation_guards(self) -> None:
        # Brak duplikatów przy t_horizon == 0
        pts = CurvilinearTrajectoryPredictor().predict(ObjectState(position=(0.0, 0.0)), t_horizon=0.0, dt=1.0)
        self.assertEqual(len(pts), 1)

        # Walidacja węzłów splajnu
        with self.assertRaises(ValueError):
            _fit_natural_cubic_spline([0.0, 1.0, 1.0], [0.0, 1.0, 2.0])
        with self.assertRaises(ValueError):
            _fit_natural_cubic_spline([0.0, 2.0, 1.0], [0.0, 1.0, 2.0])

        # Walidacja parametrów CurvilinearThreatModel
        with self.assertRaises(ValueError):
            CurvilinearThreatModel(resolution_s=0.0)

        # Rozłączne okna czasowe trajektorii
        traj_a = [TrajectoryPoint(t=0.0, x=0.0, y=0.0), TrajectoryPoint(t=5.0, x=5.0, y=0.0)]
        traj_b = [TrajectoryPoint(t=10.0, x=0.0, y=0.0), TrajectoryPoint(t=15.0, x=5.0, y=0.0)]
        with self.assertRaises(ValueError):
            CurvilinearThreatModel().compute_metrics_from_trajectories(
                ObjectState(position=(0.0, 0.0)), ObjectState(position=(0.0, 0.0)), traj_a, traj_b
            )


if __name__ == "__main__":
    unittest.main()

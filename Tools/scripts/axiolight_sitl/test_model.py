"""Small regressions independent of SITL, raw flight logs and connected hardware."""

import csv
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

from compare import compare
from noise import covariance, generate
from profiles import HERE, JOINT, PROFILES, RATES, STRESS, parameters
from score import body_motion, rate_output_power, vertical_output_bands
from stops import GAINS, measure, read, settle, summary
from vertical_model import pilot_demand, response


class ModelTest(unittest.TestCase):
    def test_spectra(self):
        for sensor in ["rate", "g2", "a0"]:
            hz, matrix = covariance(sensor)
            self.assertTrue(np.all(np.diff(hz) > 0))
            self.assertEqual(matrix.shape, (len(hz), 3, 3))
            self.assertGreaterEqual(np.linalg.eigvalsh(matrix).min(), -1e-14)

    def test_sensor_stream(self):
        with tempfile.TemporaryDirectory() as folder:
            stream = Path(folder) / "noise.bin"
            generate(stream)
            values = np.fromfile(stream, dtype="<f4").reshape(-1, 6).astype(float)
        self.assertEqual(values.shape, (360000, 6))
        np.testing.assert_allclose(values.mean(axis=0), 0, atol=1e-7)
        np.testing.assert_allclose(
            values.std(axis=0),
            [0.036133, 0.028183, 0.018335, 3.34386, 1.81860, 2.91149],
            rtol=0.002,
        )

    def test_fixture(self):
        with np.load(HERE / "reference.npz") as data:
            self.assertEqual(data["neu"].shape, (4500, 3))
            self.assertTrue(np.isfinite(data["neu"]).all())

    def test_output_bands(self):
        t = np.arange(2000) / 500
        y = 2 + np.sin(2 * np.pi * 15 * t) + 0.25 * np.sin(2 * np.pi * 80 * t)
        bands = vertical_output_bands(t, y)
        self.assertAlmostEqual(bands["output_5_30"], 1 / np.sqrt(2), places=5)
        self.assertAlmostEqual(bands["output_30_180"], 0.25 / np.sqrt(2), places=5)

    def test_rate_study(self):
        with (HERE / "rate_study.csv").open() as stream:
            rows = list(csv.DictReader(stream))
        self.assertEqual(len(rows), 164)
        self.assertEqual({row["profile"] for row in rows}, {"rate_" + n for n in RATES})
        self.assertEqual(
            len({(r["profile"], r["seed"], r["stress"]) for r in rows}), len(rows)
        )
        for row in rows:
            self.assertIn(row["stress"], STRESS)
            self.assertRegex(row["log_sha256"], r"^[0-9a-f]{64}$")
            self.assertTrue(np.isfinite(float(row["rate_dps"])))
        self.assertEqual(STRESS["h22"], {"HZ": 400, "TD": 0.022})
        self.assertEqual(STRESS["delay20"], {"TD": 0.02})

    def test_body_motion(self):
        t = np.arange(0, 72, 0.0015)
        signal = np.sin(2 * np.pi * 7 * t)
        self.assertAlmostEqual(rate_output_power(t, signal), 0, places=4)
        self.assertAlmostEqual(
            rate_output_power(t, np.sin(2 * np.pi * 20 * t)), 0.5, places=4
        )
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "imu.csv"
            # Inject a different peak into the noisy gyro columns.
            rows = np.zeros((len(t), 7))
            rows[:, 0] = t
            rows[:, 1] = np.deg2rad(signal)
            rows[:, 3] = np.sin(2 * np.pi * 30 * t)
            rows[:, 5:] = [1, 2000]
            np.savetxt(path, rows, delimiter=",", fmt="%.9f")
            metrics = body_motion(path)
            self.assertAlmostEqual(metrics["peakHz"], 7, places=3)
            # Linear interpolation can attenuate the sinusoid by up to 1 - cos(pi*f*dt).
            self.assertAlmostEqual(
                metrics["motion5_100"],
                1 / np.sqrt(2),
                delta=1 - np.cos(np.pi * 7 * 0.0015),
            )
            path.write_text("0,0,0,0,0,1,2000\n")
            with self.assertRaises(ValueError):
                body_motion(path)

    def test_settling_swings(self):
        t = np.arange(-1, 1.4, 0.01)
        ring = -0.1 * np.exp(-2 * t) * np.cos(2 * np.pi * t / 0.6) * (t > 0)
        for direction in (1, -1):
            stop = settle(t, ring * direction, 0 * t, direction)
            self.assertAlmostEqual(stop["period_s"], 0.6, delta=0.02)
            self.assertAlmostEqual(
                stop["swing2_mm_s"] / stop["swing3_mm_s"], np.exp(0.6), delta=0.05
            )

    def test_limiter_and_throttle_filter_explain_the_recorded_wobble(self):
        flight = read(HERE / "loiter_stops.npz")
        flown = summary(measure(flight))
        gain = dict(zip(GAINS, flight["gains"]))
        demand = pilot_demand(flight)
        modelled = response(demand, gain)
        for key, tolerance in (
            ("swing1_mm_s", 20),
            ("swing2_mm_s", 25),
            ("swing3_mm_s", 10),
            ("period_s", 0.05),
        ):
            self.assertAlmostEqual(modelled[key], flown[key], delta=tolerance)
        without_limiter = response(demand, gain, scale=1)
        self.assertLess(without_limiter["swing2_mm_s"], 0.1 * flown["swing2_mm_s"])
        with mock.patch("vertical_model.THROTTLE_FILTER_HZ", 1000):
            without_filter = response(demand, gain)
        self.assertLess(without_filter["swing2_mm_s"], 0.1 * flown["swing2_mm_s"])

    def test_vertical_study_pairs_every_condition(self):
        with (HERE / "vertical_study.csv").open() as stream:
            rows = list(csv.DictReader(stream))
        pairs = {}
        for row in rows:
            self.assertIn(row["stress"], STRESS)
            self.assertRegex(row["log_sha256"], r"^[0-9a-f]{64}$")
            pairs.setdefault((row["stress"], row["seed"]), {})[
                float(row["PSC_D_ACC_SMAX"])
            ] = float(row["swing2_mm_s"])
        for limits in pairs.values():
            self.assertEqual(set(limits), {0, 0.08})
            self.assertLess(limits[0], 0.2 * limits[0.08])

    def test_joint_results(self):
        with (HERE / "joint_study.csv").open() as stream:
            rows = list(csv.DictReader(stream))
        self.assertEqual(len(rows), 81)
        self.assertEqual(
            {row["profile"] for row in rows}, {"joint_" + name for name in JOINT}
        )
        cases = {}
        for row in rows:
            key = (row["profile"], row["stress"], row["seed"])
            self.assertNotIn(key, cases)
            cases[key] = {
                "seed": row["seed"],
                "stress": row["stress"],
                "metrics": {
                    k: float(v)
                    for k, v in row.items()
                    if k not in ("profile", "stress", "log_sha256")
                },
            }
        for (_, stress, seed), case in cases.items():
            baseline = cases["joint_base", stress, seed]
            self.assertAlmostEqual(
                compare(baseline, case)["joint"], case["metrics"]["joint"]
            )
        with self.assertRaises(ValueError):
            compare(baseline, dict(case, seed="invalid"))

    def test_profiles(self):
        board = parameters("board")
        self.assertEqual(
            [board[k] for k in ("PSC_D_ACC_SMAX", "PSC_D_ACC_P")], [0, 0.04]
        )
        limited = {"PSC_D_ACC_SMAX": 0.08, "PSC_D_ACC_P": 0.055}
        self.assertEqual(board | limited, parameters("rate_i40"))
        for name in PROFILES.keys() - {"board"}:
            self.assertEqual(parameters(name)["PSC_D_ACC_SMAX"], 0.08, name)
        self.assertEqual(parameters("rate_draft"), parameters("joint_low"))
        for name, rates in RATES.items():
            self.assertEqual(parameters("rate_" + name), board | limited | rates)
        for axis in ("RLL", "PIT"):
            self.assertEqual(
                [board[f"ATC_RAT_{axis}_{k}"] for k in ("P", "I", "D", "FF", "D_FF")],
                [0.072, 0.4, 0.0012, 0, 0],
            )
        self.assertEqual(len(JOINT), 39)
        for name, gains in JOINT.items():
            self.assertEqual(set(gains), set(JOINT["base"]), name)
        self.assertEqual(
            [
                board[k]
                for k in (
                    "PSC_NE_POS_P",
                    "PSC_NE_VEL_P",
                    "PSC_NE_VEL_I",
                    "PSC_NE_VEL_D",
                    "PSC_NE_VEL_FF",
                    "PSC_D_POS_P",
                    "PSC_D_VEL_P",
                    "PSC_D_VEL_FF",
                    "PSC_D_ACC_I",
                    "PSC_D_ACC_D",
                    "PSC_D_ACC_FF",
                    "PSC_D_ACC_D_FF",
                )
            ],
            [1.2, 6.8, 0.8, 0.5, 0.15, 1.7, 10, 0.15, 0.13, 0.00025, 0.026, 0],
        )
        baseline = parameters("rates")
        draft = parameters("joint_base")
        self.assertEqual(
            {k for k in draft if draft[k] != baseline[k]},
            {"PSC_NE_VEL_P", "PSC_NE_VEL_D", "PSC_D_VEL_P"},
        )
        self.assertEqual(
            [draft[k] for k in ("PSC_NE_VEL_P", "PSC_NE_VEL_D", "PSC_D_VEL_P")],
            [5.6, 0.4, 10.5],
        )
        for axis, expected in [
            ("RLL", [0.104, 0.2, 0.0015, 0, 0.0005]),
            ("PIT", [0.096, 0.18, 0.0015, 0, 0.0008]),
        ]:
            self.assertEqual(
                [draft[f"ATC_RAT_{axis}_{k}"] for k in ["P", "I", "D", "FF", "D_FF"]],
                expected,
            )


if __name__ == "__main__":
    unittest.main()

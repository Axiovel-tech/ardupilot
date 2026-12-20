"""Small regressions independent of SITL, raw flight logs and connected hardware."""

import csv
import tempfile
import unittest
from pathlib import Path

import numpy as np

from compare import compare
from noise import covariance, generate
from profiles import HERE, JOINT, RATES, STRESS, parameters
from score import body_motion, rate_output_power, vertical_output_bands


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
        self.assertEqual(board, parameters("rate_i40"))
        self.assertEqual(parameters("rate_draft"), parameters("joint_low"))
        for name, rates in RATES.items():
            self.assertEqual(parameters("rate_" + name), board | rates)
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

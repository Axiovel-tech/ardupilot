"""Small regressions independent of SITL, raw flight logs and connected hardware."""

import csv
import tempfile
import unittest
from pathlib import Path

import numpy as np

from compare import compare
from noise import covariance, generate
from profiles import HERE, JOINT, parameters
from score import vertical_output_bands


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
        self.assertEqual(board, parameters("joint_low"))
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
                [board[f"ATC_RAT_{axis}_{k}"] for k in ["P", "I", "D", "FF", "D_FF"]],
                expected,
            )


if __name__ == "__main__":
    unittest.main()

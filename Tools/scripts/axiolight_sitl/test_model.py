"""Small regressions independent of SITL, raw flight logs and connected hardware."""

import tempfile
import unittest
from pathlib import Path

import numpy as np

from noise import covariance, generate
from profiles import HERE, parameters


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

    def test_profiles(self):
        board = parameters("board")
        baseline = parameters("rates")
        self.assertEqual(
            {k for k in board if board[k] != baseline[k]},
            {"PSC_NE_VEL_P", "PSC_NE_VEL_D", "PSC_D_VEL_P"},
        )
        self.assertEqual(
            [board[k] for k in ("PSC_NE_VEL_P", "PSC_NE_VEL_D", "PSC_D_VEL_P")],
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

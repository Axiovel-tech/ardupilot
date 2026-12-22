"""Synthesize a periodic, correlated three-axis spectrum for each IMU sensor."""

from pathlib import Path

import numpy as np

duration = 180


def covariance(tag):
    with np.load(Path(__file__).with_name("spectra.npz")) as bins:
        return bins[tag + "_hz"], bins[tag]


def interp(f, source):
    x, c = source
    # linear interpolation preserves positive semidefiniteness
    k = np.clip(np.searchsorted(x, f) - 1, 0, len(x) - 2)
    t = np.clip((f - x[k]) / (x[k + 1] - x[k]), 0, 1)[:, None, None]
    return c[k] * (1 - t) + c[k + 1] * t


def rise(f, lo, hi):
    return 0.5 - 0.5 * np.cos(np.pi * np.clip((f - lo) / (hi - lo), 0, 1))


def spectral(f, kind):
    if kind == "gyro":
        transition = rise(f, 25, 40)[:, None, None]
        c = interp(f, covariance("g2")) * transition + interp(f, covariance("rate")) * (
            1 - transition
        )
        return c * rise(f, 10, 18)[:, None, None] ** 2
    return interp(f, covariance("a0")) * rise(f, 25, 45)[:, None, None] ** 2


def lp(f, fs, cut):
    return 1 / np.sqrt(1 + (np.tan(np.pi * f / fs) / np.tan(np.pi * cut / fs)) ** 4)


def synth(fs, kind, seed):
    n = duration * fs
    f = np.fft.rfftfreq(n, 1 / fs)
    c = spectral(f, kind)
    l = np.linalg.cholesky(c + 1e-20 * np.eye(3))
    rng = np.random.default_rng(seed)
    z = (
        rng.standard_normal((len(f), 3)) + 1j * rng.standard_normal((len(f), 3))
    ) * np.sqrt(n * fs / 4)
    y = np.einsum("fij,fj->fi", l, z)
    y *= (1 - rise(f, 0.40 * fs, 0.48 * fs))[:, None]
    if kind == "gyro" and fs in (1200, 2000):
        y *= ((1 - rise(f, 300, 390)) / np.maximum(lp(f, fs, 134), 1 / 12))[:, None]
    y[0] = 0
    out = np.fft.irfft(y, axis=0)
    print(fs, kind, "rms", out.std(0))
    return out


def save(name, x):
    assert np.isfinite(x).all()
    p = Path(name)
    tmp = p.with_suffix(".tmp")
    x.astype("<f4").tofile(tmp)
    tmp.replace(p)


def generate(path):
    save(
        path,
        np.column_stack([synth(2000, "gyro", 122004), synth(2000, "accel", 122005)]),
    )

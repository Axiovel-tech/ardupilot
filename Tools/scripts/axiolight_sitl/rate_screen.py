"""Rank rate gains using fixed replay, vibration and fitted plant inputs.

R and P columns are P, I, D, FF, D_FF, balanced and worst tracking ratios,
and worst drive noise. Plant triplets are authority, lag and fitted delay.
"""

from pathlib import Path

import numpy as np

from profiles import HERE, RATES


def calc(x, b, tm, td, hz):
    """Return extra delay at crossover (ms) and peak sensitivity at +8 ms."""
    p, i, d, ff, df = x[:, :5].T[:, :, None]
    f = np.geomspace(0.1, min(hz * 0.48, 180), 380)
    s = 2j * np.pi * f
    delta = hz * (1 - np.exp(-s / hz))
    t = 1 / (1 + delta / (2 * np.pi * 67))
    c = p + i / delta + d * delta * t
    # Linear attitude hold with P=10. Estimate extra delay at unity gain.
    g = b * np.exp(-s * td) / s / (1 + s * tm)
    loop = g * (c + (c + ff + df * delta) * t * 10 / s)
    mag = abs(loop)
    j = np.argmax(mag < 1, axis=1)
    k = np.arange(len(j))
    assert all(j > 0) and np.all(
        np.sum(np.diff((mag > 1).astype(int)) == -1, axis=1) == 1
    )
    u = (mag[k, j - 1] - 1) / (mag[k, j - 1] - mag[k, j])
    fc = f[j - 1] + u * (f[j] - f[j - 1])
    phase = np.angle(-loop[k, j - 1]) + u * np.angle(loop[k, j] / loop[k, j - 1])
    return np.c_[
        1000 * phase / (2 * np.pi * fc),
        1 / abs(1 + loop * np.exp(-s * 0.008)).min(axis=1),
    ]


def screen(plants):
    for axis in "RP":
        a = plants[axis] / 1e8  # Eight decimal places in the original replay grid.
        prefix = "ATC_RAT_RLL_" if axis == "R" else "ATC_RAT_PIT_"
        controls = [
            [RATES[n][prefix + k] for k in ("P", "I", "D", "FF", "D_FF")]
            for n in ("stock", "draft")
        ]
        values = []
        for key in ["24+26+27", "17", "19", "high", "slow", "scheduler"]:
            b, tm, td = plants[
                ("24+26+27" if key in ["high", "slow", "scheduler"] else key)
                + "|"
                + axis
            ][:3]
            if key == "high":
                b *= 1.25
                tm = 0.024
            if key == "slow":
                b *= 0.85
                tm = 0.024
            hz = 400 if key == "scheduler" else 1000
            if hz == 400:
                td += 0.001
            values.append(
                np.vstack([calc(x, b, tm, td, hz) for x in np.array_split(a, 80)])
            )
        v = np.stack(values)
        scores = np.c_[a, v[0, :, 0], v[:, :, 0].min(0), v[:, :, 1].max(0)]
        np.savetxt(
            Path("rank-" + axis + ".csv"),
            scores,
            delimiter=",",
            fmt="%.8f",
            header="P,I,D,FF,DFF,replay,worst,noise,nomDM,minDM,peak8",
            comments="",
        )
        base, pr = [scores[(a[:, :5] == g).all(1)][0] for g in controls]
        print(axis, len(a), "stock", base, "draft", pr)
        cost = (
            0.55 * scores[:, 5]
            + 0.15 * scores[:, 6]
            + 0.2 * scores[:, 7] / base[7]
            + 0.1 * scores[:, -1] / base[-1]
        )
        for margin in [-2, 0, 1, 2, 3, 4, 5]:
            valid = (
                (scores[:, 8] >= base[8] + margin)
                & (scores[:, 9] >= base[9] + margin * 0.7)
                & (scores[:, 7] <= base[7] * 1.05)
            )
            if valid.any():
                print(margin, scores[np.argmin(np.where(valid, cost, np.inf))].round(6))


if __name__ == "__main__":
    with np.load(HERE / "rate_inputs.npz") as inputs:
        screen(dict(inputs))

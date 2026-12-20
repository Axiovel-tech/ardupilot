"""Measure physical trajectory, RATE and PIDA using the simulated show clock."""

import hashlib
import json
import struct
import sys
from pathlib import Path

import numpy as np
from pymavlink import DFReader

from profiles import HERE


def require(ok, message):
    if not ok:
        raise ValueError(message)


def rms(x):
    return float(np.sqrt(np.mean(np.abs(x) ** 2)))


def vertical_output_bands(t, output):
    """Welch RMS of summed PID and feedforward in two actuator-command bands."""
    fs = (len(t) - 1) / (t[-1] - t[0])
    n = 2 * round(fs)
    window = np.hanning(n)
    spectra = []
    for i in range(0, len(t) - n + 1, n // 2):
        if np.diff(t[i : i + n]).max() > 2.5 / fs:
            continue
        y = output[i : i + n]
        spectra.append(abs(np.fft.rfft((y - y.mean()) * window)) ** 2)
    require(spectra, "No intact vertical output windows")
    power = np.mean(spectra, axis=0) * 2 / (n * (window @ window))
    freq = np.fft.rfftfreq(n, 1 / fs)
    return {
        "output_5_30": float(np.sqrt(power[(freq >= 5) & (freq < 30)].sum())),
        "output_30_180": float(np.sqrt(power[(freq >= 30) & (freq <= 180)].sum())),
    }


def score(path, parameters):
    reader = DFReader.DFReader_binary(str(path))

    def rows(name):
        index = reader.name_to_id[name]
        fmt = reader.formats[index]
        # A stopped logger can leave a partial record at EOF. Never pad it.
        # Coverage and disarm checks below still require the complete show.
        record = struct.Struct(fmt.msg_struct)
        return [
            record.unpack_from(reader.data_map, int(offset) + 3)
            for offset in reader.offsets[index]
            if int(offset) + 3 + record.size <= len(reader.data_map)
        ]

    def samples(name):
        fields = reader.formats[reader.name_to_id[name]].columns
        return np.rec.fromrecords(rows(name), names=fields)

    show = samples("SHRF")
    start = np.median(show.TimeUS * 1e-6 - show.ShowUS * 1e-6)

    def clock(x):
        return x.TimeUS * 1e-6 - start

    def window(name, lo=12, hi=90):
        x = samples(name)
        t = clock(x)
        keep = (t >= lo) & (t < hi)
        require(keep.any(), f"Missing {name} in show window")
        return x[keep]

    actual = {
        row[1].decode().strip(chr(0)): row[2]
        for row in rows("PARM")
        if row[0] * 1e-6 < start + 12
    }
    for key, value in (
        parameters
        | {
            "SCHED_LOOP_RATE": 1000,
            "SIM_RATE_HZ": 2000,
            "SIM_VICON_FAIL": 1,
            "SHOW_CTRL_RATE": 50,
            "VISO_ALT_M_NSE": 0.30,
        }
    ).items():
        require(
            abs(actual.get(key, float("nan")) - value) < 1e-5,
            f"{key} expected {value}, got {actual.get(key)}",
        )
    rate = window("RATE")
    vis = window("VISP")
    truth = window("SIM2", 11.9, 90.1)
    for data, limit in [(rate, 0.03), (vis, 0.080001), (truth, 0.02001), (show, 0.04)]:
        t = clock(data)
        require(
            t[0] < 12 + limit and t[-1] > 90 - limit and np.diff(t).max() <= limit,
            f"Incomplete telemetry or timing gap ({data.dtype.names[1]}), {t[0]:.6f}–{t[-1]:.6f} s, max gap {np.diff(t).max():.6f} s",
        )
    require(np.ptp(window("DSF").Dp) == 0, "Dropped log records")
    require(not vis.Ign.any() and not window("XKF4").FS.any(), "Estimator unhealthy")
    require(np.all(show.FF == 1), "Show feedforward inactive")
    require(window("ARM", 90, 110).ArmState[-1] == 0, "Missing final disarm")
    require(abs(np.median(window("PM").LR) - 1000) < 2, "Unexpected loop rate")
    plan = np.load(HERE / "reference.npz")["neu"]
    grid = np.arange(len(plan)) / 50

    def mask(lo, hi):
        return (grid >= lo) & (grid < hi)

    pos = np.column_stack(
        [np.interp(grid, clock(truth), x) for x in (truth.PN, truth.PE, -truth.PD)]
    )
    error = (pos - plan) * 1000
    xy = np.linalg.norm(error[:, :2], axis=1)
    vertical = mask(43, 53)
    height = error[vertical, 2]
    hover = error[mask(12.5, 22.5), 2]
    up = np.interp(grid, clock(truth), -truth.VD)
    speed_error = up - np.interp(grid, clock(show), show.VU)
    accel_error = np.gradient(up, 0.02) - np.interp(grid, clock(show), show.AU)
    pid = window("PIDA")
    output = pid.P + pid.I + pid.D + pid.FF + pid.DFF
    overshoot = []
    rebound = []
    hold = []
    for i in range(8):
        t0 = 23 + 2.5 * i
        axis = i // 4
        direction = np.sign(plan[int((t0 + 2) * 50), axis] - plan[int(t0 * 50), axis])
        hold.append(rms(xy[mask(t0 + 1.25, t0 + 2.5)]))
        along = error[:, axis] * direction
        overshoot.append(max(0, along[mask(t0 + 1.25, t0 + 1.8)].max()))
        rebound.append(max(0, -along[mask(t0 + 1.8, t0 + 2.4)].min()))
    legs = mask(23, 43)

    def lag_error(ms):
        shifted = np.column_stack(
            [np.interp(grid[legs] - ms / 1000, grid, x) for x in plan[:, :2].T]
        )
        return rms(pos[legs, :2] - shifted)

    accel = window("PIDA", 43, 53)
    motors = window("RCOU")
    pwm = np.column_stack(
        [np.interp(grid, clock(motors), motors[f"C{i}"]) for i in range(1, 5)]
    )
    return {
        "straight95_mm": float(np.percentile(xy[legs], 95)),
        "hold_mm": float(np.mean(hold)),
        "hover_mm": rms(xy[mask(12.5, 22.5)]),
        "z95_mm": float(np.percentile(abs(error[mask(12, 90), 2]), 95)),
        "z_diag_mm": rms(error[mask(79, 84.5), 2]),
        "z_hover_mm": rms(hover),
        "rate_dps": rms(np.hypot(rate.RDes - rate.R, rate.PDes - rate.P)),
        "spread_us": float(np.percentile(np.ptp(pwm[mask(12, 90)], axis=1), 95)),
        "output_p99": float(np.percentile(abs(output), 99)),
        "log_sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
        "roll_dps": rms(rate.RDes - rate.R),
        "pitch_dps": rms(rate.PDes - rate.P),
        "roll_d": rms(window("PIDR").D),
        "pitch_d": rms(window("PIDP").D),
        "xy95_mm": float(np.percentile(xy[mask(12, 90)], 95)),
        "eights_mm": rms(xy[mask(56.25, 66.25) | mask(67.75, 77.75)]),
        "lag_ms": min(range(-50, 201, 2), key=lag_error),
        "overshoot_mm": float(np.mean(overshoot)),
        "rebound_mm": float(np.mean(rebound)),
        **vertical_output_bands(clock(pid), output),
        "z_speed_rms_ms": rms(speed_error[vertical]),
        "z_accel_rms_mss": rms(accel_error[vertical]),
        "hover_offset_mm": float(hover.mean()),
        "hover_std_mm": float(hover.std()),
        "z_rms_mm": rms(height),
        "z_centered_mm": rms(height - height.mean()),
        "acceleration_error_mss": rms(accel.Tar - accel.Act),
        "acceleration_dmod": float(np.median(accel.Dmod)),
        "max_vision_gap_ms": float(np.diff(clock(vis)).max() * 1000),
    }


if __name__ == "__main__":
    folder = Path(sys.argv[1])
    case = json.loads((folder / "case.json").read_text())
    output = score(
        folder / (folder / "logpath.txt").read_text().strip(), case["parameters"]
    )
    results = json.dumps(case | {"metrics": output}, indent=2, allow_nan=False)
    (folder / "results.json").write_text(results + "\n")
    print(json.dumps(output, indent=2))

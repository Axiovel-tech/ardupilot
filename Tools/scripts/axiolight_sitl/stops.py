"""Measure how vertical speed settles after Loiter climbs and descents."""

import argparse
import json
import struct
from pathlib import Path

import numpy as np
from pymavlink import DFReader

LOITER = 5
RATE = 10
GAINS = (
    [f"PSC_D_{x}" for x in ("POS_P", "VEL_P", "VEL_FF", "VEL_FLTE")]
    + [f"PSC_D_ACC_{x}" for x in ("P", "I", "D", "FF", "SMAX")]
    + [f"PSC_D_ACC_{x}" for x in ("FLTT", "FLTE", "FLTD")]
    + ["INS_ACCEL_FILTER"]
)


def read(path, start=0.0, end=float("inf")):
    """Load a DataFlash log, or a flight saved by this program."""
    if Path(path).suffix == ".npz":
        with np.load(path) as saved:
            return dict(saved)
    log = DFReader.DFReader_binary(str(path))

    def columns(name, *fields):
        index = log.name_to_id[name]
        fmt = log.formats[index]
        record = struct.Struct(fmt.msg_struct)
        picks = [fmt.columns.index(field) for field in fields]
        scale = [fmt.msg_mults[pick] or 1 for pick in picks]
        rows = [
            record.unpack_from(log.data_map, int(offset) + 3)
            for offset in log.offsets[index]
            if int(offset) + 3 + record.size <= len(log.data_map)
        ]
        return np.array([[row[pick] for pick in picks] for row in rows], float) * scale

    def timed(name, *fields):
        data = columns(name, "TimeUS", *fields)
        data[:, 0] *= 1e-6
        return data[(data[:, 0] >= start) & (data[:, 0] < end)]

    down = timed("PSCD", "TPD", "PD", "TVD", "VD", "TAD", "AD")
    pid = timed("PIDA", "Dmod")
    active = down[len(down) // 2, 0]
    index = log.name_to_id["PARM"]
    record = struct.Struct(log.formats[index].msg_struct)
    loaded = {}
    for offset in log.offsets[index]:
        stamp, name, value = record.unpack_from(log.data_map, int(offset) + 3)[:3]
        if stamp * 1e-6 < active:
            loaded[name.decode().strip("\0")] = value
    return {
        "down": down,
        "dmod": pid,
        "stick": timed("RCIN", "C3"),
        "throttle": timed("CTUN", "ThO"),
        "mode": columns("MODE", "TimeUS", "ModeNum") * [1e-6, 1],
        "gains": np.array([loaded[name] for name in GAINS]),
    }


def resample(flight):
    down = flight["down"]
    t = np.arange(down[0, 0], down[-1, 0], 1 / RATE)
    return t, np.column_stack([np.interp(t, down[:, 0], x) for x in down[:, 1:].T])


def find(flight, moving=0.35, still=0.12):
    """Times at which a commanded climb or descent ends in steady hover."""
    t, data = resample(flight)
    target = data[:, 2]
    mode = flight["mode"]
    loiter = mode[np.searchsorted(mode[:, 0], t, side="right") - 1, 1] == LOITER
    flying = np.interp(t, *flight["throttle"].T) > 0.15
    times = []
    for i in range(2 * RATE, len(t) - 2 * RATE):
        ahead = slice(i, i + 14)
        if (
            np.all((loiter & flying)[ahead])
            and np.abs(target[i - 12 : i - 2]).max() > moving
            and abs(target[i]) < still
            and np.abs(target[ahead]).max() < 0.17
            and (not times or t[i] - times[-1] > 1.3)
        ):
            times.append(t[i])
    return times


def settle(t, speed_error, height_error, direction):
    """Successive speed swings past zero and the height excursion after a stop."""
    error = speed_error * direction
    early = np.flatnonzero((t > -0.35) & (t < 0.4))
    first = early[np.argmin(error[early])]
    back = first + np.argmax(error[first:])
    second = back + np.argmin(error[back:])
    after = (t >= 0) & (t < 1)
    return {
        "swing1_mm_s": -1000 * error[first],
        "swing2_mm_s": 1000 * error[back],
        "swing3_mm_s": -1000 * error[second],
        "period_s": t[second] - t[first],
        "height_mm": 1000 * np.ptp(height_error[after]),
    }


def measure(flight):
    t, data = resample(flight)
    position, height, target, speed = data.T[:4]
    results = []
    for stop in find(flight):
        near = (t - stop > -1.25) & (t - stop < 1.4)
        before = target[(t - stop > -1.25) & (t - stop < -0.25)]
        results.append(
            settle(
                (t - stop)[near],
                (speed - target)[near],
                (height - position)[near],
                np.sign(before[np.argmax(np.abs(before))]),
            )
        )
    return results


def summary(results):
    return {key: float(np.median([row[key] for row in results])) for key in results[0]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", help="DataFlash log or saved flight")
    parser.add_argument("--start", type=float, default=0, help="log seconds")
    parser.add_argument("--end", type=float, default=float("inf"), help="log seconds")
    parser.add_argument("--save", help="write the used channels to this .npz")
    args = parser.parse_args()
    flight = read(args.log, args.start, args.end)
    if args.save:
        np.savez_compressed(args.save, **flight)
    results = measure(flight)
    pid = flight["dmod"]
    airborne = np.interp(pid[:, 0], *flight["throttle"].T) > 0.15
    print(
        json.dumps(
            {
                "gains": dict(zip(GAINS, flight["gains"].round(6).tolist())),
                "gain_scale_median": float(np.median(pid[airborne, 1])),
                "stops": len(results),
                "median": summary(results) if results else None,
            },
            indent=2,
        )
    )


if __name__ == "__main__":
    main()

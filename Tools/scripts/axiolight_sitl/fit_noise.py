"""Refit the small spectral fixture from guarded D19 DataFlash logs."""

import argparse
import struct
from collections import defaultdict

import numpy as np
from pymavlink import DFReader


def density(windows, hz):
    length = windows.shape[1]
    taper = np.hanning(length)
    centered = windows - windows.mean(1, keepdims=True)
    fft = np.fft.rfft(centered * taper[None, :, None], axis=1)
    fft *= np.sqrt(2 / (hz * np.sum(taper * taper)))
    return np.fft.rfftfreq(length, 1 / hz), np.einsum(
        "tfa,tfb->fab", fft, fft.conj()
    ) / len(fft)


def extract(path):
    reader = DFReader.DFReader_binary(path)

    def rows(name):
        index = reader.name_to_id[name]
        fmt = struct.Struct(reader.formats[index].msg_struct)
        for offset in reader.offsets[index]:
            if offset + 3 + fmt.size > len(reader.data_map):
                continue  # The final packet may be truncated after landing.
            yield fmt.unpack_from(reader.data_map, offset + 3)

    start = np.median([r[0] - r[1] for r in rows("SHRF")])
    rate = np.array([r for r in rows("RATE") if 12e6 < r[0] - start < 90e6])
    hz = (len(rate) - 1) * 1e6 / np.ptp(rate[:, 0])
    blocks = np.deg2rad(rate[: len(rate) // 1804 * 1804, [2, 5, 8]]).reshape(
        -1, 1804, 3
    )
    result = {"rate": density(blocks, hz)}
    bursts = defaultdict(list)
    for _, number, index, *axes in rows("ISBD"):
        bursts[number].append((index, axes))
    for tag, sensor, instance in [("g2", 1, 2), ("a0", 0, 0)]:
        data = []
        rates = []
        for _, number, kind, imu, scale, count, stamp, fs in rows("ISBH"):
            if (kind, imu) != (sensor, instance) or not 12e6 < stamp - start < 89.87e6:
                continue
            chunks = bursts[number]
            if count != 1024 or [i for i, _ in chunks] != list(range(32)):
                raise ValueError(f"Incomplete burst {number} in {path}")
            raw = np.frombuffer(
                b"".join(axis for _, axes in chunks for axis in axes), dtype="<i2"
            )
            data.append(
                raw.reshape(-1, 3, 32).transpose(0, 2, 1).reshape(count, 3) / scale
            )
            rates.append(fs)
        result[tag] = density(np.asarray(data), np.mean(rates))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", nargs="+")
    parser.add_argument("--output", required=True)
    opt = parser.parse_args()
    fits = [extract(log) for log in opt.logs]
    data = {}
    for tag, limit in [("rate", 42), ("g2", 410), ("a0", 990)]:
        freq = np.mean([fit[tag][0] for fit in fits], axis=0)
        data[tag + "_hz"] = freq[freq < limit]
        data[tag] = np.mean([fit[tag][1] for fit in fits], axis=0)[freq < limit]
    np.savez_compressed(opt.output, **data)


if __name__ == "__main__":
    main()

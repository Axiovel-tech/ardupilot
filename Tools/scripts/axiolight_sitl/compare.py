"""Compare two matching Guard Check 90 results. Lower scores are better."""

import json
import sys
from pathlib import Path

HORIZONTAL = {
    "xy95_mm": 0.24,
    "straight95_mm": 0.10,
    "lag_ms": 0.10,
    "eights_mm": 0.19,
    "overshoot_mm": 0.11,
    "rebound_mm": 0.06,
    "hold_mm": 0.08,
    "hover_mm": 0.06,
    "rate_dps": 0.06,
}
VERTICAL = {
    "z_centered_mm": 0.21,
    "z_rms_mm": 0.12,
    "z95_mm": 0.09,
    "z_speed_rms_ms": 0.15,
    "z_accel_rms_mss": 0.15,
    "z_hover_mm": 0.09,
    "z_diag_mm": 0.06,
    "output_30_180": 0.07,
    "output_5_30": 0.06,
}


def compare(base, candidate):
    for key in ("seed", "stress"):
        if base[key] != candidate[key]:
            raise ValueError(f"Mismatched {key}")

    def axis(weights, limits, penalty):
        def ratio(key):
            denominator = base["metrics"][key]
            if denominator <= 0:
                raise ValueError(f"Expected positive baseline for {key}")
            return candidate["metrics"][key] / denominator

        weighted = sum(weight * ratio(key) for key, weight in weights.items())
        excess = sum(max(0, ratio(key) - limit) for key, limit in limits.items())
        return weighted + penalty * excess

    horizontal = axis(
        HORIZONTAL,
        {
            "overshoot_mm": 1.15,
            "rate_dps": 1.06,
            "spread_us": 1.08,
            "hover_mm": 1.2,
        },
        0.35,
    )
    vertical = axis(
        VERTICAL,
        {
            "output_30_180": 1.3,
            "output_5_30": 1.4,
            "z_hover_mm": 1.25,
            "output_p99": 1.1,
        },
        0.30,
    )
    return {
        "horizontal": horizontal,
        "vertical": vertical,
        "joint": (horizontal + vertical) / 2,
    }


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit("Usage: compare.py BASE_DIR CANDIDATE_DIR")
    results = [
        json.loads((Path(arg) / "results.json").read_text()) for arg in sys.argv[1:]
    ]
    print(json.dumps(compare(*results), indent=2))

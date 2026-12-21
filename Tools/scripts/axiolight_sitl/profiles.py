"""Model configuration shared by AutoTest and the log checks."""

import csv
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
AP = HERE.parents[2]
BOARD = AP / "libraries/AP_HAL_ChibiOS/hwdef/AXIOLIGHT-REVB/defaults.parm"


# The first study used the original velocity-only proposal as its baseline.
# Keep those historical profiles independent of subsequent board tuning.
def gains(filename):
    with (HERE / filename).open() as stream:
        return {
            row["case"]: {
                key: float(value) for key, value in row.items() if key != "case"
            }
            for row in csv.DictReader(stream)
        }


RATES = gains("rate_gains.csv")
JOINT = gains("joint_gains.csv")

# Every study flew with the vertical acceleration slew limiter.
LIMITER = {"PSC_D_ACC_SMAX": 0.08}

# Both historical studies predate the delay-tolerant rate tune.
PROFILES = {
    name: LIMITER | RATES["draft"] | JOINT["base"] | overrides
    for name, overrides in json.loads((HERE / "profiles.json").read_text()).items()
}
PROFILES.update(
    {
        "joint_" + name: LIMITER | RATES["draft"] | values
        for name, values in JOINT.items()
    }
)
PROFILES.update(
    {"rate_" + name: LIMITER | JOINT["low"] | values for name, values in RATES.items()}
)
PROFILES["board"] = {}
STRESS = {
    "nominal": {},
    "motor": {"BR": 750, "BP": 720, "TM": 0.024},
    "vibration": {"NOISE": 1.6},
    "quiet": {"ACC": 0.6},
    "vision": {},
    "hz400": {"HZ": 400},
    "flown": {"HZ": 400, "ACC": 1.7, "TD": 0.008},
    "combined2": {
        "SAG": 1,
        "GAIN": 0.88,
        "TD": 0.004,
        "TM": 0.024,
        "EXPO": 0.48,
        "VONLY": 1,
    },
    "weakDist": {
        "HZ": 400,
        "TD": 0.008,
        "TM": 0.024,
        "BR": 480,
        "BP": 460,
        "DIST": 2.4,
        "FD": 0.7,
        "NOISE": 1.6,
    },
}


for delay in (16, 17, 18, 20, 22, 24):
    STRESS[f"delay{delay}"] = {"TD": delay * 0.001}
    STRESS[f"h{delay}"] = {"HZ": 400, "TD": delay / 1000}
for name, delay in (("tough", 0.008), ("tough12", 0.012), ("h15strong", 0.015)):
    STRESS[name] = STRESS["motor"] | {"TD": delay, "NOISE": 1.6}
STRESS["h15strong"]["HZ"] = 400


def parameters(profile):
    values = {}
    for path in [HERE / "sitl.parm", BOARD]:
        for line in path.read_text().splitlines():
            line = line.split("#")[0].strip()
            if line.startswith(
                ("ATC_", "PSC_", "SHOW_ACC", "SHOW_VEL", "INS_GYRO_FILTER")
            ):
                key, value = line.split(",")
                values[key] = float(value)
    return values | PROFILES[profile]

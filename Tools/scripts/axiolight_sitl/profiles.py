"""Model configuration shared by AutoTest and the log checks."""

import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
AP = HERE.parents[2]
BOARD = AP / "libraries/AP_HAL_ChibiOS/hwdef/AXIOLIGHT-REVB/defaults.parm"
PROFILES = json.loads((HERE / "profiles.json").read_text())
STRESS = {
    "nominal": {},
    "motor": {"BR": 750, "BP": 720, "TM": 0.024},
    "vibration": {"NOISE": 1.6},
    "quiet": {"ACC": 0.6},
    "vision": {},
}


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

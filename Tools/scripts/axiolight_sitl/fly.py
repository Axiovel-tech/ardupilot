"""Fly the show or replay Loiter throttle moves. Only run through run.sh."""

import argparse
import json
import math
import os
import random
import shutil
import socket
import subprocess
import sys
from pathlib import Path

import numpy as np

from noise import generate
from profiles import AP, HERE, PROFILES, STRESS, parameters

sys.path.insert(0, str(AP / "Tools/autotest"))
from arducopter import AutoTestCopter
from pymavlink import mavutil
from vehicle_test_suite import Test


class GuardedCopter(AutoTestCopter):
    def defaults_filepath(self):
        defaults = super().defaults_filepath()
        if STRESS[self.options.stress].get("SAG"):
            defaults.append(str(HERE / "revb_battery.parm"))
        return defaults

    def customise_SITL_commandline(self, customisations, **kw):
        kw["model"] = "JSON:127.0.0.1"
        return super().customise_SITL_commandline(customisations, **kw)

    def sitl_start_location(self):
        return mavutil.location(-35.362944, 149.165056, 584, 0)

    def joint(self):
        """Fly the center trajectory with noisy external position updates."""
        self.context_push()
        self.customise_SITL_commandline(["--serial5=sim:vicon:"])
        self.wait_ready_to_arm()
        here = self.assert_receive_message("GLOBAL_POSITION_INT")
        Path("axio").mkdir(exist_ok=True)
        shutil.copyfile(HERE / "guard90.gdmb", "axio/show.bin")
        self.set_parameters(
            {
                "EK3_SRC1_POSXY": 6,
                "EK3_SRC1_POSZ": 6,
                "EK3_SRC1_VELXY": 0,
                "EK3_SRC1_VELZ": 0,
                "EK3_IMU_MASK": 1,
                "EK3_ACC_AVG": 3,
                "EK3_ABIAS_DIFF": 0.25,
                "EK3_ABIAS_P_NSE": 0.02,
                "EK3_ACC_P_NSE": 0.35,
                "EK3_TAU_OUTPUT": 25,
                "SERIAL5_PROTOCOL": 2,
                "VISO_TYPE": 1,
                "VISO_POS_M_NSE": 0.12,
                "VISO_ALT_M_NSE": 0.30,
                "VISO_DELAY_MS": 20,
                "SIM_VICON_TMASK": 1,
                "SIM_VICON_RATE": 83,
                "SIM_VICON_PSTD_X": 0.012,
                "SIM_VICON_PSTD_Y": 0.012,
                "SIM_VICON_PSTD_Z": 0.018,
                "SHOW_TAKEOFF_ALT": 1,
                "SHOW_FOLLOW_ALT": 0.2,
                "SHOW_OPTIONS": 8,
                "SHOW_ORIGIN_LAT": here.lat,
                "SHOW_ORIGIN_LNG": here.lon,
                "SHOW_ORIENTATION": 0,
                "SHOW_CTRL_RATE": 50,
                "LOG_DISARMED": 0,
                "LOG_FILE_RATEMAX": 500,
                "MOT_SPOOL_TIME": 0.5,
                "SIM_ACC1_RND": 0,
                "SIM_ACC2_RND": 0,
            }
        )
        self.set_parameters(
            {
                "SERIAL0_BAUD": 2000,
                "SCHED_LOOP_RATE": STRESS[self.options.stress].get("HZ", 1000),
                "LOG_FILE_BUFSIZE": 200,
                "SIM_RATE_HZ": 2000,
            }
        )
        if STRESS[self.options.stress].get("VONLY"):
            self.set_parameter("BATT_MONITOR", 3)
        self.reboot_sitl()
        self.wait_ready_to_arm()
        conf = dict(self.options.parameters)
        conf.update(
            MOT_THST_EXPO=0.38,
            MOT_SPIN_MIN=0.15,
            MOT_SPIN_MAX=0.95,
            MOT_SPIN_ARM=0.1,
            MOT_PWM_MIN=1000,
            MOT_PWM_MAX=2000,
            MOT_BAT_VOLT_MAX=0,
            MOT_BAT_VOLT_MIN=0,
            MOT_HOVER_LEARN=0,
            MOT_THST_HOVER=0.345,
            SIM_RATE_HZ=2000,
            SCHED_LOOP_RATE=STRESS[self.options.stress].get("HZ", 1000),
        )
        if STRESS[self.options.stress].get("SAG"):
            conf.update(MOT_BAT_VOLT_MAX=8.4, MOT_BAT_VOLT_MIN=6.6)
        conf.update(
            WP_ACC=5,
            WP_ACC_Z=5,
            WP_JERK=10,
            WP_SPD=5,
            WP_SPD_DN=4,
            WP_SPD_UP=4,
            LAND_SPD_MS=0.5,
            LOG_BITMASK=180223,
            LOG_FILE_RATEMAX=500,
        )
        self.set_parameters(
            conf | {"SIM_SPEEDUP": self.options.speed, "SIM_VICON_FAIL": 1}
        )
        rng = random.Random(self.options.seed % 100)
        bias = 0.03 if self.options.stress == "vision" else 0
        tick = 0
        st = [0.0] * 4
        self.set_message_rate_hz("SIM_STATE", 80)

        def supply(mav, m):
            if m.get_type() != "SIM_STATE":
                return
            if not hasattr(self, "pad"):
                self.pad = (m.lat_int, m.lon_int, m.alt)
            la, lo, pad = self.pad
            n = (m.lat_int - la) * 0.01113195
            e = (m.lon_int - lo) * 0.01113195 * math.cos(math.radians(la * 1.0e-7))
            h = m.alt - pad
            nonlocal tick
            tick += 1
            clk = 1000000000 + tick * 12000
            if bias:
                w0 = 2 * math.pi * 0.4
                dt = 0.012
                for j in (0, 2):
                    st[j + 1] += dt * (
                        -w0 * w0 * st[j] - 0.4 * w0 * st[j + 1]
                    ) + bias * w0 * math.sqrt(0.8 * w0 * dt) * rng.gauss(0, 1)
                    st[j] += dt * st[j + 1]
                n_, e_ = st[0], st[2]
            else:
                n_ = e_ = 0.0
            x = n + n_ + rng.gauss(0, 0.012)
            y = e + e_ + rng.gauss(0, 0.012)
            z = 0.1 + h + rng.gauss(0, 0.018)
            self.mav.mav.vision_position_estimate_send(
                clk, x, y, -z, m.roll, m.pitch, m.yaw
            )
            print(clk, n, e, h, x, y, z, sep=",", file=record)

        with open("sent.csv", "w") as record:
            self.install_message_hook(supply)
            try:
                if self.options.throttle:
                    self.replay_throttle()
                else:
                    self.schedule_drone_show(20)
                    self.wait_armed(timeout=35)
                    self.wait_disarmed(timeout=130)
                Path("logpath.txt").write_text(str(self.current_onboard_log_filepath()))
            finally:
                self.remove_message_hook(supply)
        self.change_mode("STABILIZE")
        self.context_pop()

    def replay_throttle(self):
        """Repeat recorded throttle stick positions in Loiter."""
        with np.load(self.options.throttle) as flight:
            stick = flight["stick"]
        self.set_parameters(
            {
                "RC3_MIN": 988,
                "RC3_MAX": 2011,
                "RC3_TRIM": 988,
                "THR_DZ": 100,
                "PILOT_ACC_Z": 2.5,
                "PILOT_SPD_UP": 2.5,
                "PILOT_SPD_DN": 0,
                "LOIT_OPTIONS": 1,
            }
        )
        self.set_rc(3, 988)
        self.change_mode("LOITER")
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.set_rc(3, 1700)
        self.wait_altitude(1.2, 4, relative=True, timeout=30)
        self.set_rc(3, 1500)
        self.delay_sim_time(8)
        began = self.get_sim_time()
        for offset, pwm in np.column_stack([stick[:, 0] - stick[0, 0], stick[:, 1]]):
            while self.get_sim_time_cached() - began < offset:
                self.assert_receive_message("SIM_STATE")
            self.rc_queue.put({3: int(pwm)})
        self.set_rc(3, 1500)
        self.change_mode("LAND")
        self.wait_disarmed(timeout=60)


def main():
    if (
        os.readlink("/proc/self/ns/net") == os.environ.get("OUTER")
        or not os.environ.get("OUTER")
        or {name for _, name in socket.if_nameindex()} != {"lo"}
    ):
        raise RuntimeError("Run via run.sh with loopback only")
    parser = argparse.ArgumentParser()
    parser.add_argument("binary")
    parser.add_argument("--profile", choices=PROFILES, default="board")
    parser.add_argument("--stress", choices=STRESS, default="nominal")
    parser.add_argument(
        "--seed", type=int, choices=range(1, 100), default=67, metavar="1..99"
    )
    parser.add_argument("--speed", type=int, choices=(1, 2, 3), default=3)
    parser.add_argument(
        "--throttle", type=Path, help="replay the stick of a flight saved by stops.py"
    )
    parser.add_argument(
        "--set", nargs="*", default=[], metavar="NAME=VALUE", help="override gains"
    )
    args = parser.parse_args()
    overrides = {
        name: float(value) for name, value in (item.split("=") for item in args.set)
    }
    args.parameters = parameters(args.profile) | overrides
    Path("case.json").write_text(
        json.dumps(
            {
                "profile": args.profile,
                "seed": args.seed,
                "stress": args.stress,
                "plant": STRESS[args.stress],
                "speed": args.speed,
                "parameters": args.parameters,
            },
            indent=2,
        )
    )
    generate("noise.bin")
    os.environ["BUILDLOGS"] = str(Path.cwd() / "buildlogs")
    Path("buildlogs").mkdir()
    env = dict(os.environ, SEED=str(args.seed), NOISE="1")
    env.update({k: str(v) for k, v in STRESS[args.stress].items()})
    with subprocess.Popen(["./physics"], env=env) as plant:
        try:
            test = GuardedCopter(
                args.binary, logs_dir=os.environ["BUILDLOGS"], speedup=10
            )
            test.options = args
            return test.autotest(
                tests=[Test(test.joint)], allow_skips=False, step_name="Joint"
            )
        finally:
            plant.terminate()


if __name__ == "__main__":
    sys.exit(0 if main() else 1)

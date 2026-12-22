"""Replay recorded Loiter stops through a linear model of the vertical controller.

The model holds the parts of the loop that delay it: the controller and sensor
filters, the 2 Hz throttle filter that AC_PosControl always requests, motor lag
and the slew limiter's cut of acceleration P and D. That cut is an input, either
as logged or fixed, because the limiter also reacts to vibration.
"""

import argparse
import json

import numpy as np
from scipy.interpolate import PchipInterpolator

from stops import GAINS, find, read, settle, summary

DT = 0.001
CLOCK = np.arange(-0.8, 1.5, DT)
THROTTLE_FILTER_HZ = 2
GRAVITY = 9.80665
PLANT = {"hover": 0.345, "motor_lag": 0.0183, "drag": 0.4, "delay": 0.004}


def alpha(hz):
    return 1 - np.exp(-2 * np.pi * hz * DT)


def pilot_demand(flight):
    """Undo the feedback terms so that each stop keeps only the pilot's demand."""
    gain = dict(zip(GAINS, flight["gains"]))
    down = flight["down"]
    position, height, target, speed, accel_target, accel = down[:, 1:].T
    feedback = gain["PSC_D_VEL_P"] * (target - speed) + gain["PSC_D_VEL_FF"] * target
    signals = {
        "position": position,
        "speed": target - gain["PSC_D_POS_P"] * (position - height),
        "accel": accel_target - feedback,
        "height0": height,
        "speed0": speed,
        "accel0": accel,
    }
    stops = np.array(find(flight))
    grid = stops[:, None] + CLOCK

    def sample(t, values):
        return PchipInterpolator(t, values)(grid)

    demand = {name: sample(down[:, 0], x) for name, x in signals.items()}
    demand["scale"] = sample(*flight["dmod"].T)
    return demand


def simulate(demand, gain, scale=None, plant=PLANT):
    """Speed and height of every stop. `scale` replaces the logged limiter cut."""
    thrust = GRAVITY / plant["hover"]
    cut = demand["scale"] if scale is None else np.full_like(demand["scale"], scale)
    height, speed, accel = (demand[k][:, 0] for k in ("height0", "speed0", "accel0"))
    motor = (accel + plant["drag"] * speed) / thrust
    pipe = [motor] * max(1, round(plant["delay"] / DT))
    filtered = motor
    measured = accel
    target = demand["speed"][:, 0] + gain["PSC_D_POS_P"] * (
        demand["position"][:, 0] - height
    )
    speed_error = target - speed
    accel_target = (
        gain["PSC_D_VEL_P"] * speed_error
        + gain["PSC_D_VEL_FF"] * target
        + demand["accel"][:, 0]
    )
    error = accel_target - measured
    slope = np.zeros_like(error)
    integral = (
        motor
        - cut[:, 0] * gain["PSC_D_ACC_P"] * error
        - gain["PSC_D_ACC_FF"] * accel_target
    )
    speeds, heights = np.empty_like(cut), np.empty_like(cut)
    for i in range(len(CLOCK)):
        target = demand["speed"][:, i] + gain["PSC_D_POS_P"] * (
            demand["position"][:, i] - height
        )
        speed_error = speed_error + alpha(gain["PSC_D_VEL_FLTE"]) * (
            target - speed - speed_error
        )
        wanted = (
            gain["PSC_D_VEL_P"] * speed_error
            + gain["PSC_D_VEL_FF"] * target
            + demand["accel"][:, i]
        )
        accel_target = accel_target + alpha(gain["PSC_D_ACC_FLTT"]) * (
            wanted - accel_target
        )
        previous = error
        error = error + alpha(gain["PSC_D_ACC_FLTE"]) * (
            accel_target - measured - error
        )
        slope = slope + alpha(gain["PSC_D_ACC_FLTD"]) * (
            (error - previous) / DT - slope
        )
        integral = integral + gain["PSC_D_ACC_I"] * error * DT
        output = (
            cut[:, i] * (gain["PSC_D_ACC_P"] * error + gain["PSC_D_ACC_D"] * slope)
            + integral
            + gain["PSC_D_ACC_FF"] * accel_target
        )
        filtered = filtered + alpha(THROTTLE_FILTER_HZ) * (output - filtered)
        pipe.append(filtered)
        motor = motor + DT / (plant["motor_lag"] + DT) * (pipe.pop(0) - motor)
        accel = thrust * motor - plant["drag"] * speed
        speed = speed + accel * DT
        height = height + speed * DT
        measured = measured + alpha(gain["INS_ACCEL_FILTER"]) * (accel - measured)
        speeds[:, i], heights[:, i] = speed, height
    return speeds, heights


def response(demand, gain, **options):
    speeds, heights = simulate(demand, gain, **options)
    results = []
    for j in range(len(speeds)):
        moving = demand["speed"][j, CLOCK < -0.25]
        results.append(
            settle(
                CLOCK,
                speeds[j] - demand["speed"][j],
                heights[j] - demand["position"][j],
                np.sign(moving[np.argmax(np.abs(moving))]),
            )
        )
    return summary(results)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("log", help="DataFlash log or flight saved by stops.py")
    parser.add_argument(
        "--scale", type=float, help="fixed limiter scale, 1 for no limiter"
    )
    parser.add_argument(
        "--set", nargs="*", default=[], metavar="NAME=VALUE", help="override gains"
    )
    args = parser.parse_args()
    flight = read(args.log)
    gain = dict(zip(GAINS, flight["gains"]))
    gain |= {name: float(value) for name, value in (x.split("=") for x in args.set)}
    print(json.dumps(response(pilot_demand(flight), gain, scale=args.scale), indent=2))


if __name__ == "__main__":
    main()

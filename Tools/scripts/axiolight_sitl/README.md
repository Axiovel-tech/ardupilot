# Guarded AxioLight RevB SITL

**Hardware verification required before merging the candidate defaults.** Bench
test a guarded RevB and verify the actual loaded parameters, filtering, motor
outputs and safety behavior. Check the inheriting RevB no-baro variant as well.
After bench validation, compare guarded single-aircraft logs for oscillation,
motor temperature, rate tracking, stopping and height response. Record results
and reviewer sign-off before merge. Existing stored settings may override defaults.

## Reproduce a paired trial

Use Linux with Bubblewrap (unprivileged user and network namespaces enabled),
a C compiler, Python 3.10+, NumPy and this checkout's Copter AutoTest dependencies
including pymavlink. Activate the environment first. Provide a trusted AVCopter
SITL binary with GDMB SHOW support. From this directory run

```bash
python3 -m unittest -v test_model
./run.sh "$SITL" /tmp/rates-67 --profile rates --seed 67 --speed 2
./run.sh "$SITL" /tmp/board-67 --profile board --seed 67 --speed 2
```

Each output directory must be new. The runner compiles the JSON physics process
and executes AutoTest in a loopback-only namespace. The center slot is a
simulation fixture. Do not upload it to an aircraft. Keep the output directory
outside this source tree. No ground station, radios or physical vehicles are needed.

The two trials read controller values from the actual [RevB defaults](../../../libraries/AP_HAL_ChibiOS/hwdef/AXIOLIGHT-REVB/defaults.parm).
The board profile uses them unchanged. The rates profile restores D19's previous
outer gains (3.5/.25 horizontal velocity P/D and 7.5 vertical velocity P).
The flown profile also restores the original guarded rates. D19's 7.5 differs
from the earlier board default of 6. The simulation parameters in sitl.parm
fill gaps for settings without explicit board overrides. Navigation, sensors
and motors are configured for this single-vehicle experiment in fly.py.

- Use seeds 67, 83 and 97 for nominal comparisons. Each seed selects a noise
  offset and drives reproducible perturbations. Host scheduling still varies.
- See [profiles.json](profiles.json) for the other parameter overrides.
  Use the same seed and stress setting on each side of a comparison.
- Use `--stress motor` for higher thrust authority and 24 ms motor lag,
  `vibration` for 1.6× gyro and accelerometer vibration, `quiet` for 0.6×
  accelerometer vibration or `vision` for a 0.4 Hz position disturbance.
- Inspect results.json, case.json, inputs.sha256 and the DataFlash log.
  To rescore a run use `python3 score.py OUTPUT_DIR`. The scorer verifies
  loaded parameters, clock coverage, estimator health, show feedforward,
  disarm, log drops and timing. Repeat a timing rejection at lower speed
  in a fresh directory. Preserve rejected attempts.

## Calibration and limits

The plus-frame rigid-body model uses guarded D19 flights 24/26/27. Nominal
roll/pitch authority is 600/580 rad/s² per normalized motor difference,
actuator lag 18.3 ms and hover thrust .345. The physics program adds
velocity-dependent torque, drag and colored disturbances. It injects
vibration into sensor readings separately from the integrated body state.

The compact spectra.npz stores complex three-axis cross-spectral density
matrices from flights 26 and 27. Continuous RATE bridges to post-filter gyro
bursts between 25 and 40 Hz. Accelerometer input uses raw bursts. Synthetic
gyro input compensates for SITL's 134 Hz low-pass. The fitted notches are
already reflected in the spectrum. Changing filters requires a fresh fit.
For an optional refit with the original DataFlash files run

```bash
python3 fit_noise.py --output /tmp/refit.npz "$LOG26" "$LOG27"
```

The packaged fixture is the center GDMB from Guard Check 90
(archive SHA-256 048d3cd29bad55f25d40b70859a5a1482754e36b0f191f68a62603938f637db4).
reference.npz contains the corresponding 50 Hz north/east/up plan in metres.
The scorer compares SIM2 truth with that reference from T+12 to 90 seconds.
Lag is a fitted shift for straight legs. Height RMS is also reported after
removing the mean offset during the T+43 to 53 second vertical sequence.

The study used AVCopter 99383234, a 2 kHz simulated IMU, a 1 kHz scheduler
and 500 Hz RATE logs. Held-out flight 29 ran rate control at about 2.7 kHz.
Simulated derivative RMS reached about 80% of real roll and 91% of real pitch.
The simulator understates actuator spread and missed a real height dip.
It cannot establish thermal margins, flexible guard resonance, radio multipath
or formation behavior. See [the retained study summary](study.csv) for
seed-level comparisons. The proposed velocity gains are at the edge of the
tested range.

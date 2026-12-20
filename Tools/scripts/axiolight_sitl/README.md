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
./run.sh "$SITL" /tmp/base-31 --profile joint_base --seed 31 --speed 1
./run.sh "$SITL" /tmp/board-31 --profile board --seed 31 --speed 1
python3 compare.py /tmp/base-31 /tmp/board-31
```

Each output directory must be new. The runner compiles the JSON physics process
and executes AutoTest in a loopback-only namespace. The center slot is a
simulation fixture. Do not upload it to an aircraft. Keep the output directory
outside this source tree. No ground station, radios or physical vehicles are needed.

The board profile reads the current [RevB defaults](../../../libraries/AP_HAL_ChibiOS/hwdef/AXIOLIGHT-REVB/defaults.parm).
The simulation parameters in sitl.parm fill gaps for settings without explicit
board overrides. Navigation, sensors and motors are configured in fly.py.

## Joint outer-loop study

[joint_gains.csv](joint_gains.csv) freezes the 39 combinations of position P,
velocity PID and FF, and down acceleration PID, FF and D_FF. Prefix the case
name with `joint_` for the runner. `joint_base` is the first PR proposal.
`joint_low` is the selected board configuration. `joint_mix` and `joint_jerk`
differ only in down acceleration D_FF. Some exploratory down velocity P
values exceed the documented 10.0 upper bound. These are simulation cases.

[joint_study.csv](joint_study.csv) records the first timing-qualified log
for each case, rescored with score.py. Use the profile, stress and seed
columns to replay any row. The original screen used nominal seed 67 for
the baseline, three FF controls, 24 combinations of shuffled discrete
levels and 11 refinements. Seven profiles continued to nominal seeds
31, 52 and 79, motor stress on 31, vibration on 52 and vision on 79.
Each stress result is one observation. All seeds use one fitted airframe.
Scheduling can change individual results. The initial study excluded 59 of 140
attempts for timing gaps or dropped log records. The packaged scorer also
requires telemetry through the end of the evaluation window. It rejected
the initial s19 record for missing vision coverage at the end, so the table
uses a new s19 replay. The other 80 logs passed the packaged scorer.
The two extra board and baseline smoke replays are separate from this table.

compare.py divides candidate errors by the same seed and condition's
baseline, weights them by axis and adds penalties for regressions in
stopping, rate tracking, motor spread, hover and vertical output activity.
The joint score averages both axes. Lower is better. Inspect per-metric
results as well, especially when small baseline errors amplify ratios.
The 5–30 and 30–180 Hz columns are RMS of summed PIDA terms over T+12–90 s.
They measure controller activity, not motor vibration. Vertical speed and
acceleration errors compare simulated motion to SHOW references on vertical
legs. Hover offset and standard deviation cover T+12.5–22.5 s.

## Earlier study and stress settings

The [earlier study](study.csv) used seeds 67, 83 and 97. Its historical
board rows now use `joint_base`. Legacy profiles inherit that proposal before
applying [their overrides](profiles.json). The rates profile restores D19's
previous outer gains (3.5/.25 horizontal velocity P/D and 7.5 vertical
velocity P). The flown profile also restores the original guarded rates.
D19's 7.5 differs from the earlier board default of 6.

- Use the same seed and stress setting on each side of a comparison.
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
or formation behavior. Horizontal velocity P is at the upper edge of the
tested range. Compare the larger mid-band output and the hover offset under
motor stress on real hardware before considering a merge.

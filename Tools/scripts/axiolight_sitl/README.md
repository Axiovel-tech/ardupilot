# Guarded AxioLight RevB SITL

**Hardware verification required before merging the candidate defaults.** Bench
test a guarded RevB and verify the actual loaded parameters, filtering, motor
outputs and safety behavior. Check the inheriting RevB no-baro variant as well.
After bench validation, compare guarded single-aircraft logs for oscillation,
motor temperature, rate tracking, stopping and height response. Record results
and reviewer sign-off before merge. Existing stored settings may override defaults.

## Reproduce a paired trial

Use Linux with Bubblewrap (unprivileged user and network namespaces enabled),
a C compiler, Python 3.10+, NumPy, SciPy and this checkout's Copter AutoTest dependencies
including pymavlink. Activate the environment first. Provide a trusted AVCopter
SITL binary with GDMB SHOW support. From this directory run

```bash
python3 -m unittest -v test_model
./run.sh "$SITL" /tmp/base-31 --profile rate_draft --seed 31 --speed 1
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

## Delay-tolerant rate study

[rate_gains.csv](rate_gains.csv) fixes the roll and pitch gains for 13 profiles.
All use the same outer gains as `joint_low`. Add the `rate_` prefix to each case
name. Use `rate_stock` for AVCopter-4.7 rate gains, `rate_draft` for the previous
PR at 75518980da, `rate_i40` for the board's rate gains and `rate_i50` for the
higher-I alternative. The stock comparison changes only roll and pitch rates.

[rate_study.csv](rate_study.csv) contains 164 runs including sustained
oscillations. Replay any row using its profile, stress, seed and speed.
Four attempts with telemetry gaps were repeated at lower speed. If disk
latency interrupts simulated time, place the output in a fresh directory
on an executable tmpfs with enough space and copy the results back afterwards.

```bash
./run.sh "$SITL" /tmp/draft-61 --profile rate_draft --stress h18 --seed 61 --speed 1
./run.sh "$SITL" /tmp/i40-61 --profile rate_i40 --stress h18 --seed 61 --speed 1
```

The nominal rate error over seeds 61, 73 and 92 averaged 8.79, 5.95, 4.98
and 4.39 degrees/s RMS for stock, draft, i40 and i50 respectively. At 400 Hz
and 22 ms extra delay, i40 showed a growing 7 Hz peak. At 24 ms on seed 61
both i40 and i50 oscillated severely. In the 1 kHz 24 ms probe i40 had
5.88 degrees/s body motion versus 8.12 for i50. This tradeoff motivates
i40 for bench evaluation. The injected delays are simulation probes.
They cannot establish hardware operating limits.

- `delayNN` and `hNN` insert NN milliseconds before motor lag at 1 kHz and
  400 Hz respectively. `hz400` changes the scheduler alone.
- `tough` and `tough12` combine the motor and vibration cases with 8 and
  12 ms of delay. `h15strong` uses 15 ms at 400 Hz. `weakDist` uses reduced
  authority, 24 ms motor lag, 8 ms added delay and triple disturbance
  amplitude at 400 Hz.
- `combined2` models 2S voltage sag with compensation, 0.88 thrust scale,
  0.48 expo, 24 ms lag and 4 ms added delay. The voltage curve is synthetic.
  revb_battery.parm is a simulation-only fixture with battery actions disabled.
- `motion5_100` and `peakHz` use the central 70 seconds of active noiseless
  body rates in imu.csv. The plant samples every third 2 kHz step. `rpOutput`
  is 10–100 Hz roll/pitch controller RMS. `attErr` is attitude RMS in degrees,
  `targetRMS` and `rate99` are desired RMS and p99 rate error in degrees/s,
  `maxI` is the peak absolute integral contribution and `pwmSpan` the peak
  instantaneous motor spread in microseconds.

To repeat the linear screen, run rate_screen.py from a scratch directory.
It writes rank-R.csv and rank-P.csv there. The included rate_inputs.npz
freezes the upstream replay errors and vibration estimates for 19,440
combinations per axis, plus fitted plant coefficients. The script tests
six plant assumptions. It weights balanced replay error, worst replay error,
relative drive noise and relative peak sensitivity at 8 ms by 55%, 15%,
20% and 10%. Predicted margins guide selection only. Seed 23 screened
closed-loop alternatives, including higher I beyond the initial grid.
Seeds 61 and 92 compared finalists and seed 73 added disturbance and nominal
checks. Seeds shift a shared vibration trace and vary disturbances. These
are exploratory comparisons on a single simulated aircraft.

## Vertical stops in Loiter

`--throttle` replays recorded stick positions instead of flying the show, and
stops.py measures how climb speed settles after each stop. It reads DataFlash
logs of aircraft and simulator alike, so both are scored the same way.

```bash
./run.sh "$SITL" /tmp/stops-31 --stress flown --seed 31 --speed 3 \
    --throttle "$PWD/loiter_stops.npz"
python3 stops.py "$LOG"
python3 vertical_model.py loiter_stops.npz --scale 1
```

Two parts of ArduPilot delay the vertical loop and make it ring after a stop:

- `PSC_D_ACC_SMAX` scales acceleration P and D down when their output moves
  fast. Vibration alone holds the scale near 0.6 in hover at 0.08. A stop
  drops it to about 0.2. I and FF keep their full gain.
- AC_PosControl always requests a 2 Hz filter on throttle, which adds a lag of
  80 ms. No parameter changes it.

vertical_model.py contains both. With the simulator's plant constants and the
logged scale it reproduces the recorded stops without fitting. Removing either
part removes the ringing. The model cannot predict the scale itself, which
also depends on vibration. Use SITL for that.

The board turns the limiter off and lowers acceleration P. Add `--profile
rate_i40` for the gains with the limiter. All study profiles keep it at 0.08.

Median swings of climb speed past the target after a stop, in mm/s:

| Gains | Source | Stops | First | Second | Third |
|---|---|---:|---:|---:|---:|
| SMAX 0.08, P 0.055 | D19 flight, used for calibration | 6 | 140 | 81 | 33 |
| | SITL `flown`, 3 seeds | 21 | 146 | 79 | 36 |
| SMAX 0, P 0.040 | D19 Loiter flight, not used for calibration | 4 | 60 | 9 | -3 |
| | D19 second Loiter flight | 3 | 65 | 17 | 1 |
| | SITL `flown`, 3 seeds | 21 | 65 | 4 | 0 |

`flown` adds 8 ms of command delay and 1.7 times the accelerometer vibration at
400 Hz. Both were chosen to match the first row. With `hz400` alone the ringing
is too mild (110, 41, 10). The delay is an effective value for the vertical
axis. It is not a measurement of any single component and has not been checked
against roll and pitch. [vertical_study.csv](vertical_study.csv) lists the runs.

## Joint outer-loop study

[joint_gains.csv](joint_gains.csv) freezes the 39 combinations of position P,
velocity PID and FF, and down acceleration PID, FF and D_FF. Prefix the case
name with `joint_` for the runner. `joint_base` is the first PR proposal.
`joint_low` freezes the selected outer gains with the previous rate gains. `joint_mix` and `joint_jerk`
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

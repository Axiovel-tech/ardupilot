# Axiovel CI

This fork does not run upstream ArduPilot's CI. Every inherited workflow
(including `pre-commit` and `test_branch_conventions`) runs only by manual
`workflow_dispatch`; re-enable a trigger only when the fork starts depending on
that target again. Two Axiovel workflows run on their own:

| Workflow | Runs on | Jobs |
|---|---|---|
| `axiovel_copter_autotest.yml` (*Axiovel Copter autotest*) | a pull request whose **base** branch matches `AVCopter*` or `AVCopter/**`, from a branch of this repository (fork PRs are skipped) | `Copter SITL smoke`: `build.Copter` and these autotests (`ArmFeatures`, `SetHome`, `InitialMode`, `LoiterToAlt`, `VisionPosition`, `TagLog`, `MAV_CMD_CONDITION_YAW`, `DroneShowTakeoffTimes`, `DroneShowGdmb`, `DroneShowFollowFromPad`, `DroneShowShutdownBlackout`, `AxioLightFrameModels`), then `Tools/scripts/show_schedule_sitl.py` and the unit tests `test_taglog`, `test_gdmb`, `test_sdcard_ota`, `test_jitter_correction`, `test_baro_bmp581`, `test_mavlink_receive`, `test_mavlink_frame_reads` and `test_sim_aircraft_ground`. `AxioLight Copter build`: compiles AXIOLIGHT-REVA, REVB and REVB-NOBARO. |
| `axiovel_sitl_artifact.yml` (*Axiovel SITL artifact*) | a push to a branch matching `AVCopter*` or `AVCopter/**`, so every merge | Publishes the Copter SITL binary as `sitl-copter`, and the REVB and REVB-NOBARO application (`.apj`), the REVB bootloader and the combined provisioning `.hex` as `axiolight-revb-*` artifacts, each with a `manifest.json` (git SHA, board, SHA-256), kept 30 days. |

AxioStack's `tooling/stack artifact fetch` installs `sitl-copter` from the run
of *Axiovel SITL artifact* at the pinned SHA, and finds it by that workflow
name (`ci_workflow` in AxioStack's `repos.yaml`): renaming the workflow is a
coordinated change with AxioStack.

## What CI does not test

- Whether real shows load. `DroneShowTakeoffTimes` loads a handful of generated
  shows and flies one; how the firmware reads a file depends on its numbers, so every drone
  of a real show has to be loaded too (axio-showkit's `showkit loadcheck`).
- SHOW mode is flown with one show file only. `DroneShowGdmb` flies a certified `.gdmb` from
  the show slot to the landing (the show identity, feed-forward, the desired
  path against the design, and tracking within 0.3 m p95).
  `DroneShowFollowFromPad` takes off following the show from the pad
  (`SHOW_FOLLOW_ALT`): on time, with a sunken height estimate, armed late,
  and with too little thrust. The simulator has no ground effect, so this
  does not show how smoothly a real drone leaves the pad. Not run:
  `DroneShowTakeoffPadSink`, the show-slot and schedule scripts, and the
  `.gdmb` SITL comparison.
- The AxioLight frame models through `AxioLightFrameModels` only: the standard
  and the bare model hover at the rotor speed and fly with the forward and
  sideways drag their frame files state. Not checked: the rotor speed lag,
  the rotor torque, the tilt-back moment, the other five frame files, and
  how close any of it is to the real drones (axio-fleet
  `investigations/2026-12-15-sitl-physics-match`).
- No other Axiovel autotest (`ExtNavClockReset`, `VirtualCompass*`), and no
  bootloader or SD-card update test; the bootloader is only compiled, on push.

Run these yourself; [AXIOVEL.md](../AXIOVEL.md) lists them.

## Runner

Both workflows run on the self-hosted runner labelled `self-hosted`, `Linux`,
`X64`, `axio-sitl`, in the `ardupilot/ardupilot-dev-base` and
`ardupilot-dev-chibios` `v0.1.3` images, capped at 2 CPUs and 6 GB per job.

# Rotary calibration update

Baseline: `moonlight_motor_integrated_src.zip` with `watchtower_gravity_update.zip` applied. Live GitHub branch could not be retrieved, so compare this overlay with any subsequent local edits before replacing files. No unrelated lighting or MoonLive files are included.

## Controls

- `gearRatio` (positive decimal text, default `1`): reduction factor applied to the configured `degreesPerTurn`. For a normal 10:1 reduction, use `degreesPerTurn=360`, `gearRatio=10`. Enter `10`, not `10:1`.
- `invertDirection` (persistent boolean, default `false`): invert the electrical DIR level on both RMT and MCPWM. Does not change the signs of logical coordinates, pulse feedback or movement completion.
- `effectiveDegreesPerTurn` (read-only): `degreesPerTurn / gearRatio`. Invalid values display `--` and prevent the driver from being ready.

Existing configurations are unchanged with the new defaults. If reduction was already encoded in degreesPerTurn (e.g. 36), either keep it at 36 and gearRatio at 1, or change both to 360 and 10. Do not apply the reduction twice. Decimal ratios are supported. Any effective calibration or polarity change invalidates the existing reference on prepare; after changing settings, manually re-reference the axis before physical positioning. A no-op prepare or equivalent calibration does not invalidate a reference by itself. Motion-time configuration locks remain active. Stop the Watchtower before changing settings. Pending calibration/polarity changes prevent moves via the driver until prepare completes.

For a 200-full-step motor with 16 microsteps and a 10:1 gearbox, one output turn needs 32,000 steps. 90 degrees needs 8,000 steps. Higher gear ratios also increase the required pulse rate for a given physical speed and acceleration; reduce maxSpeedMmPerSec (degrees/s for rotary) if necessary to remain within the existing backend limits (RMT 50,000 steps/s; MCPWM 10,000 steps/s).

## Installation and tests

Extract the overlay at the repository root, review the diff, and build with the existing ESP-IDF project. No new module registration or CMake changes.

`bash src/tests/run_motor_smoke.sh` passed on the native host: 32 planner cases and 24 PASS lines, including 2 syntax checks. See ROTARY_CALIBRATION_TEST_RESULTS.txt. The motor backends are simulated in this test, so the real GPIO levels, ESP-IDF compilation and mechanical response have not been verified here.

On hardware, start with safe speeds and clear travel. Test each backend independently: reference at a known orientation, cue +90 degrees, confirm the expected movement and feedback, stop, toggle invertDirection, re-reference, cue +90 degrees again, and confirm the physical movement reversed but the logical position still increases. Verify negative travel as well. If the driver is owned by a kinematics layer, stop and unassign it for individual cue tests, then restore its assignment. Check that the normal clock and Gravity behave correctly with the corrected direction and gear calibration.

End-switch GPIO handling and homing are intentionally not included. They are the next development step.

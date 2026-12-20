# Watchtower: scripted Gravity mode

Based on `moonlight_motor_integrated_src.zip`. Overlay the `src` files onto that integration. The later ESP32 executable-memory and LCD_CAM fixes are not overwritten. No new module registration, build sources, framework changes or backend changes are required.

## Install and try

1. Apply the three motor headers. The two test files update the existing native regression harness. Build and flash with the same ESP-IDF configuration that already runs MoonLive scripts.
2. Stop the Watchtower. Confirm the three axes are referenced continuous rotary layouts, the hour/minute drivers are in positions 0/1 and positive angles use the clockwise convention from the front. Set conservative mechanical speed/acceleration limits before the first test.
3. In the Watchtower `gravityScript` file picker, create `Gravity.mls` from the supplied template, or copy the example to the device's `/moonlive/Gravity.mls` and select that file. The `.mls` extension intentionally reuses the existing script picker/loader; do not add a separate MoonLiveService module for this script. The file-picker workflow itself has not been tested on hardware.
4. Check the module's script compile status. Press `gravity`. The existing mode transition stops tracked movements before either hand starts swinging. The dial remains at its post-stop angle. When both hands settle the status reads `Gravity: settled`.
5. Press `normal` to return to the current time, `crazy` for the existing animation or `stop` to hold position without restarting. `abort` retains the existing reference invalidation behavior for actively aborted axes. The internal clock continues advancing, including in Gravity mode. Pressing `syncTime` while in Gravity changes the time source but does not interrupt the effect.

| Control | Default | Meaning |
| --- | ---: | --- |
| gravityScript | empty | select Gravity.mls; no script means no new motion |
| gravityCenterDeg | 180 | absolute tower-relative downward direction, degrees clockwise from 12 |
| gravityDamping | 72 | amplitude retained per half swing, percent (10–90); higher means less damping |
| gravityHourMs | 1800 | nominal duration of an hour-hand half swing, ms |
| gravityMinuteMs | 2400 | nominal duration of a minute-hand half swing, ms |
| gravity | button | start/restart the effect; never stored as an enabled motion mode |

Gravity latches the nearest equivalent unwrapped bottom per hand when it enters the mode. It never uses shortest-path targeting for the subsequent swings; otherwise a large drop from the top might travel over the top instead of crossing the bottom. Changing the center while settled takes effect the next time Gravity is started. Settings are subject to the existing motion-time configuration lock. Editing the selected script stops the Gravity performance before installing the new program; it does not restart automatically. Edits to unrelated lighting scripts do not stop Gravity.

## Script interface

The host supplies read-only integer variables:

- `axis`: 0 hour, 1 minute (the dial is not commanded).
- `displacement`: measured/estimated offset from the latched bottom, in signed centidegrees (-18000..18000).
- `damping`: amplitude retention percent.
- `hourHalfMs`, `minuteHalfMs`: requested nominal half-swing durations in milliseconds.
- `swingIndex`: zero-based per-hand index.

The script must export `int nextAngle()` (signed centidegrees relative to the latched bottom) and `int swingMs()` (250..10000 ms). The native host rejects out-of-range or non-damping turning points: each nonzero target must have the opposite sign and strictly smaller magnitude than the incoming displacement. Returning zero requests settlement at the bottom. The host stops within half a motor step and allows at most 64 moves per hand. The example uses a 1.5-degree cutoff to request its final move to zero.

The two hands schedule independently. The native bridge uses the existing finite trajectory planner and caps cruise speed, acceleration and deceleration by the registered axis limits. The profile uses a triangular approximation (`v=2*d/T`, `a=4*d/T^2`), with backend minimum step frequencies and configured emergency braking retained. Actual durations depend on limits, acceleration, start frequency, quantization and scheduler/backend timing. It is not a continuous nonlinear pendulum solver; the first drop from the exact top chooses one direction deterministically. This is commanded motion, not physical free-fall. No motor pins, raw motion commands or GPIO builtins are supplied by this binding. The ordinary MoonLive engine still runs trusted native scripts, not a sandbox for untrusted code. Script-declared UI controls are not exposed in this initial binding; parameters are the native Watchtower controls above.

## Verification

Run `bash src/tests/run_motor_smoke.sh` on a Linux host with a supported native MoonLive emitter. The integration harness now compiles and executes the actual MoonLive script using the x86-64 JIT, mocked filesystem and simulated stepper backends. See `GRAVITY_TEST_RESULTS.txt`. Existing 32 planner cases and integration tests passed. The added cases cover signed turning points and periods, rejected direct GPIO calls, capped profiles, first falls greater than 180 degrees, settlement, stationary dial, return to normal during motion, reload, invalid script/target, unavailable executable memory and explicit stop. Full ESP-IDF compilation, browser file-picker operation, real pulse timing and mechanical swing quality still require verification on the ESP32-S3.

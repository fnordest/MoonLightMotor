# ScriptProgram

Add a `ScriptProgram` child under either Watchtower or MasterSlave. The module is registered by `registerMotorModuleTypes()`. No additional CMake sources, framework roles or configuration migration are required. The update is based on the integrated source archive plus overlays through `masterslave_motor_programs_update.zip`; merge with any newer local changes.

## Install and try

Extract the ZIP into the repository root, build and flash with the existing ESP-IDF project. Create a script using the `motionScript` file picker (its new-file template is Sweep), or upload `examples/moonlive/Sweep.mls` to `/moonlive/Sweep.mls` and select it. Use referenced axes; MasterSlave must also be aligned, and other controllers sharing its layer must be disabled. Set conservative hardware speed and acceleration limits, start explicitly, and keep Stop/Abort accessible. No automatic start after reboot. Use trusted scripts only.

The Sweep sample alternates signed 30-degree rotary moves or 3-mm linear moves, six per logical axis, at 20% speed. The rotary axes move independently, with the minute hand initially moving in the opposite direction. MasterSlave exposes one master axis and derives the coordinated slave target. ScriptProgram naturally finishes when all logical axes settle, or at the optional time limit. Watchtower resumes normal tracking if synchronized; MasterSlave stops. Setting the time limit to zero disables the timer but does not disable natural completion.

## Script ABI

Scripts implement three parameterless integer functions. The host writes all eight read-only variables before `nextDelta()`, then calls `moveMs()` if the delta is nonzero, and `moveSpeed()` only for a speed-based move. Every call uses the same snapshot. No direct driver or GPIO commands are provided.

| Variable | Meaning |
|---|---|
| `axis` | 0 master on MasterSlave; 0 hour, 1 minute, 2 dial on Watchtower |
| `axisCount` | 1 or 3 |
| `linear` | 1 for MasterSlave, 0 for Watchtower |
| `position` | Current logical position, signed hundredths of a mm, or normalized hundredths of a degree (0–35999) |
| `minDelta` | Most negative permissible relative request, in hundredths of the logical unit |
| `maxDelta` | Most positive permissible relative request, in hundredths of the logical unit |
| `moveIndex` | Per-axis number of accepted moves since program start, starts at 0 |
| `elapsedMs` | Monotonic milliseconds since program actually began, saturated at INT32_MAX |

`nextDelta()` returns a signed displacement in hundredths (e.g. 3000 is 30 degrees on Watchtower, 300 is 3 mm on MasterSlave). Zero settles the axis for this run; it is **not** a temporary wait. A nonzero request outside `minDelta`..`maxDelta` is rejected, not silently clipped. Rotary commands use the actual unwrapped position internally, so ±36000 deliberately commands a full turn if enabled. A sub-step movement is rejected rather than repeatedly retried. Linear bounds intersect the configured per-move cap and the master/slave common travel range, conservatively rounded to centi-units. The native host independently checks each resulting target and profile.

`moveMs()` returns 0 for the existing acceleration/cruise profile, or 250..10000 for a timed harmonic move. It is a desired duration, not a deadline: acceleration and velocity limits and minimum pulse frequencies may alter timing. `moveSpeed()` returns 1..100 for ordinary moves as a percentage of the native capability, subject to the backend's minimum speed. It is ignored for timed moves. Keep all three function definitions present even when one is unused. E.g. `int moveMs() { return 1800; }` selects a harmonic movement. Standard MoonLive arithmetic, math, random and print builtins are available; use `mod(a,b)` and `div(a,b)` instead of `%` and `/`. This binding does not expose script-defined UI controls or direct hardware access. Persistent script member variables are shared across logical axes and can retain values across starts until recompile/release; use `moveIndex` for per-run sequencing.

## Native settings

| Control | Default | Range |
|---|---:|---|
| `scriptMaxDegrees` (rotary) | 90 | 1–3600 degrees per move |
| `scriptMaxMm` (linear) | 10 | 1–10000 mm per move |
| `scriptPauseMs` | 200 | 0–5000 milliseconds after each completed move |
| `scriptDurationSec` | 20 | 0–3600 seconds, 0 disables time limit |

The host enforces calibration, references, motion IDs, end-switch handling, configuration protection and coordinated profiles. Settings are locked while any motor program is active, including pauses. Editing the selected script requests a controlled stop before recompilation; restart explicitly. An unrelated script file edit does not request interruption. Invalid script returns or impossible native movements fault/stop the program via its existing host. The last accepted, quantized displacement and requested timing/speed are displayed in collapsible diagnostic sections. Tab selection alone never starts a program.

## Verification and limitations

Native regression tests use the real x86-64 MoonLive compiler and runtime with simulated motor backends and GPIOs. Browser tests use Chromium and mocked HTTP responses. The complete results are included. Run `bash src/tests/run_motor_smoke.sh` and `python src/tests/watchtower_ui_smoke.py` (Playwright and Chromium required). Full ESP-IDF compilation, Xtensa script execution and mechanical testing remain to be done on hardware. The MoonLive runtime executes trusted native code, not a security sandbox; output validation cannot contain a non-returning or faulty script. No claim of safety-rated motion protection is made. This is a finite per-axis move generator, not a multi-axis trajectory queue, and scripts cannot request simultaneous time-aligned Watchtower moves or look at another axis's position. MasterSlave keeps its existing coordination. No remote repository changes were made.

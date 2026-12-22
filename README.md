# MoonLightMotor

**Light, motion and kinetic installations on ESP32-S3.**

MoonLightMotor is an extension of [MoonLight](https://github.com/MoonModules/MoonLight) that adds stepper motor control and multi-axis kinematics to its modular LED and DMX lighting framework. Motors, lighting and their controllers share the same module tree, web interface, configuration and scheduler.

The goal is to support kinetic light installations, moving sculptures, mechanical displays and synchronized mechanisms without creating a separate motor-control application.

> **Development status (2026-12-22):** The motor extension runs on ESP32-S3 with ESP-IDF 6.1 and the MoonLight development source tree following the 7.0 release. The migrated firmware, simultaneous MoonLive lighting scripts and motor operation, the Watchtower Gravity effect, child MotorPrograms and ScriptProgram execution have been tested successfully on hardware. The pre-migration watchtower completed a 12-hour hardware run without reported errors. Homing, refined harmonic profiles, shared MasterSlave programs and live control-surface button assignments have native regression coverage; detailed hardware verification of these individual features remains a separate task.

## Motor features

| Area | Features |
| --- | --- |
| Motor drivers | STEP/DIR control using RMT or MCPWM; PCNT pulse counting; configurable microsteps, steps per revolution, speed and acceleration |
| Motion planning | Finite and continuous step-space movements, conventional and harmonic velocity profiles, live cruise-speed changes, controlled stop and abort |
| Physical layouts | Linear axes in millimetres; restricted or continuous rotary axes in degrees; fractional rotary gear ratio, direction inversion and software travel limits |
| Position management | Manual referencing, independent automatic homing, position validity, persistent snapshots and idle service-position rebasing for continuous rotary axes |
| Physical switches | Configurable minimum/maximum limits, continuous rotary index, input polarity and pull resistors, directional blocking and active-motion abort |
| Motor effects | Jog and run effects with exclusive driver assignments |
| Kinematics | Two-axis MasterSlave coupling, coordinated motion profiles, manual resynchronization and three-axis Watchtower control |
| Motor programs | Reusable CrazyProgram, GravityProgram and ScriptProgram children of Watchtower and MasterSlave; explicit activation and controlled transitions |
| Motor scripting | MoonLive turning-point and timing scripts for Gravity, plus custom finite-move sequences using ScriptProgram; native execution with limits and ownership checks |
| User interface | Nested program tabs, collapsible control groups, minimizable script editor, live command buttons assignable to ControlModule switches |
| Framework integration | Module ownership, motion-time configuration protection, reference updates on rename and lifecycle-aware hardware cleanup |

PCNT monitors generated step pulses, not actual shaft position. Encoder-based mechanical feedback is not implemented. Physical limit detection is scheduler-polled software protection, not a safety-rated hardware stop. Homing is currently performed on one independent, unassigned driver at a time.

## Architecture

The motor extension follows MoonLight's existing module architecture. Physical calibration, pulse generation, motion planning and application-specific kinematics are kept separate.

```text
Motor effects / kinematics controllers ← MotorProgram move requests
                 │
         MotorDriverBase
          │             │
   Physical layout   MotorService
                         │
                    MotionPlanner
                         │
                  RMT or MCPWM
                         │
                 STEP/DIR + PCNT
```

The motor domain is primarily implemented in [`src/motor/`](src/motor/), with a small set of framework integration hooks and shared motion services. The same motion interfaces are used for linear and rotary mechanisms and for both hardware backends.

### Module tree

With motor support enabled, these roots and the motor service are created at startup. The indented motor modules below are configurable types, not automatically created axes.

```text
Services
└── MotorService
MotorLayout
├── LinearMotorLayout
├── RotaryLayout
├── MSLayout
└── ClockLayout
MotorDrivers
├── MotorDriver          (RMT)
└── McpwmMotorDriver     (MCPWM)
MotorEffects
└── MotorLayer
    ├── JogEffect
    └── RunEffect
Kinematics
└── KinLayer
    ├── MasterSlave
    │   ├── CrazyProgram
    │   ├── GravityProgram
    │   └── ScriptProgram
    └── Watchtower
        ├── CrazyProgram
        ├── GravityProgram
        └── ScriptProgram
```

## Build and installation

The motor extension currently targets **ESP32-S3 with ESP-IDF 6.1**. Other MoonLight platforms remain supported by the upstream project, but motor support on those platforms has not been validated.

Use a complete checkout of this fork, including its ESP32 project and build assets:

```sh
git clone https://github.com/fnordest/MoonLightMotor.git
cd MoonLightMotor/esp32
```

Activate your ESP-IDF 6.1 environment and use the project's ESP32-S3 configuration. The motor build uses `src/motor/sources.cmake` and the compile definition `MM_ENABLE_MOTORS=1`. See [Motor integration](MOTOR_INTEGRATION.md) for the CMake additions if they are not yet present in your checkout.

```sh
idf.py reconfigure
idf.py build
idf.py -p /dev/ttyACM0 flash monitor
```

Adjust the serial port for your hardware. The upstream MoonLight web installer and release binaries are not motor-enabled builds of this fork.

**Flash capacity:** The integrated firmware exceeded the original 1,856 KiB OTA slots (the observed binary was approximately 2.4 MiB). Use an appropriate partition table for your actual flash capacity. An 8 MiB or larger device with sufficiently large OTA slots is recommended; a 4 MiB device can use a suitably sized single application partition at the cost of standard dual-slot OTA updates. Back up configuration data before changing partitions and flash the complete image set, not just the application.

The ESP-IDF 6.1 compatibility changes also cover executable heap allocation and the ESP32-S3 LCD_CAM/GDMA APIs. MoonLive native script execution requires executable heap memory. Lighting scripts have been verified during motor operation, and scripted motor programs have also been tested on hardware. Builds that prohibit executable heap memory retain ordinary compiled motor and lighting control but cannot execute native MoonLive scripts. Use trusted scripts only; MoonLive is not a security sandbox.

## Getting started with a motor

1. Connect an appropriate external STEP/DIR driver and motor. Use a suitable power supply, current limit, common signal reference where required, and GPIOs that do not conflict with other peripherals. Keep the mechanism safe during initial testing.
2. In `MotorLayout`, create a `LinearMotorLayout` or `RotaryLayout`. Set the physical travel/limits and `mmPerTurn` or `degreesPerTurn`. For rotary axes, configure `gearRatio` and `invertDirection` as needed (see below).
3. In `MotorDrivers`, create a `MotorDriver` (RMT) or `McpwmMotorDriver` (MCPWM). Assign the physical layout, STEP/DIR pins, `microsteps`, `fullStepsPerRevolution`, maximum speed and acceleration.
4. With the motor stationary, align it to a known physical position, enter `referencePositionMm` and use `setReference`. Alternatively, configure a physical reference switch and use `home` as described below. Saved positions are restored as unconfirmed, not automatically trusted.
5. Set a conservative speed and target, then use `cue` to test a small movement. Verify direction, distance, stop and abort before increasing travel or speed.
6. For automated movement, assign the driver to a motor effect layer or a kinematics layer. Avoid competing assignments.

The driver retains legacy control names such as `targetPositionMm` and `speedMmPerSec` for configuration compatibility. With a rotary layout these values represent degrees and degrees per second, respectively; the `physicalUnits` field identifies the active units.

### Rotary calibration

| Control | Default | Description |
| --- | ---: | --- |
| `degreesPerTurn` | 360 | Base angular travel before applying the reduction factor |
| `gearRatio` | 1 | Positive decimal reduction factor (motor turns per output turn for a 360° base) |
| `invertDirection` | false | Persistent toggle reversing the electrical DIR level on either backend |
| `effectiveDegreesPerTurn` | read-only | `degreesPerTurn / gearRatio` |

For a 200-full-step motor with 16 microsteps and a 10:1 gearbox, use `degreesPerTurn=360` and `gearRatio=10`: one output revolution takes 32,000 steps. Enter the ratio as a number (e.g. `2.5`), not `10:1`. Existing configurations that encode reduction directly in `degreesPerTurn` remain valid with `gearRatio=1`; do not apply the reduction twice.

Direction inversion preserves logical coordinate signs and pulse feedback. Changes to effective calibration or polarity invalidate the reference. Re-reference or home the motor before resuming physical positioning. Account for the higher pulse frequency required by geared axes when setting speed and acceleration. See [rotary calibration notes](ROTARY_CALIBRATION_UPDATE.md).

### End switches and homing

Physical switches belong to the layout; search parameters and the `home` command belong to the motor driver. All switch pins default to `-1` (not configured), so existing installations without switches retain their behavior.

| Layout control | Purpose |
| --- | --- |
| `minEndSwitchPin`, `maxEndSwitchPin` | Negative and positive logical limits for linear and restricted rotary axes |
| `indexSwitchPin` | Reference input for continuous rotary axes; ignored as a stop condition during ordinary rotation |
| `endSwitchPolarity` | Active low (default) or active high |
| `endSwitchPull` | Auto (default), pull-up, pull-down or external bias |
| `minEndSwitch`, `maxEndSwitch`, `indexSwitch` | Read-only sampled switch status where supported |

The MotorService configures the inputs with the motor registration. Duplicate pins among registered motors, including STEP and DIR, are rejected; conflicts with other MoonLight subsystems still need to be checked against the board pinout. Changing effective switch configuration requires re-registration and invalidates the reference.

For a normally open switch connected to ground, select active low and pull-up. For a normally closed switch connected to ground, select active high and **explicit pull-up** so an open wire is interpreted as active. Use 3.3 V-compatible inputs and suitable external bias and noise conditioning. Verify the status before moving.

An asserted travel limit blocks motion towards that limit but permits retreat. Both limits active or invalid input block motion in either direction. A directional limit hit during movement requests a backend abort and invalidates the position reference; coordinated controllers stop their peers through the existing fault handling. A continuous rotary index does not interrupt normal rotation.

#### Homing settings

| Driver control | Default | Description |
| --- | --- | --- |
| `homeDirection` | Negative | Search towards the selected limit, or either direction towards a rotary index |
| `homePosition` | auto | Coordinate assigned after successful homing |
| `homeSearchDistance` | auto | Maximum initial search distance |
| `homeBackoffDistance` | 2 | Fixed backoff distance |
| `homeFastSpeed` | 10 | Initial search speed |
| `homeSlowSpeed` | 5 | Backoff and final approach speed |
| `home` | Button | Confirmed homing request |
| `referenceResult` | Read-only | Homing phase/result or reference error |

Distances and speeds are in mm and mm/s or degrees and degrees/s according to the layout. Automatic values assume the following geometry:

| Layout | Home coordinate | Search distance |
| --- | --- | --- |
| Linear | ± half physical travel | Full physical travel |
| Restricted rotary | Configured minimum or maximum angle | Angular travel range |
| Continuous rotary | 0° | 360° |

Override these values to match the actual switch location and safe search travel. Fast and slow speeds must fit the registered motor limits, with slow below fast. The current backend minimum pulse frequencies are 32 steps/s for RMT and 16 steps/s for MCPWM.

To home an axis:

1. Stop the owning controller and unassign its driver. Verify the switch, travel clearance and logical search direction at low speed.
2. Set the homing parameters and press `home`. The nonblocking search runs over a bounded distance. If the switch is already active, the initial search is skipped.
3. The first switch assertion stops the search. After a stable assertion, the motor backs off by the configured distance and waits for stable release.
4. A slower approach (bounded to twice the backoff distance) finds the switch again. The final qualified assertion assigns `homePosition` at the stopped location.
5. Check `referenceResult` and the referenced position before reassigning the driver to a controller.

Switch-state qualification uses 30 ms of stable samples with a 500 ms timeout. Each movement leg has a 120-second guard. Missing or stuck switches, wrong-limit hits, faults, stop or abort leave the position unreferenced once homing has begun. Configuration remains locked during homing, including stationary phases. There is no automatic retry or power-up movement.

**Safety:** raw limit detection is polled by MotorService; stopping latency and overtravel depend on scheduler and backend timing. Homing references the stopped physical location, not the exact electrical edge. Allow sufficient clearance and use independent hardware protection. See [end-switch and homing notes](MOTOR_HOMING_UPDATE.md) for implementation details and limitations.

### MasterSlave

Create an `MSLayout`, set its ratio and offset, and assign it to a `KinLayer` containing `MasterSlave`. Assign two distinct, referenced linear motor drivers. Coordinated finite movements use proportional motion profiles; `resync` can align the slave to the master while stationary. Negative ratios support opposite directions.

Programs see one logical master axis in millimetres. MasterSlave derives the slave target as `slave = ratio * master + offset`. The `commonTravelMm` display is the intersection of the master's soft limits and the inverse-transformed slave limits, including step margins. A program's moves are executed using synchronized profiles; incompatible moves are rejected rather than intentionally desynchronizing the axes. Both axes must be referenced and aligned before starting a program. Disable other controllers under the same `KinLayer`.

### Watchtower

Watchtower is a three-axis mechanical clock with independent hour hand, minute hand and rotating dial. Normal operation shows the manually synchronized time, with the dial parked at zero and independent angular corrections for the hands. Add motion programs as child modules to run kinetic performances. Press `normal` to stop the selected program and restore the clock using shortest-path angular repositioning without unwinding previous turns.

Create three continuous `RotaryLayout` instances and three assigned drivers. Reference all axes at the 12 o'clock position, with positive rotation clockwise viewed from the front. Use `invertDirection` to correct electrical direction if needed. Index homing can establish these references before assigning the axes to Watchtower. Create a `ClockLayout`, select it in a `KinLayer`, and assign the drivers in this order:

| Selector | Axis |
| --- | --- |
| `masterDriver` | Hour hand |
| `slaveDriver` | Minute hand |
| `thirdDriver` | Dial |

Add a `Watchtower` controller. Set `hours` and `minutes`, then press `syncTime` to begin normal operation. The clock uses monotonic elapsed time and keeps advancing during programs and stops. Synchronization is manual after reboot; NTP and local-time integration are planned. Continuous rotary positions are checkpointed at reduced frequency (five minutes per axis when eligible) to reduce flash wear.

## MotorPrograms

`MotorProgramBase` defines a common lifecycle and finite-move request interface. Programs receive logical axis snapshots (position, resolution, idle state, time and limits) and propose movements. Watchtower executes three independent rotary axes; MasterSlave executes one virtual linear axis through two coordinated motors. The host retains driver ownership, motion IDs, validation, fault handling and transitions. Programs do not receive direct access to hardware handles.

Add `CrazyProgram`, `GravityProgram` or `ScriptProgram` as a child of either controller. Multiple instances with unique names can store different performances. Selecting a child tab or enabling a program does not start motion; press its `start` button explicitly. Only one program per controller runs at a time. Switching programs requests a controlled stop before starting the next. Parent or layer Stop cancels the program, including idle pauses and settled Gravity poses; Abort requests cancellation and reference recovery as needed. Configuration remains locked while a program is active, including pauses. The Gravity damping control is an allowed runtime parameter.

### CrazyProgram

Crazy generates randomized bidirectional finite moves with independent timing on Watchtower and coordinated bounded master targets on MasterSlave. The available travel limits constrain linear moves.

| Control | Default | Description |
| --- | ---: | --- |
| `crazySpeedPercent` | 80 | Maximum randomized speed percentage |
| `crazyMinDegrees`, `crazyMaxDegrees` | 90 / 1080 | Rotary movement distance |
| `crazyMinMm`, `crazyMaxMm` | 1 / 10 | Linear movement distance |
| `crazyPauseMs` | 200 | Pause after a completed move |
| `crazyDurationSec` | 0 | Performance time limit; zero means unlimited |

On timeout, Watchtower returns to the current time if synchronized (otherwise stops); MasterSlave stops.

### GravityProgram

Gravity uses MoonLive to select successive turning points and nominal swing durations. The native implementation supplies a recommended damped target and uses harmonic velocity profiles with configured motor limits. The rotary version simulates a mechanical failure of the clock: both hands swing independently towards a tower-relative equilibrium, leaving the dial stationary. The linear version resembles a damped spring around a chosen master position; the slave follows the transformed trajectory. A linear center outside `commonTravelMm` is rejected, and an overshoot is clipped to the common range.

| Control | Default | Description |
| --- | ---: | --- |
| `gravityCenterDeg` | 180 | Tower-relative rotary equilibrium |
| `gravityCenterMm` | 0 | Linear master equilibrium in whole mm, inside common limits |
| `gravityDamping` | 72 | Retained amplitude per half swing (10–90%); lower means stronger damping |
| `gravityHourMs` | 1800 | Rotary hour-hand small-amplitude half-period |
| `gravityMinuteMs` | 2400 | Rotary minute-hand small-amplitude half-period |
| `gravityHalfMs` | 1800 | Linear nominal half-period |
| `gravityScript` | select file | MoonLive script |

Create/select the refined [Gravity.mls](examples/moonlive/Gravity.mls) using `gravityScript` (or upload to `/moonlive/Gravity.mls`):

```cpp
class Gravity {
    int nextAngle() { return dampedAngle; }
    int swingMs() { return halfPeriodMs; }
}
```

The eight read-only inputs are `axis`, `displacement`, `damping`, `hourHalfMs`, `minuteHalfMs`, `swingIndex`, `dampedAngle` and `halfPeriodMs`. Displacement/turning points are in hundredths of a degree or mm. The rotary half-period increases with amplitude; the linear version uses a constant nominal half-period. Damping changes apply to the next swing, not the current move. The earlier damping issue has been addressed with live update permission, native recommended turning points and diagnostics; physical damping behavior should still be checked on the actual mechanism. Flashing does not replace an older saved Gravity script: update the file separately if it predates the refinement. The model approximates a pendulum rather than integrating the exact damped equations; actual timing depends on step resolution and motor limits. Gravity holds its settled pose until explicitly stopped or switched.

### ScriptProgram

`ScriptProgram` lets users create custom kinetic performances without compiling another C++ module. Create a script using `motionScript` (the new-file template is Sweep), or upload [Sweep.mls](examples/moonlive/Sweep.mls) to `/moonlive/Sweep.mls`. Reference the axes, set conservative limits, configure the child, then press `start`. The same script can work on both controllers.

```cpp
class Sweep {
    int nextDelta() {
        if (moveIndex >= 6) { return 0; }
        int distance = 3000;
        if (linear == 1) { distance = 300; }
        if (mod(moveIndex + axis, 2) == 0) {
            if (maxDelta >= distance) { return distance; }
            return max(-distance, minDelta);
        }
        if (minDelta <= -distance) { return -distance; }
        return min(distance, maxDelta);
    }
    int moveSpeed() { return 20; }
    int moveMs() { return 0; }
}
```

| Entry point | Meaning |
| --- | --- |
| `nextDelta()` | Signed relative move in hundredths of a degree or mm; zero settles this axis for the run |
| `moveSpeed()` | 1–100% speed for conventional moves |
| `moveMs()` | 0 for conventional profile, or 250–10000 ms requested harmonic duration; ignores `moveSpeed()` for timed moves |

| Read-only variable | Meaning |
| --- | --- |
| `axis` | 0 master on MasterSlave; 0 hour, 1 minute, 2 dial on Watchtower |
| `axisCount` | 1 or 3 |
| `linear` | 1 for linear, 0 for rotary |
| `position` | Hundredths of a mm, or normalized hundredths of a degree (0–35999) |
| `minDelta`, `maxDelta` | Allowed signed relative movement bounds, in hundredths of the logical unit |
| `moveIndex` | Accepted moves on the logical axis in this run, starting at zero |
| `elapsedMs` | Monotonic time since program activation, in milliseconds |

The rotary host preserves unwrapped positions internally, so a full turn is possible if within the configured movement cap. Invalid requests, including moves beyond shared linear soft limits or below step resolution, are rejected. Requested durations are not guaranteed: native speed and acceleration limits and minimum pulse frequencies take precedence. `nextDelta() == 0` is completion for that axis, not a pause. When all axes settle or the time limit expires, Watchtower returns to normal if synchronized and MasterSlave stops.

| Control | Default | Description |
| --- | ---: | --- |
| `scriptMaxDegrees` | 90 | Rotary per-move travel cap |
| `scriptMaxMm` | 10 | Linear per-move travel cap |
| `scriptPauseMs` | 200 | Pause after completed moves |
| `scriptDurationSec` | 20 | Performance time limit; zero disables timer |

Saving the currently selected running script requests a controlled stop before recompilation; restart explicitly. Use `moveIndex` for per-run state (script member variables may persist across starts). The native runtime is not sandboxed. Script-defined UI controls, cross-axis reads and synchronized multi-axis movement requests are not implemented yet. See [ScriptProgram notes](SCRIPT_PROGRAM_UPDATE.md) for the complete script contract.

### UI and control surfaces

The web UI keeps the parent controller's Stop and Abort commands visible, with manual movement, time synchronization, program parameters and diagnostics in collapsible groups. Nested program tabs display only the chosen child. File editors can be minimized independently; the existing larger editor view remains available. Collapsing a mounted editor preserves its text; save edits before switching tabs or rebuilding cards.

Motor command buttons are live controls (`controls_.setLive()`), so command writes themselves do not schedule configuration saves. Explicit reference updates and position checkpoints retain their own persistence behavior. The ControlModule assignment picker offers visible, unconfirmed live buttons to **switches only**, not faders or encoders. Use the link/assign mode in the Control card, select a switch, then choose the target module and command. Example bindings (adapt module names):

| Switch | Target |
| --- | --- |
| 2 | `Crazy.start` |
| 3 | `Gravity.start` |
| 4 | `Sweep.start` |
| 5 | `Tower.normal` |
| 6 | `Tower.stop` |
| 7 | `Tower.abort` |

A switch's on write triggers its button; its off write is ignored. On a latching switch, switch off and on again for another invocation. This is a command trigger, not a maintained indication of program state. Use `activeProgram` and the controller status to check execution. Confirmed homing and manual reference buttons are deliberately not offered by the one-press assignment picker. Direct API calls and previously hand-edited assignments are not a security boundary; maintain independent safety protection. Existing motion validation and configuration locks continue to apply to mapped commands. No control values have been changed from persistent to live other than button actions.

### Migrating legacy Watchtower configurations

Older Watchtower configurations stored Crazy and Gravity parameters directly on the controller. Back up `/.config/Kinematics.json` and scripts before migrating. Use the included migration helper if these parameters have not already been moved to child programs:

```sh
python3 src/motor/migrate_watchtower_programs.py backup/Kinematics.json migrated/Kinematics.json
```

Create the output directory first. The helper does not overwrite the input and refuses conflicting existing program settings; upload the migrated document after flashing. Alternatively, add the child modules and configure them manually. Existing child-program configurations need no migration for ScriptProgram or live buttons. Use globally unique names for all module instances.

## Tests and development status

Run the native regression suite from the repository root with a compatible C++20 compiler (tested with GCC 14.2):

```sh
bash src/tests/run_motor_smoke.sh
python3 src/tests/watchtower_migration_smoke.py
python3 src/tests/watchtower_ui_smoke.py
```

The browser suite requires Python Playwright and Chromium. The latest run recorded **32 existing planner cases, 58 native PASS check groups and 15 Chromium UI checks**, including a 12-hour accelerated clock simulation, homing and switch faults, calibration and rebasing, shared program execution, real MoonLive x86-64 native compilation, and real ControlModule switch-driven Start/Stop. Migration tests also passed. The native harness simulates GPIO, filesystem and motor backends; browser tests use mocked API responses. The HTTP syntax check uses a temporary generated UI asset declaration. These tests do not establish physical pulse timing, stopping distance, peripheral contention, actual flash-write counts or live device UI operation.

See [live control test results](MOTOR_LIVE_CONTROL_TEST_RESULTS.txt), [ScriptProgram](SCRIPT_PROGRAM_TEST_RESULTS.txt), [MasterSlave programs](MASTER_SLAVE_PROGRAMS_TEST_RESULTS.txt), [MotorPrograms](MOTOR_PROGRAM_TEST_RESULTS.txt), [Gravity refinement](GRAVITY_REFINEMENT_TEST_RESULTS.txt), [homing](MOTOR_HOMING_TEST_RESULTS.txt) and [integration](MOTOR_INTEGRATION.md).

| Functionality | Verification status |
| --- | --- |
| Pre-migration Watchtower | 12-hour hardware run passed |
| Migrated firmware on ESP32-S3 / ESP-IDF 6.1 | First hardware test passed |
| MoonLive lighting scripts during motor operation | Hardware tested |
| Scripted Watchtower Gravity | Initial hardware test passed; refined damping and timing have native regression coverage |
| Collapsible controls and nested MotorPrograms | User-reported successful testing |
| ScriptProgram execution | User-reported hardware test passed |
| Shared MasterSlave programs | Native tests passed; separate detailed hardware coverage not reported |
| Rotary calibration, physical end switches, independent homing | Native tests passed; detailed hardware verification not reported |
| ControlModule live button assignment | Native and offline browser tests passed; device testing pending |
| Extended combined operation after migration | Pending |

Verify the physical switch polarity and directional blocking with the motor stationary before attempting low-speed limit hits, retreat, homing, missing/stuck switches, stop/abort and repeatability. Verify index crossings during ordinary rotary motion. Repeat for both RMT and MCPWM. Before relying on control-surface assignments, test each Start, Stop and Abort at low speed and verify no action occurs on release. Do not treat simulated tests as verification of physical stopping distance.

### Roadmap

- Complete hardware regression for homing, calibration, shared linear programs, live surface commands and combined lighting/motion operation.
- Implement coordinated homing for kinematics controllers and automatic Watchtower startup with index referencing.
- Integrate NTP/system time, timezone and daylight-saving handling into Watchtower.
- Add script-defined UI controls, cross-axis scripting and more expressive motion programs.
- Add encoder-based shaft position feedback, more advanced multi-axis motion planning and motion queues.

## Upstream MoonLight

[![Every effect as a card in the effects deck, each animating](docs/assets/light/effects-deck.gif)](https://moonmodules.org/MoonLight/moonmodules/light/effects.html)

MoonLight drives large LED installations and DMX fixtures over Art-Net, DDP and E1.31. Its upstream source tree supports ESP32, Teensy, Raspberry Pi, macOS, Windows, Linux and Android. This fork retains that lighting framework and adds the ESP32-S3 motor domain.

- [Getting started](https://moonmodules.org/MoonLight/getting-started.html) and [installation](https://moonmodules.org/MoonLight/moonwalk.html#install) for upstream MoonLight.
- [Documentation](https://moonmodules.org/MoonLight/) and [architecture](https://moonmodules.org/MoonLight/explanation/architecture/index.html).
- [Performance](https://moonmodules.org/MoonLight/reference/performance.html) and [attributions](https://moonmodules.org/MoonLight/reference/attributions.html).
- [Upstream principles and process](https://moonmodules.org/MoonLight/contributing/principles-and-process.html) and [contributing](https://moonmodules.org/MoonLight/contributing/index.html).

## Contributing

Ideas, code, hardware tests and feedback are welcome. For motor issues, include the board and flash size, ESP-IDF version, motor backend, physical layout/calibration, reproduction steps and relevant serial logs. Report upstream lighting-only issues to the [MoonLight project](https://github.com/MoonModules/MoonLight).

## License and safety

MoonLightMotor builds on the work of the MoonModules contributors and retains the GPL-3.0 license. See [LICENSE](LICENSE). The software is provided as is, without warranty.

Motor control can cause unexpected physical movement. Software limits, pulse counting and configuration protection are not substitutes for independent hardware safety measures. Use appropriate emergency stops, mechanical protection and verified references before operation. Do not rely on an unconfirmed restored position or operate an untested mechanism unattended.

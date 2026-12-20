# MoonLightMotor

**Light, motion and kinetic installations on ESP32-S3.**

MoonLightMotor is an extension of [MoonLight](https://github.com/MoonModules/MoonLight) that adds stepper motor control and multi-axis kinematics to its modular LED and DMX lighting framework. Motors, lighting and their controllers share the same module tree, web interface, configuration and scheduler.

The goal is to support kinetic light installations, moving sculptures, mechanical displays and synchronized mechanisms without creating a separate motor-control application.

> **Development status (2026-12-20):** The motor extension has been migrated to the December 2026 MoonLight development source tree following the 7.0 release. The first migrated firmware test on ESP32-S3 with ESP-IDF 6.1 was successful. MoonLive lighting scripts have been loaded and executed during motor operation, and the first scripted Watchtower Gravity effect has run on hardware. The pre-migration firmware completed a 12-hour Watchtower hardware run without reported errors. Rotary calibration, physical end switches and independent homing are implemented and have passed native regression tests; hardware validation of the latest changes is pending.

## Motor features

| Area | Features |
| --- | --- |
| Motor drivers | STEP/DIR control using RMT or MCPWM; PCNT pulse counting; configurable microsteps, steps per revolution, speed and acceleration |
| Motion planning | Finite and continuous step-space movements, acceleration/deceleration profiles, live cruise-speed changes, controlled stop and abort |
| Physical layouts | Linear axes in millimetres; restricted or continuous rotary axes in degrees; fractional rotary gear ratio, direction inversion and software travel limits |
| Position management | Manual referencing, independent automatic homing, position validity, persistent snapshots and idle service-position rebasing for continuous rotary axes |
| Physical switches | Configurable minimum/maximum limits, continuous rotary index, input polarity and pull resistors, directional blocking and active-motion abort |
| Motor effects | Jog and run effects with exclusive driver assignments |
| Kinematics | Two-axis MasterSlave coupling, coordinated motion profiles, manual resynchronization and three-axis Watchtower control |
| Motor scripting | MoonLive turning-point and timing scripts for Watchtower Gravity; native motion execution with registered limits and ownership checks |
| Framework integration | Module ownership, motion-time configuration protection, reference updates on rename and lifecycle-aware hardware cleanup |

PCNT monitors generated step pulses, not actual shaft position. Encoder-based mechanical feedback is not implemented. Physical limit detection is scheduler-polled software protection, not a safety-rated hardware stop. Homing is currently performed on one independent, unassigned driver at a time.

## Architecture

The motor extension follows MoonLight's existing module architecture. Physical calibration, pulse generation, motion planning and application-specific kinematics are kept separate.

```text
Motor effects / kinematics controllers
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
    └── Watchtower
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

The ESP-IDF 6.1 compatibility changes also cover executable heap allocation and the ESP32-S3 LCD_CAM/GDMA APIs. MoonLive native script execution requires executable heap memory. Lighting scripts have been verified during motor operation, and the first scripted motor effect has also been tested on hardware. Builds that prohibit executable heap memory retain ordinary compiled motor and lighting control but cannot execute native MoonLive scripts. Use trusted scripts only; MoonLive is not a security sandbox.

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

### Watchtower

Watchtower is a three-axis mechanical clock with independent hour hand, minute hand and rotating dial.

- **Normal mode:** shows the current manually synchronized time, with the dial parked at zero and independent angular corrections for the hands.
- **Crazy mode:** each axis performs random bidirectional movements at configurable speeds and distances, with configurable pauses and an optional performance duration.
- **Gravity mode:** MoonLive scripts simulate a mechanical failure, swinging the hour and minute hands around a fixed downward orientation while leaving the dial stationary.
- **Return to normal:** decelerates the axes and uses shortest-path angular repositioning to recover the current time without unwinding previous turns.

Create three continuous `RotaryLayout` instances and three assigned drivers. Reference all axes at the 12 o'clock position, with positive rotation clockwise viewed from the front. Use `invertDirection` to correct electrical direction if needed. Index homing can establish these references before assigning the axes to Watchtower. Create a `ClockLayout`, select it in a `KinLayer`, and assign the drivers in this order:

| Selector | Axis |
| --- | --- |
| `masterDriver` | Hour hand |
| `slaveDriver` | Minute hand |
| `thirdDriver` | Dial |

Add a `Watchtower` controller. Set `hours` and `minutes`, then press `syncTime` to begin normal operation. Use `crazy` for a performance and `normal` to return. `crazyDurationSec` sets automatic return (zero means unlimited). Use `stop` to halt automatic movement, or `abort` to cancel motion and require position recovery as needed.

The clock uses monotonic elapsed time and keeps advancing during crazy mode, Gravity and stops. Synchronization is manual after reboot; NTP and local-time integration are planned. Continuous rotary positions are checkpointed at reduced frequency (five minutes per axis when eligible) to reduce flash wear.

#### Scripted Gravity effect

Gravity is the first MoonLive motor scripting binding. It is an operating mode of Watchtower, not a separate effect competing for driver ownership. The script calculates successive turning points and nominal swing durations; the native controller executes bounded finite moves using the existing planner, motor limits and completion tracking.

Select or create `Gravity.mls` with the `gravityScript` file picker, or copy the [example script](examples/moonlive/Gravity.mls) to `/moonlive/Gravity.mls` on the device and select it. Press `gravity` to stop clock tracking and start the performance. Both hands swing independently, settle at the tower-relative center of gravity and hold position. The dial remains at its post-stop angle. Press `normal` to recover the current time.

| Control | Default | Description |
| --- | ---: | --- |
| `gravityCenterDeg` | 180 | Tower-relative equilibrium angle |
| `gravityDamping` | 72 | Intended amplitude retention per half swing, percent |
| `gravityHourMs` | 1800 | Nominal hour-hand half-swing duration, ms |
| `gravityMinuteMs` | 2400 | Nominal minute-hand half-swing duration, ms |

The script exports `int nextAngle()` (signed centidegrees from equilibrium) and `int swingMs()` (nominal duration in milliseconds). Its read-only inputs are `axis`, `displacement`, `damping`, `hourHalfMs`, `minuteHalfMs` and `swingIndex`. The binding rejects invalid turning points and durations; direct motor and GPIO commands are not exposed by this interface. The full script contract is described in [WATCHTOWER_GRAVITY.md](WATCHTOWER_GRAVITY.md).

**Known issue:** changing `gravityDamping` currently has no observable effect on the tested hardware. The first scripted motion test was otherwise successful. The triangular velocity approximation is also not a fully natural pendulum trajectory. Correcting the damping control and improving the velocity profile are planned together. Actual swing duration is limited by the physical motor configuration and backend.

## Tests and development status

Run the native regression suite from the repository root with a compatible C++20 compiler (tested with GCC 14):

```sh
bash src/tests/run_motor_smoke.sh
```

The latest supplied native test log records 32 passing motion-planner cases and 33 passing integration/syntax checks. The integration harness exercises the actual scheduler, motor classes, simulated GPIO inputs and simulated backends, plus MoonLive native script compilation/execution on x86-64. Coverage includes configuration protection, mixed-backend registration, fractional calibration and inversion, position rebasing, MasterSlave peer stopping, Watchtower normal/crazy/Gravity modes, 12-hour accelerated clock simulation, homing from active and released switches, missing/stuck switches, restricted rotary limits and continuous rotary index referencing.

Test logs and implementation notes: [migration](MOTOR_TEST_RESULTS.txt), [Gravity](GRAVITY_TEST_RESULTS.txt), [rotary calibration](ROTARY_CALIBRATION_TEST_RESULTS.txt), [homing](MOTOR_HOMING_TEST_RESULTS.txt), [integration](MOTOR_INTEGRATION.md).

Native tests do not exercise physical pulse timing, mechanical motion, peripheral contention or real flash writes.

| Functionality | Verification status |
| --- | --- |
| Pre-migration Watchtower | 12-hour hardware run passed |
| Migrated firmware on ESP32-S3 / ESP-IDF 6.1 | First hardware test passed |
| MoonLive lighting scripts during motor operation | Hardware test passed |
| Watchtower Gravity | First hardware test passed; damping control issue open |
| Fractional rotary calibration and DIR inversion | Native tests passed; hardware verification of latest update pending |
| Physical end switches and independent homing | Native tests passed; firmware build and hardware verification pending |
| Extended combined operation after migration | Pending |

Before deploying the homing update, verify switch polarity and directional blocking with the motor stationary, then test low-speed limit hits, retreat, homing from both switch states, missing/stuck switches, stop/abort, index crossings during ordinary rotation and homing repeatability. Repeat for both RMT and MCPWM. Do not treat simulated tests as verification of physical stopping distance.

### Roadmap

- Validate rotary calibration, physical end switches and homing on both hardware backends; repeat extended-duration and combined lighting/motion tests.
- Implement coordinated homing for kinematics controllers, then automatic Watchtower startup with index referencing.
- Fix Gravity damping and improve pendulum velocity profiles and amplitude-dependent timing.
- Integrate NTP/system time, timezone and daylight-saving handling into Watchtower.
- Add encoder-based shaft position feedback, more advanced multi-axis motion planning, motion queues and additional scripted kinetic effects.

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

# MoonLightMotor

**Light, motion and kinetic installations on ESP32-S3.**

MoonLightMotor is an extension of [MoonLight](https://github.com/MoonModules/MoonLight) that adds stepper motor control and multi-axis kinematics to its modular LED and DMX lighting framework. Motors, lighting and their controllers share the same module tree, web interface, configuration and scheduler.

The goal is to support kinetic light installations, moving sculptures, mechanical displays and synchronized mechanisms without creating a separate motor-control application.

> **Development status:** The motor extension has been migrated to the December 2026 MoonLight development source tree following the 7.0 release. The first hardware test of the migrated firmware on ESP32-S3 with ESP-IDF 6.1 was successful. The previous firmware also completed a 12-hour Watchtower hardware run without reported errors. Extended regression testing of the migrated firmware is still in progress.

## Motor features

| Area | Features |
| --- | --- |
| Motor drivers | STEP/DIR control using RMT or MCPWM; PCNT pulse counting; configurable microsteps, steps per revolution, speed and acceleration |
| Motion planning | Finite and continuous step-space movements, acceleration/deceleration profiles, live cruise-speed changes, controlled stop and abort |
| Physical layouts | Linear axes in millimetres; restricted or continuous rotary axes in degrees; gearing and software travel limits |
| Position management | Manual referencing, position validity, persistent snapshots and idle service-position rebasing for continuous rotary axes |
| Motor effects | Jog and run effects with exclusive driver assignments |
| Kinematics | Two-axis MasterSlave coupling, coordinated motion profiles, manual resynchronization and three-axis Watchtower control |
| Framework integration | Module ownership, motion-time configuration protection, reference updates on rename and lifecycle-aware hardware cleanup |

PCNT monitors generated step pulses, not actual shaft position. Encoder-based mechanical feedback and automatic homing are not implemented. Linear end-switch configuration fields are present but do not yet provide a hardware limit-stop mechanism.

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

The ESP-IDF 6.1 compatibility changes also cover executable heap allocation and the ESP32-S3 LCD_CAM/GDMA APIs. MoonLive native script execution is unavailable when the SDK prohibits executable heap memory; ordinary motor control does not require it.

## Getting started with a motor

1. Connect an appropriate external STEP/DIR driver and motor. Use a suitable power supply, current limit, common signal reference where required, and GPIOs that do not conflict with other peripherals. Keep the mechanism safe during initial testing.
2. In `MotorLayout`, create a `LinearMotorLayout` or `RotaryLayout`. Set the physical travel/limits and `mmPerTurn` or `degreesPerTurn`, accounting for gearing.
3. In `MotorDrivers`, create a `MotorDriver` (RMT) or `McpwmMotorDriver` (MCPWM). Assign the physical layout, STEP/DIR pins, `microsteps`, `fullStepsPerRevolution`, maximum speed and acceleration.
4. With the motor stationary, align it to a known physical position, enter `referencePositionMm` and use `setReference`. Saved positions are restored as unconfirmed, not automatically trusted.
5. Set a conservative speed and target, then use `cue` to test a small movement. Verify direction, distance, stop and abort before increasing travel or speed.
6. For automated movement, assign the driver to a motor effect layer or a kinematics layer. Avoid competing assignments.

The driver retains legacy control names such as `targetPositionMm` and `speedMmPerSec` for configuration compatibility. With a rotary layout these values represent degrees and degrees per second, respectively; the `physicalUnits` field identifies the active units.

### MasterSlave

Create an `MSLayout`, set its ratio and offset, and assign it to a `KinLayer` containing `MasterSlave`. Assign two distinct, referenced linear motor drivers. Coordinated finite movements use proportional motion profiles; `resync` can align the slave to the master while stationary. Negative ratios support opposite directions.

### Watchtower

Watchtower is a three-axis mechanical clock with independent hour hand, minute hand and rotating dial.

- **Normal mode:** shows the current manually synchronized time, with the dial parked at zero and independent angular corrections for the hands.
- **Crazy mode:** each axis performs random bidirectional movements at configurable speeds and distances, with configurable pauses and an optional performance duration.
- **Return to normal:** decelerates the axes and uses shortest-path angular repositioning to recover the current time without unwinding previous turns.

Create three continuous `RotaryLayout` instances and three assigned drivers. Reference all axes at the 12 o'clock position, with positive rotation clockwise viewed from the front. Create a `ClockLayout`, select it in a `KinLayer`, and assign the drivers in this order:

| Selector | Axis |
| --- | --- |
| `masterDriver` | Hour hand |
| `slaveDriver` | Minute hand |
| `thirdDriver` | Dial |

Add a `Watchtower` controller. Set `hours` and `minutes`, then press `syncTime` to begin normal operation. Use `crazy` for a performance and `normal` to return. `crazyDurationSec` sets automatic return (zero means unlimited). Use `stop` to halt automatic movement, or `abort` to cancel motion and require position recovery as needed.

The clock uses monotonic elapsed time and keeps advancing during crazy mode and stops. Synchronization is manual after reboot; NTP and local-time integration are planned. Continuous rotary positions are checkpointed at reduced frequency (five minutes per axis when eligible) to reduce flash wear.

## Tests and development status

Run the native regression suite from the repository root with a compatible C++20 compiler (tested with GCC 14):

```sh
bash src/tests/run_motor_smoke.sh
```

The migration tests cover 32 motion-planner cases, module registration, framework mutation protection, linear and rotary positioning, MasterSlave, Watchtower, idle rebasing, renaming and backend lifecycle. A 12-hour accelerated Watchtower simulation passed with simulated backends. See [test results](MOTOR_TEST_RESULTS.txt) for the migration test log and [integration notes](MOTOR_INTEGRATION.md) for details.

Native tests do not exercise physical pulse timing, mechanical motion, peripheral contention or real flash writes. The first migrated firmware hardware test passed; full mixed-backend, simultaneous lighting/motion and long-duration regression testing remains open.

### Roadmap

- Complete hardware regression and extended-duration tests on the migrated firmware.
- Integrate NTP/system time, timezone and daylight-saving handling into Watchtower.
- Add end-switch handling, automatic homing and encoder-based position feedback.
- Expand multi-axis motion planning, motion queues and additional kinetic controllers.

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

# Motor end switches and homing — initial implementation

Baseline: `moonlight_motor_integrated_src.zip`, `watchtower_gravity_update.zip`, and `rotary_calibration_update.zip` from this conversation. The live GitHub branch was not fetched. Apply the complete source files in this overlay to the repository root and review against any later local edits. No new module registration, build sources or ESP-IDF components are needed; the ESP32 motor platform implementation already belongs to the motor source list and GPIO driver is already a dependency.

## Layout settings

| Control | Default | Meaning |
|---|---|---|
| minEndSwitchPin | -1 | Negative logical travel limit, linear and restricted rotary |
| maxEndSwitchPin | -1 | Positive logical travel limit, linear and restricted rotary |
| indexSwitchPin | -1 | Continuous rotary reference input, ignored during ordinary rotation |
| endSwitchPolarity | Active low | Shared polarity for configured switches on this axis |
| endSwitchPull | Auto | Auto selects pull-up for active low or pull-down for active high; explicit pull-up, pull-down and external bias are also available |

Continuous rotary layouts use only `indexSwitchPin`; restricted rotary layouts use only their minimum and maximum pins. Unused assignments are retained but inactive. `minEndSwitch`, `maxEndSwitch`, `indexSwitch` display raw sampled state (`Active`, `Released`, `Unavailable`, `Not configured`). An unassigned layout has no configured GPIO resources. The MotorService configures and releases inputs with the motor registration. Duplicate pins among registered motors, including STEP and DIR, are rejected. This does not arbitrate pin usage by other MoonLight subsystems. Verify the complete board pinout yourself.

Changing effective switch configuration requires a fresh motor registration and invalidates the reference. All switch pins default to -1, so old installations without switches retain existing movement behavior.

## Driver settings

These controls are in the motor driver, not the kinematic controller. Units follow the associated layout (mm and mm/s, or degrees and degrees/s).

| Control | Default | Meaning |
|---|---|---|
| homeDirection | Negative | Negative or positive search, selecting minimum or maximum limit; for continuous rotary either direction uses the index |
| homePosition | auto | Coordinate assigned after a successful final approach; auto uses -/+ half physical linear travel, configured min/max angle for restricted rotary, or 0 for continuous rotary |
| homeSearchDistance | auto | Maximum initial search distance; auto uses physical linear travel, restricted rotary angle span, or 360 degrees for continuous rotary |
| homeBackoffDistance | 2 | Fixed movement away from first trigger, then final approach bounded to twice this distance |
| homeFastSpeed | 10 | Initial search speed, subject to registered maximum and backend limits |
| homeSlowSpeed | 5 | Backoff and final approach speed; must be below fast speed and representable by the backend |
| home | Button | Confirmed manual homing request |
| referenceResult | Read-only | Homing phase/result or reference error |

Use the actual calibrated switch coordinate, not necessarily zero. Auto values assume switches are installed at the corresponding nominal physical limits; override them for switches mounted elsewhere. Choose a safe bounded search distance and slow speed before testing. RMT requires at least 32 steps/s, MCPWM at least 16 steps/s. A low-speed setting below that pulse rate is rejected rather than silently increased.

## Behavior

Homing requires a ready stationary motor that is not assigned to a MotorEffectsLayer or KinematicsLayer. Stop the controller and unassign its driver first. Only one home operation can be initiated through the guarded UI at a time. The internal service reservation also keeps mutation locking active while waiting for switch stability. No automatic movement occurs at boot. Coordinated Watchtower homing is intentionally not implemented yet.

1. Invalidate the previous reference; rebase the idle service coordinate. If the selected switch is already asserted, begin with switch qualification instead of searching further into it.
2. Otherwise search with a bounded finite movement. A raw limit/index assertion aborts that leg using the existing backend abort API.
3. Require the selected switch to remain sampled active for 30 ms, with a 500 ms qualification timeout.
4. Move away by the configured backoff distance. Require a stable released state (30 ms) before reversing.
5. Approach slowly, with a finite move of at most twice the backoff distance. Require a second qualified assertion, then assign homePosition at the stopped position.

Each motion leg also has a 120-second scheduler-time guard. Missing or stuck switches, both limits active, wrong limit hit, rejected commands, motor faults, stop or abort leave the position unreferenced once homing has begun. No automatic retry. An invalid request before motion leaves any existing reference untouched. A switch already active blocks movement toward that limit, including raw step commands, but allows retreat. During ordinary motion, a raw directional limit assertion triggers an abort and reference invalidation; coordinated controllers use their existing aborted-motion handling to stop peers. The continuous index has no stopping effect outside homing. During homing ordinary driver motion commands are rejected.

## Safety and verification

This is scheduler-polled software protection, not an interrupt-latched or safety-rated limit circuit. Reaction latency depends on scheduler load and backend abort behavior; RMT/MCPWM can emit more steps before stopping. No guarantee of mechanical stopping distance or sub-step homing repeatability. Abort may discard unreported pulse feedback, so normal limit hits invalidate the reference. Successful homing assigns the configured coordinate to the stopped physical location, not the precise electrical edge. Test with mechanical clearance, low speed and a hardware emergency stop. For a normally closed switch to ground, Active high + Pull-up makes an open circuit read as active, but cannot detect every wiring fault. Use 3.3 V-compatible inputs and proper external bias/noise conditioning where appropriate.

Native tests use a simulated backend and simulated GPIO levels with the real scheduler and motor service. They do not prove GPIO, physical stop timing, switch wiring or homing repeatability on ESP32-S3. Build and verify both physical backends locally before deployment.

Gravity damping bug and pendulum velocity improvements are deliberately deferred. This update does not modify Gravity, Watchtower, MoonLive, motion planner, either hardware pulse generator or the core scheduler.

Run `bash src/tests/run_motor_smoke.sh` from the repository root for native regression tests, then `idf.py build` in the ESP32 project.

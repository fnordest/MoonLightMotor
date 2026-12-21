# Gravity refinement

Baseline: `moonlight_motor_integrated_src.zip`, then `watchtower_gravity_update.zip`, `rotary_calibration_update.zip`, and `motor_homing_update.zip`. This update is an overlay of complete changed files. No live repository fetch was performed. Existing local changes should be merged rather than blindly overwritten.

## Install

1. Extract the archive at the repository root. No module registration, CMake or SDK changes are required.
2. Build and flash using the existing ESP-IDF project. Stop Watchtower before editing its selected script.
3. **Replace the existing Gravity.mls on the device** (usually `/moonlive/Gravity.mls`) with `examples/moonlive/Gravity.mls`, then select it in `gravityScript`. Flashing the firmware alone does not replace a saved script. The revised file-picker template also applies to newly created scripts. Keep a backup of custom scripts.
4. Reference the three rotary axes and synchronize the clock, then try Gravity at conservative speeds. Try `gravityDamping` at 25 and 90 with the same initial hand orientation. You may adjust it while swinging; it takes effect independently on each hand's next move. Current finite moves are not retargeted. The dial remains stationary and the clock keeps time.

## Damping

The existing motion-time mutation guard rejected `gravityDamping` while moving. The new whitelist allows that specific control, while calibration, center and other configuration stay locked during motion. The previous native tests verified the old formula only at 72%; there is no evidence that the old script ignored the parameter when the motors were stationary. The new native tests cover different values and the actual Scheduler write during movement. An ESP32 test is needed to confirm the reported symptom is fully resolved.

`gravityDamping` still represents percentage **retained**, not percentage lost, to preserve existing configurations. With 100 degrees of initial offset, 25% retention targets -25 degrees; 90% targets -90 degrees. The default script uses native-computed signed `dampedAngle` (centidegrees) to avoid dependence on target-specific script arithmetic; `halfPeriodMs` provides the recommended duration. Custom scripts may still use the original six system variables and return their own bounded, strictly decaying turning points and durations. If a custom script ignores damping, the slider cannot change its scripted result. The new read-only `gravityHourSwing` and `gravityMinuteSwing` show the retention used, starting and quantized target offsets relative to equilibrium, and the requested time, not measured movement time. They show `Settled` when the hand has stopped at the closest representable center.

The new template snaps to the center for amplitudes of 0.5 degrees or less. A quantization guard also prevents equal-amplitude step-level oscillations. There is still a 64-swing limit and a 250–10000 ms script-duration range.

## Timing and profile

The existing hour/minute half-period controls now represent the *small-amplitude* half-period for the new template. The native helper uses the complete elliptic integral period factor via an arithmetic-geometric mean, with initial amplitude capped at 165 degrees to avoid infinite time at the unstable upright position. The final center-only correction requests half the nominal half-period. Actual motion is an approximation, not an integration of the nonlinear damped pendulum equation.

For the natural-looking finite swing, MotionProfile and MotionConfig have an opt-in `pendulum` flag, forwarded by both backends. The shared planner applies a half-cosine position envelope: v^2 = 4*V^2*x*(1-x) for normalized traveled fraction x. Speed is capped by configured cruise and acceleration/deceleration envelopes. The phase reciprocal is precomputed at begin(); per-pulse evaluation uses fixed-point integer arithmetic, with no floating-point or division in the new per-pulse code. The backend's minimum pulse frequency and start-speed floor remain. Live cruise reductions continue through the existing transition logic; raising cruise cannot raise the original pendulum peak. Ordinary motion, continuous motion, homing, end switches, ownership, abort and mode transitions retain their previous paths.

Requested time is approximate; configured speed/acceleration may make actual swings longer, minimum frequency/step quantization may make short swings faster, and MCPWM polling and RMT buffering may affect physical smoothness. The velocity peak is near the midpoint of the finite travel, not exactly at the gravitational bottom for asymmetrically damped swings. This is intentionally a bounded harmonic approximation with amplitude-dependent timing, not a fully physical trajectory. Do not rely on the period as a safety deadline. Keep sufficient mechanical clearance and existing hardware safety measures.

## Tests

Run `bash src/tests/run_motor_smoke.sh` at repository root. `GRAVITY_REFINEMENT_TEST_RESULTS.txt` contains the actual native output. The tests use x86-64 MoonLive generated code, simulated motor/GPIO hardware and the actual scheduler. The numerical planner test samples the actual MotionPlanner implementation independently of the simulated motor backend. No ESP-IDF build or real hardware test was performed. Verify both RMT and MCPWM, in particular CPU/interrupt performance of the additional fixed-point profile logic and physical stop behavior. Regression tests include homing and end-switch behavior; they are not a physical safety certification.

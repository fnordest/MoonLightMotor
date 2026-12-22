# MasterSlave motor programs

Apply this overlay to the repository root after `watchtower_motor_programs_update.zip`. It is based on the integrated source tree and all subsequent motor/UI overlays, not a fresh remote checkout. The eight changed source/test files are complete replacements; `MASTER_SLAVE_PROGRAMS.patch` is an alternative for merging local modifications.

## Configure and run

1. Build and flash with the existing ESP-IDF project. Back up your device configuration first.
2. Reference both linear axes, select the existing MSLayout in KinLayer, and align them using MasterSlave's Synchronization section (resync if needed). Keep the master inside the common travel range. Disable any other controller under that same KinLayer before starting a program.
3. Add CrazyProgram and/or GravityProgram as children of MasterSlave using the existing child picker. Use unique module names across the whole tree (e.g. LinearCrazy, LinearGravity). No new type registrations, SDK changes or configuration migration are needed. Existing Watchtower programs retain their original settings.
4. Open a child tab, configure it and explicitly press `start`. Selecting a tab, enabling a child and restoring a configuration do not start motion. Press the parent or layer Stop to cancel; Abort uses the existing peer abort/reference recovery path. Manual movement and resync commands are ignored while a program is active or transitioning.

### Linear Crazy controls

| Control | Default | Range |
| --- | --- | --- |
| crazySpeedPercent | 80 | 10–100 % |
| crazyMinMm | 1 | 1–10000 mm |
| crazyMaxMm | 10 | 1–10000 mm |
| crazyPauseMs | 200 | 0–5000 ms |
| crazyDurationSec | 0 | 0–3600 s (0 unlimited) |

Random targets use the common master range. Prefer a direction admitting the minimum travel; shorten the move if neither direction has sufficient room. Never intentionally request a target beyond the common limits. Cruise speed is a percentage of the limiting normalized axis capability, subject to minimum pulse frequency and acceleration constraints. On timeout, MasterSlave stops; Watchtower returns to clock operation as before.

### Linear Gravity controls

| Control | Default | Range |
| --- | --- | --- |
| gravityCenterMm | 0 | −5000…5000 mm, whole millimetres, must be inside common range |
| gravityDamping | 72 | 10–90 % retained amplitude per half swing |
| gravityHalfMs | 1800 | 250–10000 ms |
| gravityScript | select existing Gravity.mls | MoonLive service script |
| gravityMasterSwing | -- | read-only actual quantized master target displacement and requested duration |

Use the existing refined Gravity.mls (nextAngle returns dampedAngle, swingMs returns halfPeriodMs). No replacement script is required. In this host displacement and dampedAngle are in hundredths of a millimetre rather than hundredths of a degree; axis is 0, and both hourHalfMs/minuteHalfMs contain the linear half-period for compatibility. Custom angular scripts may require adjustment. Linear motion uses a constant nominal half-period (a damped spring-like oscillation), not the angular pendulum period correction; the final move to equilibrium uses half the nominal duration, within the usual duration bounds. Damping changes apply to the next swing. Targets crossing the common range are clipped, shortening the swing on that side. Gravity remains active when settled until explicitly stopped or switched.

## Execution and safety

MasterSlave exposes one bounded virtual coordinate to programs. Slave target = ratio * master target + offset. Intersect the master soft limits with the inverse-transformed slave soft limits (including the existing two-step margins). `commonTravelMm` displays this range in the parent panel. All program moves share the manual coordinated move preflight; both step distances must be representable and the proportional planner must accept the normalized speed, acceleration and braking profiles. Harmonic moves use a common normalized peak speed bounded by both axes. No independent fallback is permitted. Pause and completion are based on the completion of both motion IDs. A program cannot change geometry or be deleted during idle pauses or settlement. Stop and program switching wait for the existing controlled stop; an unexpected limit or lost motion cancels the program and aborts its peer. Motion is not resumed automatically after a fault.

The controller accepts only already-referenced and aligned linear axes; it does not home or automatically resync before program execution. If a controlled stop leaves an alignment error, resync before the next start. Extreme ratios, very small movements or incompatible minimum step frequencies may be rejected rather than executing an unsynchronized trajectory. The coordinated planner remains open-loop, with independent backend timing and integer quantization; proportional endpoints do not establish mechanical synchronization at every instant. Physical end switches are software-polled, not a safety-rated stop.

## UI

The existing nested tabs work for MasterSlave as well as Watchtower. Status, common travel, active program and Stop/Abort remain visible. Manual movement and synchronization controls are in collapsible sections. Linear program settings use mm; the shared script editor remains collapsible.

## Verification

Run `bash src/tests/run_motor_smoke.sh` from the repository root. Tests compile the actual framework, MoonLive and motor logic with simulated GPIOs and motor backends; pulse timing and real hardware are not simulated accurately. Run `python src/tests/watchtower_ui_smoke.py` with Playwright/Chromium installed for the offline UI checks. See the included test log. Full ESP-IDF build, live firmware UI and mechanical testing remain to be done locally. No remote repository has been modified.

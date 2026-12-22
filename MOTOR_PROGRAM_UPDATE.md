# Motor programs: Watchtower refactoring

## Baseline and scope

This update is based on `moonlight_motor_integrated_src.zip` with the executable-memory, LCD_CAM, scripted Gravity, rotary calibration, homing, Gravity refinement and Watchtower UI overlays applied. It has not been rebased against the remote GitHub branch. All listed source files are complete replacements; the optional patch is an alternative, not a second step. It does not change MotionPlanner, MotorService.cpp, either hardware backend, homing, rotary calibration, or the Gravity script ABI. There is no new CMake source entry. The factory keys `CrazyProgram` and `GravityProgram` fit the existing 15-character module-name limit.

## Back up and migrate existing configurations **before flashing**

The controller no longer owns the Crazy and Gravity settings or mode buttons. Save the original device configuration (especially `/.config/Kinematics.json`) and `/moonlive` scripts before loading the new firmware; older settings can be dropped on the next save. Do not upload a migrated file to the old firmware. Keep the original backup for rollback.

1. Extract the update into the repository root, or apply `MOTOR_PROGRAM_CHANGES.patch` from the exact previous baseline (`git apply --check` first). Do not apply both.
2. Download `/.config/Kinematics.json` to `backup/Kinematics.json`. If possible, download all the root config JSON files to the same backup folder, so the migration tool can check globally unique module names. A full nested state export is also supported, but a per-root backup avoids touching unrelated roots.
3. Run from the repository root:

   ```sh
   mkdir -p migrated
   python3 src/motor/migrate_watchtower_programs.py backup/Kinematics.json migrated/Kinematics.json
   ```

   This moves the five Crazy and five Gravity fields into independent children and keeps the original file unchanged. It retains `hours`, `minutes`, `returnSpeedPercent`, axis assignments, layout, enabled state and every other parent setting. It picks unused names (e.g. `Crazy-2` if `Crazy` is taken), refuses to overwrite a child when both old and new settings exist, and is idempotent. It expects nested state documents, not pre-2026-10 flat config files. For an export of only the Kinematics root, names used on other roots can be checked with `--config-dir <backup-directory>`. The firmware's stored-state loader also resolves name collisions. No automatic on-device migration is performed.
4. Build and flash with the existing ESP-IDF project. Stop all motor operations. Upload the migrated `Kinematics.json` to `/.config/Kinematics.json` using File Manager. The existing FilesystemModule applies a root config upload as stored state; a reboot also loads it. Verify the children and their values, and restore position references where necessary before enabling movement.
5. Reload the browser to load the updated UI. Do not apply the original legacy file to the new firmware if you intend to keep the new child programs.

Alternatively, for a fresh configuration, add `CrazyProgram` and `GravityProgram` under Watchtower using its `+` picker, enter the settings manually, and choose the existing Gravity script. Adding or enabling a program does not start it.

### New document shape (illustrative, not a complete replacement config)

```json
{
  "Kinematics": {
    "ClockLayer": {
      "Tower": {
        "type": "Watchtower",
        "hours": 12,
        "minutes": 0,
        "returnSpeedPercent": 50,
        "Crazy": { "type": "CrazyProgram", "crazyDurationSec": 30 },
        "Gravity": { "type": "GravityProgram", "gravityScript": "Gravity.mls", "gravityDamping": 72 }
      }
    }
  }
}
```

This partial merge document assumes the named layer and axis assignments already exist. The migration utility is preferred for preserving an actual installation. `activeProgram` is read-only and not saved. Old parent `crazy`/`gravity` button commands and parent-prefixed program control writes are removed; external automation should address the child's `start` and its own control names. No compatibility alias is kept.

## Architecture

`Watchtower` remains the execution host. It owns logical mode transitions, manual clock, reference/geometry checks, axis ownership through its parent `KinematicsLayer`, motion IDs, preflight, profile conversion, stop/abort and fault handling. `MotorProgramBase` supplies a fixed-size snapshot of axis positions, calibration, idle flags and time. A program returns `Wait`, `Move`, `Settled` or `Fault`; the host validates and executes finite targets. A settled axis is not queried again until a new `begin()`; an entirely settled program can hold its pose (Gravity). `finished()` requests return to normal, or stop if time is not synchronized. Successful `begin()` is paired with `end()`; a failed `begin()` must clean its own partial state. The host calls `moved()` after the driver accepts a move (quantized target), and `completed()` after its successful, tracked completion, not after a stopped/faulted move. Timed harmonic profile construction is independent of MoonLive; the original `motorSwingProfile` helper is retained as a forwarding compatibility wrapper.

- `CrazyProgram` generates independent finite random angular targets, configured speed percentages, pauses and optional timeout. Duration is measured from the start request consumed by the host, including the controlled transition. No timeout means it continues until explicitly stopped.
- `GravityProgram` owns the MoonLive engine, script picker, equilibrium, damping, periods, swing state and diagnostics. It preserves the harmonic profile, non-linear period correction and step-rounding behavior. The dial remains stationary. The existing refined `Gravity.mls` works unchanged. Editing the selected script requests a controlled stop before recompilation; editing an unrelated script does not interrupt the program. Live damping changes affect the next swing. A settled Gravity stays down until another command is given.

One program may be active per Watchtower. Clicking another program's Start stops the old tracked motion first, then begins the new program once the layer is stationary. Clicking a tab only changes the UI; it neither starts nor selects execution. Parent `activeProgram` reports the executing child. Multiple saved instances (e.g. slow and fast Crazy) are supported, but each compiled Gravity instance may consume executable memory. Programs are trusted C++ modules, not a security sandbox; the snapshot/request interface is an architectural boundary. The MoonLive vocabulary still has no direct GPIO or motor commands. The base interface is reusable, but Watchtower is the only implemented host and both first programs are for rotary geometry. Existing layer-level ownership is retained; use one executing kinematic controller per layer.

`MotorProgramLock` keeps the motor-domain configuration locked across idle gaps and during a held Gravity pose, including deletion, rename, axis configuration and MotorService disable. It is counted across independent hosts, following the existing global configuration-lock policy. Stop/abort, explicit program starts, normal and live damping remain permitted. Stop or Normal before changing geometry/program parameters other than damping. The layer's own Stop command now forwards to its controllers before stopping the drivers, so it cancels a program even in a pause. Use Watchtower's or the layer's Stop for the entire program, not the individual driver's stop when it is already idle. This is software protection, not an emergency stop. Direct code mutations outside the scheduler/state-document APIs remain outside the protection contract, as before.

## UI

The existing collapsible controls and shared file-editor toggle are retained. The renderer opts into child tabs at any depth based on the parent's accepted `motorprogram` role. Watchtower's clock, status, active program, Normal, Stop and Abort are always visible; time and return settings remain collapsed. Crazy and Gravity controls are owned by their respective child cards. Gravity's damping and script picker remain easily accessible, while the editor and other settings are collapsible. A tab is a view, not a runtime mode. The former grouping definitions remain as fallbacks for older firmware schemas. Save script edits before changing tabs; collapse/expand of the mounted editor preserves unsaved text, but a full tab/card rebuild follows the existing UI editor lifecycle.

## Verification

`MOTOR_PROGRAM_TEST_RESULTS.txt` contains the actual native, migration and offline Chromium test output. Re-run from the root:

```sh
bash src/tests/run_motor_smoke.sh
python3 src/tests/watchtower_migration_smoke.py
python3 src/tests/watchtower_ui_smoke.py
```

The native tests use the actual scheduler, state-document implementation, factory, motor classes and native MoonLive x86-64 compiler with simulated GPIO, filesystem and motor backends. They do not prove physical timing. The HTTP syntax check uses a temporary generated UI asset declaration (not installed). The browser test uses mocked device API responses, not a real firmware connection. Full ESP-IDF compilation, hardware regression, UI bundling, and live HTTP/WebSocket testing remain outstanding.

Hardware acceptance: back up and migrate, confirm both child configurations and no boot movement; test explicit start, Crazy timeout, direct Crazy-to-Gravity switching, live damping, Gravity settlement, normal return, layer Stop during a pause, abort, and protection against editing/removing a running program. Verify no script change is needed and recheck homing/end switches and MasterSlave. NTP and coordinated homing remain separate future work.

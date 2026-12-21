# Watchtower UI organization

## Install

This update is based on the `src/ui` files from `moonlight_motor_integrated_src.zip`, with our subsequent motor overlays through `watchtower_gravity_refinement.zip` applied. Those overlays do not change the UI. The remote branch was not fetched for this update.

Copy `src/ui/app.js` and `src/ui/style.css` into the repository, or merge `UI_CHANGES.patch` instead if the current UI has changed. The patch and the complete files are alternatives, not successive steps. Run the normal ESP-IDF build and flash so the embedded web UI is regenerated, then reload the browser page. If the UI build is not regenerated, reconfigure/rebuild according to the existing project. Do not copy a generated UI header from an older build.

There are no C++ changes, registration changes, configuration migrations, or changes to the motor commands. The layout only changes how the existing controls are presented.

## Controls

Watchtower exposes clock, status, normal, crazy, gravity, stop and abort directly. The remaining controls live in five initially collapsed sections:

- Time synchronization: `hours`, `minutes`, `syncTime`.
- Crazy settings: `crazySpeedPercent`, `crazyMinDegrees`, `crazyMaxDegrees`, `crazyPauseMs`, `crazyDurationSec`.
- Gravity settings: `gravityCenterDeg`, `gravityDamping`, `gravityHourMs`, `gravityMinuteMs`, `gravityScript`.
- Return and alignment: `returnSpeedPercent`.
- Swing diagnostics: `gravityHourSwing`, `gravityMinuteSwing`.

The `CONTROL_SECTIONS` view-only layout table in `app.js` is deliberately separate from the renderer. Unknown controls are displayed in the main panel. The existing hidden/minimum-mode rules still apply. Open/closed state uses the existing `mm_expanded` browser storage, per module name and section. Rename handling also moves the saved disclosure keys.

A shared toggle on each file-path control's toolbar collapses just the inline editor. It defaults to collapsed for all file-path controls, including lighting scripts, and remembers the user's choice. The picker, existing file actions, full-size popup and status remain available. Creating a file opens the editor. Collapsing the editor does not unmount it. Existing blur/autosave behavior is unchanged; a failed save does not discard the text merely because the pane was collapsed. The editor is still loaded and mounted even when hidden, so this is a space-saving feature, not a lazy-loading optimization. No extra storage is written to the device by toggling a disclosure.

Grouped controls participate in the existing live-value patch path. Matching control sets are updated in place. A genuine visible-schema change follows the structural-render path with the existing edit deferral. No command handler or motion ownership changes were made.

## Tests

`src/tests/watchtower_ui_smoke.py` runs actual UI modules and CSS in Chromium, using an offline page with mocked HTTP responses and browser-storage backing. It uses a temporary copy of the UI with test hooks and suppresses application boot; it does not modify the working UI or contact a device. Run `python src/tests/watchtower_ui_smoke.py` with Python Playwright and Chromium available. Set `CHROMIUM` to the browser executable if needed. If using the Playwright-installed browser, omit that variable and ensure the browser is installed.

`MOTOR_UI_TEST_RESULTS.txt` contains the output of the executed offline smoke test and Node module syntax check. Live firmware HTTP/WebSocket transport, generated asset bundling, device caching, and hardware operation have not been tested with this UI change.

## Proposed next architectural step (not implemented)

Use a new child-module role such as `MotorProgram`, and `MotorProgramBase`, `CrazyProgram`, `GravityProgram`. The existing `MotionProfile` is already a low-level per-move planner configuration; high-level movement sequences deserve a distinct name.

Watchtower retains the time source, normal tracking, active-program selection, return-to-normal, motion IDs, controller transitions, fault/abort handling and all execution through the owning KinematicsLayer. Children own their parameters and program state and generate validated movement requests; they neither claim drivers nor start backends. Only one program is active. The parent's explicit start command, not the enable toggle or a tab click, starts it. Programs stop safely before replacement or script reload. Protection must cover the entire active session, including gaps between motions when MotorService may be idle. If a program disappears or is disabled, stop safely rather than dereferencing a stale child pointer.

Crazy owns random distance, speed, pause, duration and completion policy. Gravity owns its equilibrium and per-hand swing state, MoonLive loader and script diagnostics. Common request fields can express a physical target, speed or requested duration, profile kind, and next eligible time. The parent still preflights and launches using the existing planner and driver APIs.

The existing UI displays tabs only for top-level containers in `renderModuleTree()`. A Watchtower nested below KinematicsLayer will need an explicit opt-in to the existing `renderChildTabs()` helper, or collapsible child cards, rather than expecting child roles alone to produce tabs. The parent command panel must remain visible regardless of the selected child. This UI update already exempts grouped command panels from the automatic collapse applied to nested child-hosting modules.

Moving the flat settings to children changes the state-document paths. Preserve existing saved settings with a deliberate migration and regression tests; do not silently reset them. A separate commit can then retire the parent legacy mode-specific fields and provide a generic program selector plus start/normal/stop/abort controls. The motor backend and `MotionProfile` need not change for this restructuring.

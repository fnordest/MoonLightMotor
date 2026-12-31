# Motor preview — UI update

## Install

Extract the archive into the repository root, preserving paths. It contains complete replacements for the four existing UI files and the new `motor-preview.js` module and offline browser test. The optional `MOTOR_PREVIEW.patch` is relative to the integrated source archive with all overlays through `motor_live_controls_update.zip` applied. If your working tree has changed, review and merge the patch instead of overwriting local UI edits.

Rebuild the embedded UI using the ordinary ESP-IDF build (`idf.py build`, then `idf.py flash monitor`). The new JavaScript module is imported by `app.js`, just like `preview3d.js`; no new separately served HTTP asset is intended. If your build does not regenerate the embedded UI after source changes, use the project's normal UI regeneration procedure or a clean build. Reload the browser after flashing.

## Use

- Click **Lights** in the existing preview toolbar to change to **Motors**; click again to return to Lights. The toggle appears only on a motor-enabled source tree with the three motor roots.
- The motor view selector offers **All motor axes** and each assigned `ClockLayout` or `MSLayout` kinematic layer. The first visit selects the first available kinematic layer. The browser remembers the preview type and explicit view choice.
- Watchtower draws the dial at its own reported angle and both hands at their absolute reported orientations relative to the tower. The fixed mark at the top belongs to the tower. Accumulated position is displayed separately, including negative and multi-turn values. The clock readout is the controller's internal time, not inferred from the hands.
- MasterSlave shows each physical axis's travel, soft limits, reported position, switches, and the controller's common travel range, ratio, offset and synchronization error. The rails are scaled by each axis's own physical travel. All axes shows standalone linear and rotary drivers as well.
- Unknown and restored references do not draw confirmed position markers. A restored number is labeled not confirmed. Disabled/unavailable axes are labeled and disconnected previews clear their position graphics.
- The preview is read-only. Nothing in it changes a motor setting or issues a motion command. Stop, abort and other controls stay in the normal module cards / ControlModule.

## Architecture

Uses existing `/ws` full state and early value patches, with the physical layout's `position` and `positionStatus` controls as the source of position. Driver and layout assignments are resolved from the existing hidden name controls. No C++ changes, extra telemetry protocol, polling, or new WebSocket endpoint. The browser coalesces rendering into animation frames; only changed displayed data causes a redraw. The light `/wsp` stream stops in motor mode and resumes in light mode. The light WebGL loop also stops when its canvas is hidden. The original preview's dock / popup / under-card / resize behavior is reused.

Motor mode temporarily subscribes to MotorLayout, MotorDrivers and Kinematics in addition to the selected root. The unused standalone PreviewDriver subscription is omitted to fit the server's existing eight-name budget. The other existing background subscriptions remain. Hiding the pane releases the added motor roots; the selected card root remains subscribed as before. The existing browser-tab hibernation behavior is unchanged.

The upstream early-value patch path is paced at 40 ms, with a four-module pending queue and a one-second periodic fallback. This is **not a guaranteed 25 Hz sampling rate**: load, network transport, and concurrent updates can reduce it or stagger the axes. There is no interpolation/extrapolation or atomic multi-axis frame in this first version. Positions come from step tracking, not actual encoder/shaft measurements. No 3D geometry, simultaneous light + motor pane, motor GIF recording, or motor command editing is introduced.

## Tests

`node --check src/ui/app.js`, `node --check src/ui/motor-preview.js`, `node --check src/ui/preview3d.js`.

With Python Playwright and Chromium installed:

```sh
python src/tests/motor_preview_smoke.py
python src/tests/watchtower_ui_smoke.py
```

Optional: set `MOTOR_PREVIEW_SHOTS` to an existing directory to save two screenshots of the mock motor state. The browser tests execute the actual UI source with mocked device WebSocket/HTTP messages; they are not hardware or firmware tests. See `MOTOR_PREVIEW_TEST_RESULTS.txt` for the actual output.

Baseline: reconstructed from `moonlight_motor_integrated_src.zip` and the subsequent overlays through `motor_live_controls_update.zip`. No fresh remote checkout or ESP-IDF/UI bundler build was performed. The supplied source tree did not contain `moondeck/build/bundle_ui.py`. Hardware validation is needed for actual refresh rates and the embedded build.

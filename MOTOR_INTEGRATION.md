# MoonLightMotor integration

## Baseline and scope

This update is based on the uploaded `MoonLightMotor-main.zip` (December 18, 2026 source snapshot), which contains only `MoonLightMotor/src/`. It reconstructs the motor domain from `moonlight_motor5.zip` plus `motor_configuration_profiles.zip` (service/planner/backends) and the rotary, three-axis, controller, runtime and tracking updates, applied in order. It retains the new MoonLight core rather than replacing it with older versions.

The overlay archive contains only new or changed files, all complete, with paths relative to the repository root. The full source snapshot contains the entire integrated `src/` directory. Both have this guide and the native test log. Neither contains a complete ESP-IDF project or firmware binary. No remote repository was changed.

## Install in the existing fork

1. Commit or back up your working project and export its existing motor configuration. Work on a separate migration branch.
2. Extract the overlay archive at the repository root (the directory containing `src/`). Overwrite the seven modified upstream source files and add the motor extension, services, platform files and tests. Do not copy the old Scheduler or StateDocument over the new ones.
3. Integrate `src/motor/sources.cmake` into your ESP32 component CMake file as described below. Build with your existing supported ESP32-S3 SDK/project configuration. No new GPTimer dependency is needed.

## ESP32 component build integration

The supplied upload does not contain `esp32/main/CMakeLists.txt`, project manifests, the SDK config or the UI bundler. These instructions show the additions to make in the actual project's existing CMake file, not a fabricated complete replacement. If your component is `esp32/main`, the relative path below is correct. If your CMake file is elsewhere, adjust the include path to the project's `src/motor/sources.cmake`.

Before the existing `idf_component_register(...)` call:

```cmake
if(IDF_TARGET STREQUAL "esp32s3")
    include("${CMAKE_CURRENT_LIST_DIR}/../../src/motor/sources.cmake")
endif()
```

Append `${MM_MOTOR_SOURCES}` to the existing `SRCS` list and `${MM_MOTOR_REQUIRES}` to the existing `REQUIRES` (or `PRIV_REQUIRES`) list. Keep the existing source lists and dependencies intact. Do not add the motor files a second time if you already list them explicitly.

After `idf_component_register(...)`:

```cmake
if(IDF_TARGET STREQUAL "esp32s3")
    target_compile_definitions(${COMPONENT_LIB} PRIVATE MM_ENABLE_MOTORS=1)
endif()
```

This enables the motor module registry and composition root only on the previously tested S3 target. Other targets continue to compile the normal MoonLight registry and main without the motor sources. This is intentionally conservative; other ESP32 targets have not been tested.

Reconfigure/build using your existing ESP-IDF project, for example from its ESP32 project directory:

```sh
idf.py reconfigure
idf.py build
```

Use the existing target/configuration (do not reset a known-good sdkconfig unnecessarily). The supplied source tree is not by itself a complete project; the normal project must provide UI embedding and its other generated assets. The motor CMake fragment has not been validated by an ESP-IDF build here.

## Changes

- `MoonModule.h`: append the seven motor roles, preserve existing role numeric values (including DeviceGroup), add the ancestor/subtree mutation hooks and motor ownership hook.
- `Scheduler.cpp`: restore checks on normal and live control writes and on enabled-state changes, preserve live write inheritance and prepare scopes.
- `StateDocument.cpp`: apply the mutation checks to request validation, creation, deletion, replacement, stored/deferred controls, disabling, renaming and reordering. Existing stored-file skip semantics remain; boot load stays allowed.
- `HttpServerModule.cpp`: guard the direct module move endpoint, which does not pass through StateDocument.
- `ModuleFactory.h`: motor-role display labels without enlarging the module name buffer.
- `module_types.cpp` and `main.cpp`: register 17 motor types, wire the singleton MotorService under Services, and add the MotorLayout, MotorDrivers, MotorEffects and Kinematics roots in dependency order. The service is explicitly named `MotorService`. Only the code-wired service can become the active singleton; extra editable instances do not take over.
- `MotorLayoutBase.h`: use the new markDirty() persistence hook; remove direct calls to the now-private FilesystemModule::noteDirty(). Keep the five-minute automatic continuous-rotary checkpoint limit.
- `MotorService`/`MotorDriverBase`: re-enable the service at prepare and permit driver release to clean up its registered handle even after the singleton pointer is cleared. The code-wired service cannot be deleted/replaced/renamed. MotorService continues to outlive its drivers in the boot tree.
- MotorDriverBase, MotorEffectsLayer, KinematicsLayer, MasterSlave, Watchtower: update name-based references when the new framework sends an onModuleRenamed notification. The registered physical layout name follows a rename without releasing the driver. All three kinematics assignments, including the inactive third assignment, are updated.
- `MotorPlatform.h` and `platform_esp32_motor.cpp`: a narrow backend-selection/randomness seam. On ESP32 it returns the same static backend implementations and calls esp_random(). Watchtower uses the new platform::uptimeUs() clock, which retains monotonic timing. No NTP is added.
- `platform_esp32_mcpwm.cpp`: remove a stale, unused include of the removed GPTimer backend. RMT and MCPWM pulse/PCNT logic otherwise unchanged. MotionPlanner and CoordinatedMotionPlanner unchanged.
- All original motor controls and factory keys used by the restored motor code remain intact. MotorDriver and McpwmMotorDriver are the registered driver type keys; LinearMotorLayout, RotaryLayout, KinLayer, MSLayout, ClockLayout, MasterSlave and Watchtower are registered. If a local config uses another legacy type alias, adapt it rather than silently changing the existing keys. The old service name may differ; remove any redundant non-wired MotorService from the stored Services configuration if necessary. Saved positions remain unconfirmed until referenced.

## Native regression tests (reproducible)

From the repository root on Linux or a shell with GCC 14 / compatible C++20 compiler:

```sh
bash src/tests/run_motor_smoke.sh
```

Optional: `CXX=g++-14 bash src/tests/run_motor_smoke.sh`.

The script compiles actual new framework control, scheduler and state-document sources and links the actual motor classes with a deterministic fake motor backend and minimal host platform functions. It also checks main and registration with motors enabled and disabled. A temporary declaration matching the generated UI table is used for HTTP syntax checking because the uploaded archive lacks the UI bundler and generated header. It is not shipped as a firmware header. The existing planner suite checks 32 cases; the integration test prints 16 PASS groups, plus two syntax checks. The simulated 12-hour run advances the clock in 200 ms increments, checks that the controller stays in normal mode, and counts 289 dirty-hook notifications. This is not a measurement of flash writes, real-time CPU performance, actual pulses or mechanical position.

The test exercises the framework APIs, not real HTTP requests, the full filesystem, the render worker, the vendor drivers or network behavior. The simulated backend does not model acceleration/interrupt timing. No complete ESP-IDF link, flash, or hardware test was possible in the supplied environment. The exact test output is in `MOTOR_TEST_RESULTS.txt`.

## Hardware validation order

1. Build on your normal S3 setup; check the boot tree, UI, motor type picker and restored names. Keep the axes mechanically safe and re-reference before enabling motion.
2. Test one linear axis on each backend, including limited travel, stop and abort. Verify both direction signs and PCNT counts.
3. Test MasterSlave with both driver combinations. Test speed changes, reversal, synchronization, abort and blocked configuration writes while moving.
4. Test three rotary axes and Watchtower normal/crazy/return modes at reduced speeds. Confirm rename only when idle; inspect assignments and references. Test stopping and service disable/re-enable at rest.
5. Repeat long-duration hardware operation and inspect logs, actual position, available RMT/PCNT/MCPWM resources and memory under simultaneous LED/network use.

Existing software mutation protection is not a hardware interlock. It does not guard arbitrary direct writes from custom C++ or every possible multi-action document transaction; do not combine calibration changes and motion-start commands in one document, and keep a hardware emergency stop appropriate to the mechanism. New platform resource contention is unverified. NTP/local-time integration remains intentionally deferred until this firmware is verified.

Uploaded source archive SHA-256: 592478a26c3dcf330c0daca9bd83466a9508856839f66699f1d3c5f5b40cd16e

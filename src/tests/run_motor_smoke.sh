#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
build=$(mktemp -d)
trap 'rm -rf "$build"' EXIT
cxx=${CXX:-g++}
flags=(-std=c++20 -I. -Iplatform/host -O1 -g)
# The uploaded src-only snapshot omits the generated UI asset header and its bundler.
# For a syntax-only check, use a temporary declaration matching embed_ui.cmake's generated table.
# Never install this placeholder into the firmware source tree.
mkdir -p "$build/ui"
cat > "$build/ui/ui_embedded.h" <<'HEADER'
#pragma once
#include <cstdint>
#include <cstddef>
namespace mm::ui {
struct EmbeddedFile { const char* name; const char* contentType; const uint8_t* data; size_t len; bool gzipped; const char* etag; };
constexpr EmbeddedFile kFiles[] = {{"test", "text/plain", nullptr, 0, false, "test"}};
}
HEADER
"$cxx" "${flags[@]}" -I"$build" -DMM_ENABLE_MOTORS=1 -fsyntax-only main.cpp module_types.cpp core/system/HttpServerModule.cpp
printf 'PASS: syntax check with motors enabled (HTTP UI assets stubbed)\n'
"$cxx" "${flags[@]}" -fsyntax-only main.cpp module_types.cpp
printf 'PASS: syntax check with motors disabled\n'
"$cxx" "${flags[@]}" -Icore/services tests/motor_planner_smoke.cpp core/services/MotionPlanner.cpp -o "$build/planner"
"$build/planner"
"$cxx" "${flags[@]}" tests/motor_integration_smoke.cpp core/services/{MotorService,MotionPlanner}.cpp core/module/{Control,MoonModule,ModuleResource,Scheduler,StateDocument}.cpp core/util/{JsonSink,JsonUtil,parse}.cpp core/moonlive/{MoonLive,MoonLiveCompiler,MoonLiveSpill}.cpp platform/host/{moonlive_asm_x86_64,moonlive_emit_x86_64,moonlive_asm_arm64,moonlive_emit_arm64}.cpp -o "$build/integration"
"$build/integration"

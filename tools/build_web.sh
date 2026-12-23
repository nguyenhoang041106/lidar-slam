#!/bin/sh
# Compiles the engine to web/slam.wasm. Needs Emscripten (em++) on the path.
# The compiled file is checked in, so this is only needed after changing the C++ code.
set -e
cd "$(dirname "$0")/.."
em++ -std=c++20 -O3 -DNDEBUG -Isrc \
  apps/web_api.cpp src/core/*.cpp src/sim/*.cpp src/nav/*.cpp src/io/scan_log.cpp \
  -o web/slam.wasm --no-entry -sSTANDALONE_WASM -sALLOW_MEMORY_GROWTH -sINITIAL_MEMORY=33554432 \
  -sFILESYSTEM=0
ls -l web/slam.wasm

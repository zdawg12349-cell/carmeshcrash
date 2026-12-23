#!/bin/bash
# C -> WebAssembly. Output is embedded as base64 in src/physics/wasm.js so no server is needed.
set -e; cd "$(dirname "$0")/.."; mkdir -p build
clang --target=wasm32 -O3 -ffast-math -fno-finite-math-only -msimd128 -mbulk-memory -nostdlib -fno-builtin-memset -fno-builtin-memcpy -Wall -Wno-unused-function -Wl,--no-entry -Wl,--export-memory -Wl,--initial-memory=16777216 -Wl,-z,stack-size=262144 -o build/physics.wasm src/physics/physics.c
echo "export default '$(base64 -w0 build/physics.wasm)';" > src/physics/wasm.js
ls -la build/physics.wasm

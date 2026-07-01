#!/usr/bin/env bash
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR="${SCRIPT_DIR}/cpp/build"
PYTHON_BIN="${PYTHON:-python}"
cmake -S "${SCRIPT_DIR}/cpp" -B "${BUILD_DIR}" -DPython3_EXECUTABLE="$(command -v "${PYTHON_BIN}")" -DCMAKE_BUILD_TYPE=Release
cmake --build "${BUILD_DIR}" -j"$(nproc)"

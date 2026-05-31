#!/usr/bin/env bash
# Build robot_kinematics pybind11 module for the active Python (venv recommended).
set -euo pipefail
cd "$(dirname "$0")"

if [[ -n "${VIRTUAL_ENV:-}" && -x "${VIRTUAL_ENV}/bin/python" ]]; then
  PY="${VIRTUAL_ENV}/bin/python"
elif [[ -x "../../.venv/bin/python" ]]; then
  PY="$(cd ../.. && pwd)/.venv/bin/python"
else
  PY="$(command -v python3.14 || command -v python3.12 || command -v python3)"
fi

if ! "$PY" -c 'import sys; exit(0 if sys.version_info >= (3, 10) else 1)'; then
  echo "Need Python 3.10+ (same interpreter you use for AR4.py)" >&2
  exit 1
fi

"$PY" -m pip install -q pybind11

if ! command -v cmake >/dev/null 2>&1; then
  echo "cmake not found. Install with: brew install cmake ninja" >&2
  exit 1
fi

PYBIND11_DIR=$("$PY" -c "import pybind11; print(pybind11.get_cmake_dir())")
GEN="Ninja"
if ! command -v ninja >/dev/null 2>&1; then
  GEN="Unix Makefiles"
fi

rm -rf build
cmake -S . -B build -G "$GEN" \
  -DCMAKE_BUILD_TYPE=Release \
  -DPYTHON_EXECUTABLE="$PY" \
  -Dpybind11_DIR="$PYBIND11_DIR"
cmake --build build --parallel

SO=$(find build -maxdepth 1 -name 'robot_kinematics*.so' -o -name 'robot_kinematics*.dylib' | head -1)
if [[ -z "$SO" ]]; then
  echo "Build finished but no robot_kinematics shared library found in build/" >&2
  exit 1
fi

cp -f "$SO" ../
echo "Installed $(basename "$SO") -> ARrobots/"

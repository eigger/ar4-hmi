#!/usr/bin/env bash
# Create a macOS venv with Python 3.10+ and install AR4 dependencies.
set -euo pipefail
cd "$(dirname "$0")"

PY=""
for candidate in python3.14 python3.13 python3.12 python3.11 python3.10; do
  if command -v "$candidate" >/dev/null 2>&1; then
    ver=$("$candidate" -c 'import sys; print(sys.version_info[:2])')
    if "$candidate" -c 'import sys; exit(0 if sys.version_info >= (3, 10) else 1)'; then
      PY=$candidate
      break
    fi
  fi
done

if [[ -z "$PY" ]]; then
  if [[ -x /opt/homebrew/bin/python3.14 ]]; then
    PY=/opt/homebrew/bin/python3.14
  elif [[ -x /opt/homebrew/bin/python3.12 ]]; then
    PY=/opt/homebrew/bin/python3.12
  else
    echo "Python 3.10+ not found. Install with: brew install python@3.14" >&2
    exit 1
  fi
fi

echo "Using: $PY ($("$PY" --version))"

py_minor=$("$PY" -c 'import sys; print(f"{sys.version_info.major}.{sys.version_info.minor}")')
if ! "$PY" -c "import _tkinter" 2>/dev/null; then
  if command -v brew >/dev/null 2>&1; then
    echo "tkinter missing — installing python-tk@${py_minor} via Homebrew..."
    brew install "python-tk@${py_minor}" || brew install python-tk
  else
    echo "tkinter not available. On macOS run: brew install python-tk@${py_minor}" >&2
    exit 1
  fi
fi

if [[ -d .venv ]]; then
  venv_py=$(.venv/bin/python3 -c 'import sys; print(".".join(map(str, sys.version_info[:2])))' 2>/dev/null || echo "")
  need_py=$("$PY" -c 'import sys; print(".".join(map(str, sys.version_info[:2])))')
  if [[ "$venv_py" != "$need_py" ]] || ! .venv/bin/python3 -c 'import sys; exit(0 if sys.version_info >= (3, 10) else 1)' 2>/dev/null; then
    echo "Removing old .venv (Python $venv_py is too old or mismatched)."
    rm -rf .venv
  fi
fi

"$PY" -m venv .venv
.venv/bin/python3 -m pip install --upgrade pip
.venv/bin/pip install -r requirements.txt

echo "Building robot_kinematics (C++ extension)..."
if ! command -v cmake >/dev/null 2>&1; then
  brew install cmake ninja
fi
export VIRTUAL_ENV="$(pwd)/.venv"
bash ARrobots/src/build_kinematics.sh

echo ""
echo "Done. Run:"
echo "  source .venv/bin/activate"
echo "  python AR4.py"

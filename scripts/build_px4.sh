#!/usr/bin/env bash
# Clone (pinned) and build PX4 SITL for this demo. Idempotent.
#
# Pins v1.18.0. Builds with a dedicated Python 3.12 venv because PX4's build
# tooling (empy, kconfiglib, pyros-genmsg) does not yet have wheels for the
# Python 3.14 that is default on this machine.
set -euo pipefail

PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
PX4_TAG="${PX4_TAG:-v1.18.0}"

if [ ! -d "$PX4_DIR/.git" ]; then
  echo "==> cloning PX4 $PX4_TAG (shallow, ~1GB)"
  git clone --depth 1 --branch "$PX4_TAG" --recurse-submodules --shallow-submodules \
    https://github.com/PX4/PX4-Autopilot.git "$PX4_DIR"
fi

cd "$PX4_DIR"
# A build started while submodules are still fetching fails with
# "Micro-XRCE-DDS-Client does not appear to contain CMakeLists.txt". Make sure first.
echo "==> ensuring submodules"
git submodule update --init --recursive --depth 1

BUILD_VENV="$PX4_DIR/.px4build"
if [ ! -x "$BUILD_VENV/bin/python" ]; then
  echo "==> creating Python 3.12 build env"
  uv venv --python 3.12 "$BUILD_VENV"
  uv pip install --python "$BUILD_VENV/bin/python" -r Tools/setup/requirements.txt
fi

echo "==> building px4_sitl_default"
PATH="$BUILD_VENV/bin:$PATH" make px4_sitl_default -j"$(sysctl -n hw.ncpu)"
echo "==> built: $PX4_DIR/build/px4_sitl_default/bin/px4"

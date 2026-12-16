#!/usr/bin/env bash
# Builds Peryton GCS = QGroundControl (pinned release) + gcs/custom.
#
#   gcs/build.sh deps      # once: system packages + Qt (Ubuntu 22.04/24.04)
#   gcs/build.sh           # configure + build  -> gcs/.build/PerytonGCS
#   gcs/build.sh run       # build and launch
#
# Uses QGC's own installers, so Qt / GStreamer versions always match what QGC expects.
set -euo pipefail

QGC_TAG="${QGC_TAG:-v5.1.5}"
HERE="$(cd "$(dirname "$0")" && pwd)"
QGC_DIR="${QGC_DIR:-$HERE/.qgc}"
BUILD_DIR="${BUILD_DIR:-$HERE/.build}"
QT_ROOT="${QT_ROOT:-$HOME/Qt}"

fetch_qgc() {
  if [[ ! -d "$QGC_DIR/.git" ]]; then
    git clone --recursive --depth 1 -b "$QGC_TAG" https://github.com/mavlink/qgroundcontrol.git "$QGC_DIR"
  fi
  # Overlay our plugin as QGC's custom build directory
  rm -rf "$QGC_DIR/custom"
  cp -r "$HERE/custom" "$QGC_DIR/custom"
}

qt_version() { python3 -c "import json;print(json.load(open('$QGC_DIR/.github/build-config.json'))['qt']['version'])"; }
qt_modules() { python3 -c "import json;print(json.load(open('$QGC_DIR/.github/build-config.json'))['qt']['modules'])"; }

deps() {
  fetch_qgc
  sudo python3 "$QGC_DIR/tools/setup/install_dependencies" --platform debian
  python3 "$QGC_DIR/tools/setup/install_qt.py" install --version "$(qt_version)" --host linux \
    --arch linux_gcc_64 --modules "$(qt_modules)" --outdir "$QT_ROOT"
}

build() {
  fetch_qgc
  local qt="$QT_ROOT/$(qt_version)/gcc_64"
  [[ -d "$qt" ]] || { echo "Qt $(qt_version) not found at $qt; run: gcs/build.sh deps"; exit 1; }
  cmake -S "$QGC_DIR" -B "$BUILD_DIR" -G Ninja -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_PREFIX_PATH="$qt" -DQGC_CUSTOM_DIR=custom
  cmake --build "$BUILD_DIR" --parallel
  echo "Built: $(find "$BUILD_DIR" -maxdepth 2 -type f -name 'PerytonGCS*' -perm -u+x | head -1)"
}

case "${1:-build}" in
  deps)  deps ;;
  build) build ;;
  run)   build; "$(find "$BUILD_DIR" -maxdepth 2 -type f -name 'PerytonGCS*' -perm -u+x | head -1)" ;;
  *)     echo "usage: $0 [deps|build|run]"; exit 1 ;;
esac

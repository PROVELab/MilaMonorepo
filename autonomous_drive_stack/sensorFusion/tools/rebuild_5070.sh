#!/usr/bin/env bash
# Reconfigure and rebuild the Isaac Sim fusion + Path-Creation object-grid
# executables on the 5070 after source files have been copied there.
#
# Run on the 5070:
#   bash rebuild_5070.sh
#
# Optional environment overrides:
#   MILA_REPO_DIR=/other/MilaMonorepo MILA_BUILD_DIR=/tmp/mila-build bash rebuild_5070.sh
#   MILA_RUN_TESTS=1 bash rebuild_5070.sh

set -euo pipefail

: "${MILA_REPO_DIR:=$HOME/MilaMonorepo}"
: "${MILA_BUILD_DIR:=$HOME/mila-fusion-build}"
: "${MILA_PIXI_MANIFEST:=$HOME/mila-ros-env/pixi.toml}"
: "${MILA_BUILD_JOBS:=4}"
: "${MILA_RUN_TESTS:=0}"

if [[ -x "${MILA_PIXI_BIN:-$HOME/.pixi/bin/pixi}" ]]; then
    PIXI_BIN="${MILA_PIXI_BIN:-$HOME/.pixi/bin/pixi}"
elif command -v pixi >/dev/null 2>&1; then
    PIXI_BIN="$(command -v pixi)"
else
    echo 'error: Pixi was not found. Set MILA_PIXI_BIN or install Pixi first.' >&2
    exit 1
fi

SOURCE_DIR="$MILA_REPO_DIR/autonomous_drive_stack"
[[ -d "$SOURCE_DIR" ]] || { echo "error: source directory not found: $SOURCE_DIR" >&2; exit 1; }
[[ -f "$MILA_PIXI_MANIFEST" ]] || { echo "error: Pixi manifest not found: $MILA_PIXI_MANIFEST" >&2; exit 1; }

echo "Configuring from: $SOURCE_DIR"
echo "Build directory:  $MILA_BUILD_DIR"
"$PIXI_BIN" run --manifest-path "$MILA_PIXI_MANIFEST" \
    cmake -S "$SOURCE_DIR" -B "$MILA_BUILD_DIR" -G Ninja \
    -DMILA_BUILD_OUSTER=OFF -DMILA_BUILD_TESTS=ON

echo "Building mila_ros and mila_object_grid..."
"$PIXI_BIN" run --manifest-path "$MILA_PIXI_MANIFEST" \
    cmake --build "$MILA_BUILD_DIR" --target mila_ros mila_object_grid -j "$MILA_BUILD_JOBS"

if [[ "$MILA_RUN_TESTS" == 1 ]]; then
    echo 'Running CTest...'
    "$PIXI_BIN" run --manifest-path "$MILA_PIXI_MANIFEST" \
        ctest --test-dir "$MILA_BUILD_DIR" --output-on-failure
fi

echo
echo 'Build complete.'
echo "Fusion node:       $MILA_BUILD_DIR/mila_ros"
echo "Object-grid node:  $MILA_BUILD_DIR/mila_object_grid"

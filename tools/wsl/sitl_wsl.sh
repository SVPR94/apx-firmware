#!/usr/bin/env bash
# SPDX-License-Identifier: CC-BY-NC-4.0
# Copyright (c) 2026 Savita Pawar <savitapawar0402@gmail.com>
# Author: Savita Pawar (SVPR94)
# Created: 2026
# SITL + Gazebo for a Windows checkout, run inside WSL2 (Ubuntu 22.04).
# Called by tools/setup_windows_env.ps1 -WithSimulator and
# tools/run_sitl_windows.ps1; it can also be run by hand inside WSL.
#
# The Windows working copy is mirrored into the Linux file system
# (default ~/apx-firmware): building on /mnt/c is several times slower, and
# a Windows checkout may carry CRLF line endings that bash cannot run.
# Everything else is the unchanged Linux flow: tools/setup_ubuntu_env.sh,
# the "sitl" CMake preset and sitl/sim_vehicle.py.
#
# Usage:  sitl_wsl.sh <source dir> <command> [sim_vehicle.py args...]
#   sync     mirror <source dir> into $APX_WSL_TREE (default ~/apx-firmware)
#   setup    sync + tools/setup_ubuntu_env.sh --with-gazebo
#   build    sync + cmake --preset sitl + build
#   run      build + python3 sitl/sim_vehicle.py <args>

set -euo pipefail

SRC="${1:?usage: sitl_wsl.sh <source dir> sync|setup|build|run [args...]}"
CMD="${2:?usage: sitl_wsl.sh <source dir> sync|setup|build|run [args...]}"
shift 2
TREE="${APX_WSL_TREE:-${HOME}/apx-firmware}"

log() { echo -e "\033[1;34m[APX WSL]\033[0m $*"; }
die() { echo -e "\033[1;31m[APX WSL] ERROR:\033[0m $*" >&2; exit 1; }

[[ -d "${SRC}" ]] || die "source directory not found: ${SRC}"

do_sync() {
    if ! command -v rsync >/dev/null; then
        log "Installing rsync..."
        sudo apt-get update -qq && sudo apt-get install -y -qq rsync
    fi
    log "Syncing ${SRC} -> ${TREE}"
    mkdir -p "${TREE}"
    # Host-only and generated trees stay on their own side.
    rsync -a --delete \
        --exclude '/build/' --exclude '/.venv/' --exclude '/.tools/' \
        --exclude '/platforms/zephyr/workspace/' --exclude '/platforms/stm32h7/toolchain/' \
        --exclude '/.git/' --exclude '__pycache__/' \
        "${SRC}/" "${TREE}/"
    # Scripts must be LF for bash/python shebangs (see .gitattributes).
    find "${TREE}" -type f \( -name '*.sh' -o -name '*.py' \) -not -path '*/build/*' \
        -exec sed -i 's/\r$//' {} +
    find "${TREE}" -type f -name '*.sh' -not -path '*/build/*' -exec chmod +x {} +
}

do_build() {
    cd "${TREE}"
    log "Configuring and building SITL (cmake --preset sitl)..."
    cmake --preset sitl
    cmake --build build/sitl -j"$(nproc)"
}

case "${CMD}" in
    sync)  do_sync ;;
    setup)
        do_sync
        cd "${TREE}"
        log "Running tools/setup_ubuntu_env.sh --with-gazebo ..."
        tools/setup_ubuntu_env.sh --with-gazebo
        ;;
    build) do_sync; do_build ;;
    run)
        do_sync; do_build
        cd "${TREE}"
        log "Starting: python3 sitl/sim_vehicle.py $*"
        log "Ground station on Windows: TCP 127.0.0.1:5760"
        exec python3 sitl/sim_vehicle.py "$@"
        ;;
    *) die "unknown command '${CMD}' (sync|setup|build|run)" ;;
esac

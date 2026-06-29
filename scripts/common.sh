#!/usr/bin/env bash

set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PROJECT_NAME="clsm-ctrl-firmware"
BUILD_TYPE="${BUILD_TYPE:-Debug}"
BUILD_DIR="${ROOT_DIR}/build/${BUILD_TYPE}"
ELF_PATH="${BUILD_DIR}/${PROJECT_NAME}.elf"
OPENOCD_INTERFACE_CFG="${OPENOCD_INTERFACE_CFG:-interface/cmsis-dap.cfg}"
OPENOCD_TARGET_CFG="${OPENOCD_TARGET_CFG:-target/stm32f4x.cfg}"
OPENOCD_BIN="${OPENOCD_BIN:-openocd}"
CMAKE_BIN="${CMAKE_BIN:-cmake}"
GDB_BIN="${GDB_BIN:-arm-none-eabi-gdb}"

require_tool() {
    local tool="$1"
    if ! command -v "${tool}" >/dev/null 2>&1; then
        echo "Missing required tool: ${tool}" >&2
        exit 1
    fi
}

wait_for_tcp_port() {
    local host="$1"
    local port="$2"
    local timeout_seconds="${3:-15}"
    local deadline=$((SECONDS + timeout_seconds))

    while (( SECONDS < deadline )); do
        if exec 3<>"/dev/tcp/${host}/${port}" 2>/dev/null; then
            exec 3>&-
            exec 3<&-
            return 0
        fi
        sleep 0.2
    done

    echo "Timed out waiting for ${host}:${port}" >&2
    return 1
}

build_firmware() {
    require_tool "${CMAKE_BIN}"
    "${CMAKE_BIN}" --preset "${BUILD_TYPE}"
    "${CMAKE_BIN}" --build --preset "${BUILD_TYPE}"
}

assert_elf_exists() {
    if [[ ! -f "${ELF_PATH}" ]]; then
        echo "ELF not found: ${ELF_PATH}" >&2
        echo "Run build first: ./scripts/build.sh" >&2
        exit 1
    fi
}

#!/usr/bin/env bash

set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "${SCRIPT_DIR}/common.sh"

MODE="run"
if [[ "${1:-}" == "--debug" ]]; then
    MODE="debug"
    shift
fi

if [[ "${1:-}" == "--no-build" ]]; then
    shift
else
    build_firmware
fi

require_tool "${OPENOCD_BIN}"

if [[ "${MODE}" == "debug" ]]; then
    require_tool "${GDB_BIN}"
    assert_elf_exists

    "${OPENOCD_BIN}" \
        -f "${OPENOCD_INTERFACE_CFG}" \
        -f "${OPENOCD_TARGET_CFG}" \
        > /tmp/openocd-cm-ctrl.log 2>&1 &
    OPENOCD_PID=$!

    cleanup() {
        if kill -0 "${OPENOCD_PID}" >/dev/null 2>&1; then
            kill "${OPENOCD_PID}" >/dev/null 2>&1 || true
        fi
    }
    trap cleanup EXIT

    wait_for_tcp_port 127.0.0.1 3333 20

    "${GDB_BIN}" "${ELF_PATH}" \
        -ex "target extended-remote :3333" \
        -ex "monitor reset halt" \
        -ex "load" \
        -ex "break main" \
        -ex "continue"
else
    "${OPENOCD_BIN}" \
        -f "${OPENOCD_INTERFACE_CFG}" \
        -f "${OPENOCD_TARGET_CFG}" \
        -c "init; reset run; shutdown"

    echo "Target is running."
fi

#!/usr/bin/env bash

set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "${SCRIPT_DIR}/common.sh"

if [[ "${1:-}" == "--no-build" ]]; then
    shift
else
    build_firmware
fi

require_tool "${OPENOCD_BIN}"
assert_elf_exists

"${OPENOCD_BIN}" \
    -f "${OPENOCD_INTERFACE_CFG}" \
    -f "${OPENOCD_TARGET_CFG}" \
    -c "program ${ELF_PATH} verify reset exit"

echo "Flash done: ${ELF_PATH}"

#!/usr/bin/env bash

set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "${SCRIPT_DIR}/common.sh"

if [[ -d "${BUILD_DIR}" ]]; then
    rm -rf "${BUILD_DIR}"
    echo "Removed build cache: ${BUILD_DIR}"
else
    echo "Build cache not found: ${BUILD_DIR}"
fi

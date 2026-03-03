#!/usr/bin/env bash
set -euo pipefail

# Build-phase helper.
# If URDFKIT_PINOCCHIO_AUTO_BUILD=1 and required artifacts are missing,
# this script triggers build-pinocchio-apple.sh.

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
VENDOR_DIR="${ROOT_DIR}/Vendor/pinocchio"
PINOCCHIO_SUBMODULE_PATH="${ROOT_DIR}/ThirdParty/pinocchio"
AUTO_BUILD="${URDFKIT_PINOCCHIO_AUTO_BUILD:-1}"
STRICT_BUILD="${URDFKIT_PINOCCHIO_STRICT:-0}"

if [[ "${AUTO_BUILD}" != "1" ]]; then
    echo "Pinocchio auto-build disabled (URDFKIT_PINOCCHIO_AUTO_BUILD=${AUTO_BUILD})."
    exit 0
fi

if [[ ! -d "${PINOCCHIO_SUBMODULE_PATH}" ]]; then
    if command -v git >/dev/null 2>&1 && [[ -d "${ROOT_DIR}/../.git" || -f "${ROOT_DIR}/../.git" ]]; then
        echo "Pinocchio submodule missing. Initializing submodule..."
        git -C "${ROOT_DIR}/.." submodule update --init --recursive URDFKitIKPinocchio/ThirdParty/pinocchio || true
    fi
fi

if [[ -f "${VENDOR_DIR}/include/pinocchio/multibody/model.hpp" ]] \
   && [[ -d "${VENDOR_DIR}/lib" ]] \
   && find "${VENDOR_DIR}/lib" -name 'libpinocchio*.a' -print -quit | grep -q .; then
    echo "Pinocchio artifacts already present in ${VENDOR_DIR}."
    exit 0
fi

if [[ ! -d "${PINOCCHIO_SUBMODULE_PATH}" ]]; then
    echo "Pinocchio source not found at ${PINOCCHIO_SUBMODULE_PATH}. Continuing with Swift fallback."
    exit 0
fi

echo "Pinocchio artifacts missing. Running build script..."
if ! "${SCRIPT_DIR}/build-pinocchio-apple.sh"; then
    if [[ "${STRICT_BUILD}" == "1" ]]; then
        echo "Pinocchio auto-build failed and strict mode is enabled."
        exit 1
    fi
    echo "Pinocchio auto-build failed. Continuing with Swift fallback."
fi

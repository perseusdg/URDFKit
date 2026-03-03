#!/usr/bin/env bash
set -euo pipefail

# Reproducible helper script for building Pinocchio static artifacts for Apple targets.
#
# It builds from an existing local Pinocchio source checkout (with dependencies available
# in CMAKE_PREFIX_PATH or your package manager toolchain), then copies the artifacts into:
#
#   URDFKitIKPinocchio/Vendor/pinocchio/include
#   URDFKitIKPinocchio/Vendor/pinocchio/lib/{macos,visionos-simulator,visionos-device}
#
# Supported platforms:
#   macos, visionos-simulator, visionos-device

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
VENDOR_DIR="${ROOT_DIR}/Vendor/pinocchio"
BUILD_DIR="${ROOT_DIR}/.pinocchio-build"

PINOCCHIO_SRC="${PINOCCHIO_SRC:-${ROOT_DIR}/ThirdParty/pinocchio}"
CMAKE_BIN="${CMAKE_BIN:-cmake}"
NINJA_BIN="${NINJA_BIN:-ninja}"
CMAKE_PREFIX_PATH_VALUE="${CMAKE_PREFIX_PATH:-}"
PLATFORMS="${PLATFORMS:-macos,visionos-simulator,visionos-device}"
if [[ -n "${JOBS:-}" ]]; then
    JOBS="${JOBS}"
else
    JOBS="$(sysctl -n hw.ncpu 2>/dev/null || getconf _NPROCESSORS_ONLN 2>/dev/null || echo 4)"
fi
CREATE_XCFRAMEWORK="${CREATE_XCFRAMEWORK:-1}"

function usage() {
    cat <<EOF
Usage:
  $(basename "$0") [--source <pinocchio-source>] [--platforms <csv>] [--no-xcframework]

Options:
  --source <path>        Local Pinocchio source checkout path
  --platforms <csv>      Comma-separated list: macos,visionos-simulator,visionos-device
  --no-xcframework       Skip xcframework creation
  --help                 Show this help

Environment:
  PINOCCHIO_SRC          Same as --source
  CMAKE_PREFIX_PATH      Dependency prefix path(s) for Eigen/Boost/hpp-fcl/etc.
  PLATFORMS              Same as --platforms
  JOBS                   Parallel build jobs (default: host CPU count)
  CREATE_XCFRAMEWORK     1 (default) or 0

Output:
  ${VENDOR_DIR}
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
    --source)
        PINOCCHIO_SRC="$2"
        shift 2
        ;;
    --platforms)
        PLATFORMS="$2"
        shift 2
        ;;
    --no-xcframework)
        CREATE_XCFRAMEWORK=0
        shift
        ;;
    --help|-h)
        usage
        exit 0
        ;;
    *)
        echo "Unknown option: $1" >&2
        usage
        exit 1
        ;;
    esac
done

if [[ ! -d "${PINOCCHIO_SRC}" ]]; then
    echo "Pinocchio source not found: ${PINOCCHIO_SRC}" >&2
    echo "Set PINOCCHIO_SRC or pass --source." >&2
    exit 1
fi

if ! command -v "${CMAKE_BIN}" >/dev/null 2>&1; then
    echo "cmake not found (${CMAKE_BIN})." >&2
    exit 1
fi
if ! command -v "${NINJA_BIN}" >/dev/null 2>&1; then
    echo "ninja not found (${NINJA_BIN}). Install ninja and re-run." >&2
    exit 1
fi

mkdir -p "${BUILD_DIR}" "${VENDOR_DIR}/include" "${VENDOR_DIR}/lib"

function configure_build_install() {
    local platform="$1"
    local sdk
    local archs
    local deployment
    local system_name
    local install_dir="${BUILD_DIR}/install/${platform}"
    local build_dir="${BUILD_DIR}/${platform}"

    case "${platform}" in
    macos)
        sdk="macosx"
        archs="arm64"
        deployment="${MACOSX_DEPLOYMENT_TARGET:-14.0}"
        system_name="Darwin"
        ;;
    visionos-simulator)
        sdk="xrsimulator"
        archs="arm64;x86_64"
        deployment="${VISIONOS_DEPLOYMENT_TARGET:-1.0}"
        system_name="visionOS"
        ;;
    visionos-device)
        sdk="xros"
        archs="arm64"
        deployment="${VISIONOS_DEPLOYMENT_TARGET:-1.0}"
        system_name="visionOS"
        ;;
    *)
        echo "Unsupported platform: ${platform}" >&2
        exit 1
        ;;
    esac

    echo "=== Building Pinocchio for ${platform} ==="
    rm -rf "${build_dir}" "${install_dir}"

    local cmake_args=(
        -S "${PINOCCHIO_SRC}"
        -B "${build_dir}"
        -G Ninja
        -DCMAKE_BUILD_TYPE=Release
        -DCMAKE_INSTALL_PREFIX="${install_dir}"
        -DCMAKE_SYSTEM_NAME="${system_name}"
        -DCMAKE_OSX_SYSROOT="${sdk}"
        -DCMAKE_OSX_ARCHITECTURES="${archs}"
        -DCMAKE_OSX_DEPLOYMENT_TARGET="${deployment}"
        -DCMAKE_POSITION_INDEPENDENT_CODE=ON
        -DBUILD_SHARED_LIBS=OFF
        -DBUILD_TESTING=OFF
        -DBUILD_EXAMPLES=OFF
        -DBUILD_BENCHMARK=OFF
        -DPINOCCHIO_BUILD_BENCHMARK=OFF
        -DPINOCCHIO_BUILD_EXAMPLES=OFF
        -DPINOCCHIO_BUILD_TESTS=OFF
        -DPINOCCHIO_BUILD_PYTHON_INTERFACE=OFF
    )

    if [[ -n "${CMAKE_PREFIX_PATH_VALUE}" ]]; then
        cmake_args+=("-DCMAKE_PREFIX_PATH=${CMAKE_PREFIX_PATH_VALUE}")
    fi

    "${CMAKE_BIN}" "${cmake_args[@]}"
    "${CMAKE_BIN}" --build "${build_dir}" --config Release --target install -j "${JOBS}"

    local platform_lib_dir="${VENDOR_DIR}/lib/${platform}"
    mkdir -p "${platform_lib_dir}"
    find "${install_dir}/lib" -maxdepth 1 -name 'libpinocchio*.a' -exec cp {} "${platform_lib_dir}/" \;

    if [[ ! -f "${VENDOR_DIR}/include/pinocchio/multibody/model.hpp" ]]; then
        rsync -a "${install_dir}/include/" "${VENDOR_DIR}/include/"
    fi
}

IFS=',' read -r -a requested_platforms <<< "${PLATFORMS}"
for platform in "${requested_platforms[@]}"; do
    configure_build_install "${platform}"
done

if [[ "${CREATE_XCFRAMEWORK}" == "1" ]]; then
    local_macos_libs=("${VENDOR_DIR}/lib/macos"/libpinocchio*.a)
    local_xrsim_libs=("${VENDOR_DIR}/lib/visionos-simulator"/libpinocchio*.a)
    local_xros_libs=("${VENDOR_DIR}/lib/visionos-device"/libpinocchio*.a)

    if [[ -e "${local_macos_libs[0]}" && -e "${local_xrsim_libs[0]}" && -e "${local_xros_libs[0]}" ]]; then
        echo "=== Creating Pinocchio xcframework ==="
        rm -rf "${VENDOR_DIR}/Pinocchio.xcframework"
        xcodebuild -create-xcframework \
            -library "${local_macos_libs[0]}" -headers "${VENDOR_DIR}/include" \
            -library "${local_xrsim_libs[0]}" -headers "${VENDOR_DIR}/include" \
            -library "${local_xros_libs[0]}" -headers "${VENDOR_DIR}/include" \
            -output "${VENDOR_DIR}/Pinocchio.xcframework"
    else
        echo "Skipping xcframework creation (one or more platform libs missing)."
    fi
fi

cat > "${VENDOR_DIR}/pinocchio-env.sh" <<EOF
#!/usr/bin/env bash
export URDFKIT_PINOCCHIO_NATIVE=1
export URDFKIT_PINOCCHIO_ROOT="${VENDOR_DIR}"
EOF
chmod +x "${VENDOR_DIR}/pinocchio-env.sh"

echo ""
echo "Pinocchio artifacts ready in ${VENDOR_DIR}"
echo "Enable native build flags with:"
echo "  source ${VENDOR_DIR}/pinocchio-env.sh"
echo "Then run normal builds (swift build / swift test / xcodebuild)."

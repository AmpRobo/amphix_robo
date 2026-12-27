#!/usr/bin/env bash
#
# build_without_perception.sh
#
# Purpose:
#   Build all colcon packages in the workspace except those under perception.
#   Automatically scans src/asr_sdm_universe/perception/ and skips them via
#   colcon --packages-skip. Also scans the extra directories listed in
#   EXTRA_SKIP_DIRS (e.g. localization/asr_sdm_video_inertial_navigation_systems)
#   and skips extra packages listed in EXTRA_SKIP_PACKAGES (e.g. tensorrt_common).
#
# Notes:
#   - Perception message packages under asr_sdm_msgs are not skipped
#   - Passes --symlink-install by default
#   - Builds with CMAKE_BUILD_TYPE=Release by default; a CMAKE_BUILD_TYPE given
#     in --cmake-args takes precedence
#   - Run from the workspace root after sourcing the ROS environment
#
# Usage:
#   ./build_without_perception.sh [options] [colcon-args...]
#
# Options:
#   --list-only           List packages that would be skipped, then exit
#   --no-symlink-install  Do not pass --symlink-install
#   --build-type TYPE     CMake build type (default: Release); "default" leaves
#                         CMAKE_BUILD_TYPE alone
#   -h, --help            Show help
#
# Examples:
#   ./build_without_perception.sh
#   ./build_without_perception.sh --list-only
#   ./build_without_perception.sh --parallel-workers 4
#   ./build_without_perception.sh --build-type Debug
#

# --- AmphiX Forge Provision form (parsed by the app; see the adapter below) -
# @title       Build workspace without perception
# @description colcon build of every package except those under src/asr_sdm_universe/perception/, src/asr_sdm_universe/localization/asr_sdm_video_inertial_navigation_systems/ (and tensorrt_common).
# @description The ROS setup file below is sourced first, since the app does not start from a sourced shell.
#
# @option BUILD_LIST_ONLY        bool "Only list skipped packages (--list-only)" false
# @option BUILD_SYMLINK_INSTALL  bool "--symlink-install" true
# @option BUILD_TYPE             select:default|Release|RelWithDebInfo|Debug "CMake build type" Release -- default = leave CMAKE_BUILD_TYPE alone
# @option BUILD_PARALLEL_WORKERS number:1..  "Parallel workers" -- Empty = colcon default
# @option BUILD_EXTRA_ARGS       string "Extra colcon arguments" -- Space-separated, e.g. --packages-up-to asr_sdm_bringup
# @option BUILD_ROS_SETUP        string "ROS setup file" /opt/ros/jazzy/setup.bash -- Sourced before building; empty = do not source

set -euo pipefail

# --- AmphiX Forge adapter ----------------------------------------------------
# The Provision page passes the @option values above as environment variables.
# When started from there with no arguments, source ROS and turn the BUILD_*
# values into the usual options / colcon arguments. Command-line use is unchanged.
if (( $# == 0 )) && [[ -n "${AMPHIX_PROVISION_DIR:-}" && -n "${BUILD_LIST_ONLY:-}" ]]; then
  if [[ -n "${BUILD_ROS_SETUP:-}" ]]; then
    if [[ ! -f "${BUILD_ROS_SETUP}" ]]; then
      echo "ROS setup file not found: ${BUILD_ROS_SETUP}" >&2
      exit 1
    fi
    echo "[amphix] source ${BUILD_ROS_SETUP}"
    # ROS setup scripts reference unset variables
    set +u
    # shellcheck disable=SC1090
    source "${BUILD_ROS_SETUP}"
    set -u
  fi
  _amphix_args=()
  [[ "${BUILD_LIST_ONLY}" == true ]] && _amphix_args+=(--list-only)
  [[ "${BUILD_SYMLINK_INSTALL:-true}" == false ]] && _amphix_args+=(--no-symlink-install)
  [[ -n "${BUILD_TYPE:-}" ]] && _amphix_args+=(--build-type "${BUILD_TYPE}")
  [[ -n "${BUILD_PARALLEL_WORKERS:-}" ]] && _amphix_args+=(--parallel-workers "${BUILD_PARALLEL_WORKERS}")
  if [[ -n "${BUILD_EXTRA_ARGS:-}" ]]; then
    read -r -a _amphix_extra <<<"${BUILD_EXTRA_ARGS}"
    _amphix_args+=("${_amphix_extra[@]}")
    unset _amphix_extra
  fi
  echo "[amphix] $(basename "$0") ${_amphix_args[*]}"
  set -- ${_amphix_args[@]+"${_amphix_args[@]}"}
  unset _amphix_args
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="${SCRIPT_DIR}"
PERCEPTION_DIR="${WORKSPACE_ROOT}/src/asr_sdm_universe/perception"
# Directories outside perception whose packages should also be skipped
EXTRA_SKIP_DIRS=(
  "${WORKSPACE_ROOT}/src/asr_sdm_universe/localization/asr_sdm_video_inertial_navigation_systems"
)
# Packages outside perception that should also be skipped
EXTRA_SKIP_PACKAGES=(tensorrt_common)

LIST_ONLY=0
SYMLINK_INSTALL=1
CMAKE_TYPE=Release
COLCON_ARGS=()

usage() {
  cat <<'EOF'
Usage: ./build_without_perception.sh [options] [colcon-args...]

Build the workspace while skipping all packages under
src/asr_sdm_universe/perception/ and
src/asr_sdm_universe/localization/asr_sdm_video_inertial_navigation_systems/,
plus tensorrt_common.

Options:
  --list-only           Print packages that would be skipped and exit
  --no-symlink-install  Do not pass --symlink-install to colcon
  --build-type TYPE     CMake build type (default: Release); "default" leaves
                        CMAKE_BUILD_TYPE alone
  -h, --help            Show this help

Examples:
  ./build_without_perception.sh
  ./build_without_perception.sh --parallel-workers 4
  ./build_without_perception.sh --build-type Debug
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --list-only)
      LIST_ONLY=1
      shift
      ;;
    --no-symlink-install)
      SYMLINK_INSTALL=0
      shift
      ;;
    --build-type)
      if [[ -z "${2:-}" || "$2" == -* ]]; then
        echo "--build-type requires a value, e.g. Release" >&2
        exit 1
      fi
      CMAKE_TYPE="$2"
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      COLCON_ARGS+=("$@")
      break
      ;;
  esac
done

if [[ ! -d "${PERCEPTION_DIR}" ]]; then
  echo "Perception directory not found: ${PERCEPTION_DIR}" >&2
  exit 1
fi

SCAN_DIRS=("${PERCEPTION_DIR}")
for dir in "${EXTRA_SKIP_DIRS[@]}"; do
  if [[ -d "${dir}" ]]; then
    SCAN_DIRS+=("${dir}")
  else
    echo "Warning: skip directory not found, ignoring: ${dir}" >&2
  fi
done

mapfile -t SKIP_PACKAGES < <(
  find "${SCAN_DIRS[@]}" -name package.xml -print0 \
    | xargs -0 grep -h '<name>' \
    | sed -E 's/.*<name>([^<]+)<\/name>.*/\1/' \
    | sed 's/^[[:space:]]*//;s/[[:space:]]*$//' \
    | sort -u
)
SKIP_PACKAGES+=("${EXTRA_SKIP_PACKAGES[@]}")

if [[ ${#SKIP_PACKAGES[@]} -eq 0 ]]; then
  echo "No packages found under ${PERCEPTION_DIR}" >&2
  exit 1
fi

if [[ "${LIST_ONLY}" -eq 1 ]]; then
  echo "Would skip ${#SKIP_PACKAGES[@]} package(s):"
  printf '  %s\n' "${SKIP_PACKAGES[@]}"
  exit 0
fi

CMD=(colcon build)
if [[ "${SYMLINK_INSTALL}" -eq 1 ]]; then
  CMD+=(--symlink-install)
fi
CMD+=(--packages-skip "${SKIP_PACKAGES[@]}")
# colcon only honours the last --cmake-args, so add the build type to the
# caller's --cmake-args when there is one instead of passing a second flag
ADD_BUILD_TYPE=1
if [[ "${CMAKE_TYPE}" == default || "${COLCON_ARGS[*]-}" == *CMAKE_BUILD_TYPE* ]]; then
  ADD_BUILD_TYPE=0
fi
for arg in ${COLCON_ARGS[@]+"${COLCON_ARGS[@]}"}; do
  CMD+=("${arg}")
  if [[ "${ADD_BUILD_TYPE}" -eq 1 && "${arg}" == --cmake-args ]]; then
    CMD+=("-DCMAKE_BUILD_TYPE=${CMAKE_TYPE}")
    ADD_BUILD_TYPE=0
  fi
done
if [[ "${ADD_BUILD_TYPE}" -eq 1 ]]; then
  CMD+=(--cmake-args "-DCMAKE_BUILD_TYPE=${CMAKE_TYPE}")
fi

echo "Skipping ${#SKIP_PACKAGES[@]} package(s)"
printf '%q ' "${CMD[@]}"
echo
cd "${WORKSPACE_ROOT}"
exec "${CMD[@]}"

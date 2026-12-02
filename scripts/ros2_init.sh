#!/usr/bin/env bash
# Source the ROS 2 environment inside the amr_image container and launch an
# agv_bringup launch file. Checks the serial devices first and warns — it never
# changes anything on the host.
#
# Runs INSIDE the container only:
#   docker compose exec amr_image ./scripts/ros2_init.sh
#   docker compose exec amr_image ./scripts/ros2_init.sh agv_hwi_mapping.launch.xml
#   docker compose exec amr_image ./scripts/ros2_init.sh agv_hwi_navigation.launch.xml use_lidar:=false
#
# No argument -> interactive shell with the workspace sourced.
# Extra arguments are passed straight through to `ros2 launch`.

set -euo pipefail

WS_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
ROS_DISTRO="${ROS_DISTRO:-jazzy}"
UNDERLAY="/opt/ros/${ROS_DISTRO}/setup.bash"
OVERLAY="${WS_DIR}/install/setup.bash"
PKG="agv_bringup"

# The two device names docker-compose.yml maps the by-id symlinks onto. The
# MCU is opened by name in src/agv_hardware_interface/src/agv_hardware_interface.cpp;
# the lidar is the serial_port default in the launch files.
MCU_DEV="/dev/ttyMCU"
LIDAR_DEV="/dev/ttyLidar"

log()  { printf '\033[1;32m[init]\033[0m %s\n' "$*"; }
warn() { printf '\033[1;33m[warn]\033[0m %s\n' "$*" >&2; }
die()  { printf '\033[1;31m[init]\033[0m %s\n' "$*" >&2; exit 1; }

# --- must be inside the container ------------------------------------------
if [[ ! -f /.dockerenv && ! -f "${UNDERLAY}" ]]; then
    die "This script runs inside the amr_image container:
       docker compose up -d
       docker compose exec amr_image ./scripts/ros2_init.sh $*"
fi

# --- source -----------------------------------------------------------------
[[ -f "${UNDERLAY}" ]] || die "ROS underlay not found at ${UNDERLAY}"

# ROS setup scripts reference unset variables; relax nounset while sourcing.
set +u
# shellcheck disable=SC1090
source "${UNDERLAY}"
if [[ -f "${OVERLAY}" ]]; then
    # shellcheck disable=SC1090
    source "${OVERLAY}"
    log "sourced ROS 2 ${ROS_DISTRO} + workspace overlay"
else
    log "sourced ROS 2 ${ROS_DISTRO}"
    warn "no overlay at ${OVERLAY} — run 'colcon build' in ${WS_DIR}, or the agv_* packages will not be found"
fi
set -u

# --- device checks (warnings only) ------------------------------------------
# Both nodes come from the `devices:` mappings in docker-compose.yml, which
# resolve the /dev/serial/by-id symlinks on the host. If one is missing here the
# container was started without it, so the fix is on the host side, not here.
# /dev/serial/by-id is not visible inside the container, which is why these
# checks look at the mapped names only.
check_device() {
    local dev="$1" what="$2" hint="$3"

    if [[ -c "${dev}" ]]; then
        log "${what}: ${dev} (char device $(stat -c '%Hr:%Lr' "${dev}"))"
        return 0
    fi

    if [[ -e "${dev}" ]]; then
        warn "${what}: ${dev} exists but is not a character device"
        warn "  -> something created a plain file or symlink there; remove it and recreate the container"
    else
        warn "${what}: ${dev} is missing — docker-compose.yml did not map it"
        warn "  -> on the HOST, check the by-id symlink the compose file points at:"
        warn "     ls -l /dev/serial/by-id/"
        warn "  -> then recreate the container:  docker compose up -d --force-recreate"
        warn "  -> ${hint}"
    fi
    return 1
}

check_device "${MCU_DEV}"   "MCU  " "ros2_control cannot open ${MCU_DEV}; the controller manager will fail to activate" || true
check_device "${LIDAR_DEV}" "lidar" "launch with use_lidar:=false until the lidar is mapped" || true

# --- launch -----------------------------------------------------------------
if (( $# == 0 )); then
    log "no launch file given — opening a shell"
    exec bash -i
fi

LAUNCH_FILE="$1"
shift

SHARE="$(ros2 pkg prefix --share "${PKG}" 2>/dev/null || true)"
if [[ -n "${SHARE}" && ! -f "${SHARE}/launch/${LAUNCH_FILE}" ]]; then
    warn "no '${LAUNCH_FILE}' in ${SHARE}/launch — available:"
    for f in "${SHARE}"/launch/*.launch.*; do
        [[ -e "${f}" ]] && printf '         %s\n' "$(basename "${f}")" >&2
    done
    exit 1
fi

log "ros2 launch ${PKG} ${LAUNCH_FILE} $*"
exec ros2 launch "${PKG}" "${LAUNCH_FILE}" "$@"

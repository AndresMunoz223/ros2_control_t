#!/usr/bin/env bash
# Build the amr_image container image from .devcontainer/Dockerfile via
# docker-compose.yml. Runs on the HOST (the Jetson), not inside the container.
#
#   ./scripts/build_container.sh              # build (uses cache)
#   ./scripts/build_container.sh --no-cache   # rebuild from scratch
#   ./scripts/build_container.sh --pull       # refresh the ros:jazzy-desktop base
#   ./scripts/build_container.sh --up         # build, then start the container
#   ./scripts/build_container.sh --up --recreate   # replace a running container
#
# Afterwards, inside the container:
#   docker compose exec amr_image ./scripts/ros2_init.sh [mapping|navigation]

set -euo pipefail

WS_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
COMPOSE_FILE="${WS_DIR}/docker-compose.yml"
SERVICE="amr_image"

log()  { printf '\033[1;32m[build]\033[0m %s\n' "$*"; }
warn() { printf '\033[1;33m[build]\033[0m %s\n' "$*" >&2; }
die()  { printf '\033[1;31m[build]\033[0m %s\n' "$*" >&2; exit 1; }

BUILD_ARGS=()
DO_UP=0
RECREATE=0

while (( $# )); do
    case "$1" in
        --no-cache) BUILD_ARGS+=(--no-cache) ;;
        --pull)     BUILD_ARGS+=(--pull) ;;
        --up)       DO_UP=1 ;;
        --recreate) DO_UP=1; RECREATE=1 ;;
        -h|--help)  sed -n '2,13p' "${BASH_SOURCE[0]}"; exit 0 ;;
        *)          die "unknown option: $1 (see --help)" ;;
    esac
    shift
done

# --- preflight --------------------------------------------------------------
command -v docker >/dev/null 2>&1 || die "docker is not installed or not on PATH"
docker compose version >/dev/null 2>&1 || die "the 'docker compose' plugin is required (v2+)"
[[ -f "${COMPOSE_FILE}" ]] || die "compose file not found: ${COMPOSE_FILE}"
[[ -f "${WS_DIR}/.devcontainer/Dockerfile" ]] || die "Dockerfile not found in ${WS_DIR}/.devcontainer"

docker info >/dev/null 2>&1 || die "cannot talk to the Docker daemon — is it running, and is $(id -un) in the 'docker' group?"

# The compose file bind-mounts ~/.bash_history as a FILE. If it is missing,
# Docker silently creates a directory there and bash history breaks.
HIST_FILE="${HOME}/.bash_history"
if [[ -d "${HIST_FILE}" ]]; then
    die "${HIST_FILE} is a directory (Docker created it). Remove it and re-run: rmdir '${HIST_FILE}'"
elif [[ ! -f "${HIST_FILE}" ]]; then
    log "creating ${HIST_FILE} so the bind mount stays a file"
    touch "${HIST_FILE}"
fi

# The compose file maps two /dev/serial/by-id symlinks with `devices:`. Docker
# refuses to create the container when either host path is missing, so check
# them here and name the culprit instead of letting `up` fail cryptically.
# Read the paths straight out of the compose file so the two never drift apart.
check_mapped_devices() {
    local missing=0 line host target
    while IFS=$'\t' read -r host target; do
        [[ -z "${host}" ]] && continue
        if [[ -e "${host}" ]]; then
            log "device OK: ${target} <- $(readlink -f "${host}")"
        else
            warn "device MISSING: ${host}  (would map to ${target})"
            missing=1
        fi
    done < <(docker compose -f "${COMPOSE_FILE}" config --format json 2>/dev/null \
             | SERVICE="${SERVICE}" python3 -I -c '
import json, os, sys
svc = json.load(sys.stdin)["services"][os.environ["SERVICE"]]
for d in svc.get("devices", []):
    # compose normalises to {source,target,permissions}; a plain string is also valid
    if isinstance(d, dict):
        src, tgt = d.get("source", ""), d.get("target", "")
    else:
        parts = d.split(":")
        src, tgt = parts[0], (parts[1] if len(parts) > 1 else parts[0])
    print(f"{src}\t{tgt}")
' || true)

    if (( missing )); then
        warn "the container cannot start until those paths exist. Plug the board in, or"
        warn "update the device paths in ${COMPOSE_FILE} to match:"
        ls /dev/serial/by-id/ 2>/dev/null | sed 's|^|           /dev/serial/by-id/|' >&2 \
            || warn "           (no /dev/serial/by-id at all — no USB serial adapter is connected)"
        return 1
    fi
}

DEVICES_OK=1
check_mapped_devices || DEVICES_OK=0

# --- build ------------------------------------------------------------------
cd "${WS_DIR}"
log "validating ${COMPOSE_FILE}"
docker compose -f "${COMPOSE_FILE}" config --quiet

log "building service '${SERVICE}'${BUILD_ARGS[*]:+ (${BUILD_ARGS[*]})}"
docker compose -f "${COMPOSE_FILE}" build "${BUILD_ARGS[@]}" "${SERVICE}"
log "image built: $(docker compose -f "${COMPOSE_FILE}" config --images "${SERVICE}")"

# --- optionally start -------------------------------------------------------
if (( DO_UP )); then
    if (( ! DEVICES_OK )); then
        die "not starting: a mapped device is missing (see the warnings above).
       The image is built — fix the device and run:  docker compose up -d ${SERVICE}"
    fi
    UP_ARGS=(-d)
    (( RECREATE )) && UP_ARGS+=(--force-recreate)
    log "starting container '${SERVICE}'"
    docker compose -f "${COMPOSE_FILE}" up "${UP_ARGS[@]}" "${SERVICE}"
    docker compose -f "${COMPOSE_FILE}" ps "${SERVICE}"
    cat <<EOF

Next:
  docker compose exec ${SERVICE} bash                              # shell in the container
  docker compose exec ${SERVICE} ./scripts/ros2_init.sh            # sourced shell
  docker compose exec ${SERVICE} ./scripts/ros2_init.sh navigation # full stack
EOF
else
    log "not started. Run: docker compose up -d ${SERVICE}   (or re-run with --up)"
fi

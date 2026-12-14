#!/usr/bin/env bash
# Send the AGV back to the map origin, x = 0, y = 0.
exec "$(dirname -- "${BASH_SOURCE[0]}")/send_goal.sh" 0 0 "$@"

#!/usr/bin/env bash
# Send the AGV to x = 283.5 mm, y = 229.5 mm (map frame).
exec "$(dirname -- "${BASH_SOURCE[0]}")/send_goal.sh" 0.2835 0.2295 "$@"

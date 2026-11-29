#!/bin/sh
# Runs `python3 -m aero_id` from the directory of this script (the deployed build directory).
HERE=$(cd "$(dirname "$0")" && pwd)
PYTHONPATH="$HERE${PYTHONPATH:+:$PYTHONPATH}" exec python3 -m aero_id "$@"

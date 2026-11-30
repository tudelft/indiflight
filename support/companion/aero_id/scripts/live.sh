#!/bin/sh
# Live model identification on the companion: bbstream_cli decodes the blackbox UART, aero_id fits.
#
#   ./live.sh [-d /dev/serial0] [-b 2000000] [-o DIR] [-- aero_id options...]
#
# Writes DIR/<time>.BFL (the log as received) and DIR/<time>.fits.jsonl (every fit, one JSON line).
# bbstream_cli is taken from $BBSTREAM_CLI, the deployed bbstream next to this package
# (~/bbstream/build-aarch64-linux-gnu), or the PATH.
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
DEV=/dev/serial0
BAUD=2000000
OUT="$HOME/aero_id_logs"
while [ $# -gt 0 ]; do
    case "$1" in
        -d) DEV=$2; shift 2 ;;
        -b) BAUD=$2; shift 2 ;;
        -o) OUT=$2; shift 2 ;;
        --) shift; break ;;
        -h|--help) sed -n '2,9p' "$0"; exit 0 ;;
        *) break ;;
    esac
done
BBS=${BBSTREAM_CLI:-}
for c in "$HERE/../../bbstream/build-aarch64-linux-gnu/bbstream_cli" "$HERE/../../bbstream/build/bbstream_cli"; do
    [ -z "$BBS" ] && [ -x "$c" ] && BBS=$c
done
[ -z "$BBS" ] && BBS=$(command -v bbstream_cli || true)
[ -z "$BBS" ] && { echo "bbstream_cli not found, set BBSTREAM_CLI" >&2; exit 1; }
mkdir -p "$OUT"
STAMP=$(date +%Y%m%d_%H%M%S)
echo "bbstream: $BBS on $DEV at $BAUD baud, output in $OUT/$STAMP.*" >&2
"$BBS" -d "$DEV" -b "$BAUD" -o /dev/stdout -r "$OUT/$STAMP.BFL" -H "$OUT/$STAMP.params.csv" \
    | "$HERE/aero_id.sh" --csv - --params "$OUT/$STAMP.params.csv" --out "$OUT/$STAMP.fits.jsonl" "$@"

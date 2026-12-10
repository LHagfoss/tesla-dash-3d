#!/bin/sh
# Run a heavy command cool and quiet (nights): on the slow cores, and, with
# QUIET_DUTY set, working only that share of the time (GPU jobs ignore the
# core choice, so pausing them is what keeps the fans down).
#
#   [QUIET_DUTY=50] scripts/quiet.sh <command> [args...]
#
# QUIET=0 runs it plainly, at full speed.
set -eu
[ "${QUIET:-1}" = 0 ] && exec "$@"
taskpolicy -b nice -n 10 "$@" &
pid=$!
trap 'pkill -CONT -P $pid 2>/dev/null; kill -CONT $pid 2>/dev/null; pkill -P $pid 2>/dev/null; kill $pid 2>/dev/null; exit 130' INT TERM
duty=${QUIET_DUTY:-100}
if [ "$duty" -lt 100 ]; then
	on=$(echo "scale=2; 2 * $duty / 100" | bc)
	off=$(echo "scale=2; 2 - $on" | bc)
	while kill -0 $pid 2>/dev/null; do
		kill -CONT $pid 2>/dev/null || true
		sleep "$on"
		kill -STOP $pid 2>/dev/null || true
		sleep "$off"
	done
fi
kill -CONT $pid 2>/dev/null || true
wait $pid

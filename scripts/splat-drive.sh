#!/bin/sh
# Train splats for a whole drive, one window after another, quietly.
#
#   scripts/splat-drive.sh data/drives/<id> [secs=30] [iters=15000] [from=0] [to=end]
#
# Needs `tdash calibrate data/drives/<id> --windows ...` first. Each window:
#   1. tdash calibrate --poses-only  the car's true motion through it
#   2. tdash splat-prep --whole      frames (trained at 960 px), sky painted out,
#                                    side cameras in two strips (rolling
#                                    shutter), masks only over what moves
#   3. Brush                         the sky's colour as its background (with
#                                    the one-line mask fix in crates/splat/
#                                    REPORT.md, or masks leave white frames)
#   4. tdash splat-clean             <window>/splat.ply, which the viewer
#                                    streams in; raw.ply stays, to clean
#                                    again without training again
# Windows trained this way (marked by .whole) are skipped, so it can be
# stopped and started again. QUIET_DUTY (percent, default 55) is the share
# of the time the GPU works: 100 is fastest and loudest. Needs Brush built
# in ~/code/brush (see crates/splat/REPORT.md).
set -eu
drive=$1
secs=${2:-30}
iters=${3:-15000}
from=${4:-0}
tdash=./target/release/tdash
[ -x "$tdash" ] || cargo build --release -p tdash
to=${5:-$("$tdash" info "$drive" | awk '/^duration/ { split($2, a, ":"); print a[1] * 3600 + a[2] * 60 + a[3] }')}
brush=${BRUSH:-$HOME/code/brush/target/release/brush-cli}
quiet="$PWD/scripts/quiet.sh"
stage="$drive/stages/splat"
duty=${QUIET_DUTY:-55}
unset QUIET_DUTY
[ -f "$drive/stages/calib/cams.json" ] || {
	echo "splat-drive: run tdash calibrate $drive first" >&2
	exit 1
}

t=$from
while [ "$t" -lt "$to" ]; do
	name="w$t-$secs"
	win="$stage/$name"
	if [ -f "$win/.whole" ]; then
		echo "splat-drive: $name done already"
		t=$((t + secs))
		continue
	fi
	echo "splat-drive: $name: poses $(date +%H:%M)"
	"$quiet" "$tdash" calibrate "$drive" --windows "$t-$((t + secs))" \
		--poses-only --points 8000 2>&1 | grep final || true
	echo "splat-drive: $name: prep $(date +%H:%M)"
	"$quiet" "$tdash" splat-prep "$drive" --from "$t" --secs "$secs" --rate 5 \
		--width 1448 --whole --strips 2
	echo "splat-drive: $name: train $iters steps $(date +%H:%M)"
	(cd "$stage" && QUIET_DUTY=$duty "$quiet" "$brush" "$name" \
		--total-train-iters "$iters" --max-splats 2500000 \
		--render-mode mip --max-resolution 960 \
		--background-color 0.651 0.671 0.682 --background-noise-strength 0 \
		--export-every "$iters" --export-path "./{dataset}/" >"$name/brush.log" 2>&1)
	echo "splat-drive: $name: clean $(date +%H:%M)"
	mv "$win/export_$iters.ply" "$win/raw.ply"
	"$tdash" splat-clean "$drive" "$win" "$win/raw.ply"
	touch "$win/.whole"
	t=$((t + secs))
done
echo "splat-drive: done $(date +%H:%M)"

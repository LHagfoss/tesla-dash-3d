#!/bin/sh
# Train splats for a whole drive, one window after another, under nice.
#
#   scripts/splat-drive.sh data/drives/<id> [secs=30] [iters=20000] [from=0] [to=end]
#
# Each window: `tdash splat-prep` (5 frames a second, 1448 px), Brush, then
# `tdash splat-clean` into <window>/splat.ply, which the viewer streams in.
# Windows that already have a splat.ply are skipped, so it can be stopped
# and started again. Needs Brush built in ~/code/brush (see
# crates/splat/REPORT.md).
set -eu
drive=$1
secs=${2:-30}
iters=${3:-20000}
from=${4:-0}
to=${5:-$(./target/debug/tdash info "$drive" | awk '/^duration/ { split($2, a, ":"); print a[1] * 3600 + a[2] * 60 + a[3] }')}
brush=${BRUSH:-$HOME/code/brush/target/release/brush-cli}
tdash=./target/debug/tdash
stage="$drive/stages/splat"

t=$from
while [ "$t" -lt "$to" ]; do
	name="w$t-$secs"
	win="$stage/$name"
	if [ -f "$win/splat.ply" ]; then
		echo "splat-drive: $name done already"
		t=$((t + secs))
		continue
	fi
	echo "splat-drive: $name: prep $(date +%H:%M)"
	nice -n 10 "$tdash" splat-prep "$drive" --from "$t" --secs "$secs" --rate 5 --width 1448
	echo "splat-drive: $name: train $iters steps $(date +%H:%M)"
	(cd "$stage" && nice -n 10 "$brush" "$name" --total-train-iters "$iters" \
		--max-splats 3000000 --render-mode mip --max-resolution 1448 \
		--export-every "$iters" --export-path "./{dataset}/" > "$name/brush.log" 2>&1)
	echo "splat-drive: $name: clean $(date +%H:%M)"
	"$tdash" splat-clean "$drive" "$win" "$win/export_$iters.ply"
	# The frames are only needed for training.
	rm -rf "$win/images" "$win/masks"
	t=$((t + secs))
done
echo "splat-drive: done $(date +%H:%M)"

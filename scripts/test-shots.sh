#!/bin/sh
# The same moments of the day drive every time, to judge a change by: from
# the chase camera and from above, and how well the road fits.
#
#   scripts/test-shots.sh data/drives/<id> <out dir> [compare with, another out dir]
#
# Out: chase.jpg and top.jpg (one picture per moment, in order, two across),
# road.txt (`tdash road`) and, with a folder to compare with, sheets of
# both, that one on the left: chase-both.jpg and top-both.jpg. About four
# minutes, one viewer at a time. SHOTS: the moments, seconds.
set -eu
drive=$1
out=$2
before=${3:-}
# Turn at the start, slow street, banked bend twice, fast road, its end,
# the hill going up, over its top and down.
shots=${SHOTS:-"20 75 95 105 130 165 190 217 235 260"}
viewer=${VIEWER:-./target/debug/tdash-viewer}
tdash=${TDASH:-./target/release/tdash}
mkdir -p "$out"

"$tdash" road "$drive" >"$out/road.txt"
for view in chase top; do
	key=0
	[ $view = top ] && key=2
	for t in $shots; do
		f="$out/$view-$(printf %03d "$t").png"
		[ -f "$f" ] && continue
		"$viewer" "$drive" --start "$t" --shot "$f" --shot-clean --offscreen \
			--shot-view $key >"$out/viewer.log" 2>&1 || true
		[ -f "$f" ] || { echo "test-shots: $f failed, see $out/viewer.log"; exit 1; }
	done
	# One column to set beside another run's, two on its own.
	n=$(echo "$shots" | wc -w | tr -d ' ')
	sheet() { # <dir> <columns> <out>
		ffmpeg -nostdin -y -loglevel error -framerate 1 -pattern_type glob \
			-i "$1/$view-*.png" -vf "scale=960:-2,tile=$2x$(((n + $2 - 1) / $2)):padding=6" \
			-frames:v 1 -q:v 3 "$3"
	}
	sheet "$out" 2 "$out/$view.jpg"
	if [ -n "$before" ]; then
		sheet "$before" 1 "$out/.a.jpg"
		sheet "$out" 1 "$out/.b.jpg"
		ffmpeg -nostdin -y -loglevel error -i "$out/.a.jpg" -i "$out/.b.jpg" \
			-filter_complex hstack -q:v 3 "$out/$view-both.jpg"
		rm "$out/.a.jpg" "$out/.b.jpg"
	fi
done
echo "test-shots: $out"

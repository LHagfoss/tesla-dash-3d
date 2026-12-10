#!/bin/sh
# A whole drive, polished, as one video: `polish-clip.sh` piece after piece.
#
#   scripts/polish-drive.sh data/drives/<id> [piece=30] [fps=24]
#
# While one piece is polished the next is rendered (AHEAD=0: one at a time).
# Out: <drive>/clips/whole.mp4. Pieces that are done are skipped, so it can
# be stopped and started again. Starts only on a drive `tdash check` finds
# nothing wrong with. About half an hour a minute of drive on a rented L4
# (GAP=0.1), days on the Mac.
set -eu
drive=$1
piece=${2:-30}
fps=${3:-24}
tdash=${TDASH:-./target/release/tdash}
"$tdash" check "$drive"
end=$("$tdash" info "$drive" | awk '/^duration/ { split($2, a, ":"); print a[1] * 3600 + a[2] * 60 + a[3] }')
list="$drive/clips/whole.txt"
mkdir -p "$drive/clips"
: >"$list"
clip() { # <start> [render]: one piece, unless it is done
	secs=$((end - $1 < piece ? end - $1 : piece))
	[ "$secs" -le 0 ] || [ -f "$drive/clips/$1-$secs.mp4" ] ||
		STEP=${2:-} "$(dirname "$0")/polish-clip.sh" "$drive" "$1" "$secs" "$fps"
}
t=0
ahead=
while [ "$t" -lt "$end" ]; do
	[ -z "$ahead" ] || wait "$ahead"
	clip "$t" render
	if [ "${AHEAD:-1}" != 0 ]; then
		clip $((t + piece)) render &
		ahead=$!
	fi
	clip "$t"
	secs=$((end - t < piece ? end - t : piece))
	echo "file '$t-$secs.mp4'" >>"$list"
	t=$((t + secs))
done
ffmpeg -nostdin -y -loglevel error -f concat -i "$list" -c copy "$drive/clips/whole.part.mp4"
mv "$drive/clips/whole.part.mp4" "$drive/clips/whole.mp4"
echo "polish-drive: $drive/clips/whole.mp4"

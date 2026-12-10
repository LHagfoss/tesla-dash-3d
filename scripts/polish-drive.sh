#!/bin/sh
# A whole drive, polished, as one video: `polish-clip.sh` piece after piece.
#
#   scripts/polish-drive.sh data/drives/<id> [piece=30] [fps=24]
#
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
t=0
while [ "$t" -lt "$end" ]; do
	secs=$piece
	[ $((t + secs)) -gt "$end" ] && secs=$((end - t))
	[ -f "$drive/clips/$t-$secs.mp4" ] || "$(dirname "$0")/polish-clip.sh" "$drive" "$t" "$secs" "$fps"
	echo "file '$t-$secs.mp4'" >>"$list"
	t=$((t + secs))
done
ffmpeg -nostdin -y -loglevel error -f concat -i "$list" -c copy "$drive/clips/whole.part.mp4"
mv "$drive/clips/whole.part.mp4" "$drive/clips/whole.mp4"
echo "polish-drive: $drive/clips/whole.mp4"

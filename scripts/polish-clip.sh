#!/bin/sh
# A stretch of a drive from the chase camera as a video: the street polished
# with Difix, the cars, traffic lights and path laid over it sharp.
#
#   scripts/polish-clip.sh data/drives/<id> <start s> [secs=10] [fps=24] [carry=0.7]
#
# Out: <drive>/clips/<start>-<secs>.mp4 (frames in the folder of that name).
# VIEWER and TDASH: the programs, if not the ones in target/. GAP: seconds
# the viewer gets per frame (0.1 is enough on an L4). KEEP=1 keeps the
# frames. STEP=render stops before the polish. Re-running skips the steps
# whose output is there. On the M5 Pro polishing takes 12-22 s a frame and
# peaks near 17 GB: run it alone (QUIET_DUTY, percent, is the share of the
# time it works); on a rented L4 0.6 s.
set -eu
drive=$1
start=$2
secs=${3:-10}
fps=${4:-24}
carry=${5:-0.7}
viewer=${VIEWER:-./target/debug/tdash-viewer}
tdash=${TDASH:-./target/release/tdash}
clip="$drive/clips/$start-$secs"
# Frames before the start, cut off again: the polish steadies over a few.
run=$((fps / 2))
count=$((secs * fps + run))
step=$(echo "scale=7; 1 / $fps" | bc)
from=$(echo "scale=4; $start - 0.5" | bc)
case $from in -*) from=0 run=0 count=$((secs * fps)) ;; esac

[ -x "$viewer" ] || cargo build -p tdash-viewer
[ -x "$tdash" ] || cargo build --release -p tdash
polish="$tdash"
[ "$(uname)" = Darwin ] && polish="scripts/quiet.sh $tdash"
has() { [ "$(ls "$clip/$1" 2>/dev/null | grep -c '^f-[0-9]*\.png$')" -ge "$count" ]; }

for layer in street cars all; do
	has $layer && continue
	mkdir -p "$clip/$layer"
	"$viewer" "$drive" --start "$from" --shot "$clip/$layer/f.png" --shot-clean --offscreen \
		--shots "$count" --shot-step "$step" --shot-gap "${GAP:-0.3}" --layer $layer \
		>"$clip/$layer.log" 2>&1 || true
	has $layer || { echo "polish-clip: rendering $layer failed"; exit 1; }
done
echo "polish-clip: $clip rendered $(date +%T)"
[ "${STEP:-}" = render ] && exit 0
has polished || QUIET_DUTY=${QUIET_DUTY:-65} $polish enhance "$clip"/street/f-*.png \
	--out "$clip/polished" --carry "$carry" >"$clip/polish.log" 2>&1
grep flicker "$clip/polish.log"
"$tdash" over "$clip/all" "$clip/street" "$clip/cars" "$clip/polished" --out "$clip/out" >/dev/null
digits=$(ls "$clip/out" | head -1 | tr -dc 0-9 | wc -c | tr -d ' ')
ffmpeg -nostdin -y -loglevel error -framerate "$fps" -start_number "$run" \
	-i "$clip/out/f-%0${digits}d.png" -c:v libx264 -pix_fmt yuv420p -crf 18 "$clip.part.mp4"
mv "$clip.part.mp4" "$clip.mp4"
[ -n "${KEEP:-}" ] || rm -r "$clip"
echo "polish-clip: $clip.mp4 $(date +%T)"

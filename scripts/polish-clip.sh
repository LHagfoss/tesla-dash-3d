#!/bin/sh
# Render a stretch of a drive from the chase camera without the overlay,
# polish every frame with Difix (temporal smoothing on) and encode videos.
#
#   scripts/polish-clip.sh data/drives/<id> <start s> [secs=10] [fps=10] [smooth=0.5]
#
# Out, in <drive>/clips/<start>-<secs>/:
#   raw/f-NN.png       viewer frames
#   fixed/f-NN.png     polished frames (f-NN-difix.png before smoothing)
#   render.mp4, polished.mp4, side-by-side.mp4
# Difix takes about 12-22 s a frame on the M5 Pro and peaks near 17 GB, so
# run it alone (not next to Brush). QUIET_DUTY (percent, default 65) is the
# share of the time it works. Re-running skips the steps whose output
# is there.
set -eu
drive=$1
start=$2
secs=${3:-10}
fps=${4:-10}
smooth=${5:-0.5}
viewer=./target/debug/tdash-viewer
tdash=./target/release/tdash
clip="$drive/clips/$start-$secs"
conf="$HOME/.config/tdash/viewer.conf"
count=$((secs * fps))
step=$(echo "scale=4; 1 / $fps" | bc)

[ -x "$viewer" ] || cargo build -p tdash-viewer
[ -x "$tdash" ] || cargo build --release -p tdash
mkdir -p "$clip/raw" "$clip/fixed"

if [ "$(ls "$clip/raw" | wc -l)" -lt "$count" ]; then
	echo "polish-clip: render $count frames $(date +%H:%M)"
	# --shot runs change the viewer's saved settings; put them back after.
	[ -f "$conf" ] && cp "$conf" "$clip/viewer.conf.bak"
	"$viewer" "$drive" --start "$start" --shot "$clip/raw/f.png" --shot-clean \
		--shots "$count" --shot-step "$step" >"$clip/render.log" 2>&1 || true
	[ -f "$clip/viewer.conf.bak" ] && cp "$clip/viewer.conf.bak" "$conf"
fi

if [ "$(ls "$clip/fixed" | grep -c -- '-difix.png$')" -lt "$count" ]; then
	echo "polish-clip: polish $(date +%H:%M)"
	QUIET_DUTY=${QUIET_DUTY:-65} scripts/quiet.sh "$tdash" enhance "$clip"/raw/f-*.png --out "$clip/fixed" \
		--smooth "$smooth" >"$clip/enhance.log" 2>&1
	tail -2 "$clip/enhance.log"
fi

echo "polish-clip: encode $(date +%H:%M)"
# Number the frames 0..n in a scratch folder (names are f-NN.png or
# f-NNN.png; the polished folder also holds -difix and -pair files).
seq_of() {
	rm -rf "$clip/seq-$2" && mkdir -p "$clip/seq-$2"
	k=0
	for f in $(ls "$1" | grep -E '^f-[0-9]+\.png$' | sort); do
		ln -s "../$(basename "$1")/$f" "$clip/seq-$2/$(printf %05d $k).png"
		k=$((k + 1))
	done
}
seq_of "$clip/raw" raw
seq_of "$clip/fixed" fixed
enc() {
	ffmpeg -y -loglevel error -framerate "$fps" -i "$clip/seq-$1/%05d.png" \
		-vf scale=1024:576 -c:v libx264 -pix_fmt yuv420p -crf 18 "$clip/$2.mp4"
}
enc raw render
enc fixed polished
ffmpeg -y -loglevel error -i "$clip/render.mp4" -i "$clip/polished.mp4" \
	-filter_complex "[0][1]hstack" -c:v libx264 -pix_fmt yuv420p -crf 18 \
	"$clip/side-by-side.mp4"
rm -rf "$clip/seq-raw" "$clip/seq-fixed"
echo "polish-clip: done $(date +%H:%M): $clip"

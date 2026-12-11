#!/bin/sh
# Training pictures for the picture model (docs/decisions/0006): for every
# 30 s of a drive what the cameras saw (`real`, `mask`) and the same views
# drawn (`ours`), then the chase view twice a second (`chase`).
#
#   scripts/pairs.sh data/drives/<id> [out=data/training/<id>]
#
# About 2 s a picture on the M5 Pro, quietly. Re-running goes on where it
# stopped. VIEWER and TDASH: the programs, if not the ones in target/.
set -eu
drive=$1
out=${2:-data/training/$(basename "$drive")}
viewer=${VIEWER:-./target/debug/tdash-viewer}
tdash=${TDASH:-./target/release/tdash}
quiet=
[ "$(uname)" = Darwin ] && quiet=scripts/quiet.sh
export QUIET_DUTY=${QUIET_DUTY:-60}

for w in "$drive"/stages/splat/w*-30; do
	t=$(basename "$w" -30)
	t=${t#w}
	p="$out/$t"
	[ -f "$p/.done" ] && continue
	[ -f "$p/eyes.json" ] || "$tdash" pairs "$drive" --from "$t" --out "$p"
	mkdir -p "$p/ours"
	$quiet "$viewer" "$drive" --eyes "$p/eyes.json" --shot "$p/ours/x.png" --shot-clean \
		--offscreen --shot-gap "${GAP:-0.8}" >"$p/render.log" 2>&1 || true
	[ "$(ls "$p/ours" | wc -l)" -eq "$(ls "$p/real" | wc -l)" ] || { echo "pairs: $p came out short"; continue; }
	touch "$p/.done"
	echo "pairs: $p $(date +%T)"
done
[ -f "$out/chase/.done" ] && exit 0
mkdir -p "$out/chase"
$quiet "$viewer" "$drive" --shot "$out/chase/f.png" --shot-clean --offscreen --layer scene \
	--shots "${CHASE:-590}" --shot-step 0.5 --shot-gap "${GAP:-0.8}" >"$out/chase.log" 2>&1
touch "$out/chase/.done"
echo "pairs: $out/chase $(date +%T)"

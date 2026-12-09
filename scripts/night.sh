#!/bin/sh
# Process a whole drive overnight, one heavy job after another under nice.
#
#   scripts/night.sh data/drives/<id>
#
# Steps, each skipped when its output is already there (so it can be
# stopped and started again):
#   1. objects    tdash objects (road users, lights, signs; CPU, ~40 min)
#   2. calibrate  tdash calibrate on the windows in CALIB (cameras and the
#                 car's motion, ~10 min; pick stretches with turns), then
#                 tdash objects --retrack with the measured cameras
#   3. ground     tdash ground (photo road atlas; ~1 min)
#   4. plants     tdash plants (trees, bushes and terrain; ~25 min)
#   5. splats     scripts/splat-drive.sh (30 s windows, ~40 min each, quiet)
# CALIB defaults to six stretches; set it to some of the drive's own turns:
#   CALIB=5-13,82-90,141-148 scripts/night.sh data/drives/<id>
# A log goes to <drive>/night.log. Keep the Mac on power with the lid open
# (or `caffeinate`); the script itself keeps the Mac awake while it runs.
set -eu
drive=$1
tdash=./target/release/tdash
log="$drive/night.log"
[ -x "$tdash" ] || cargo build --release -p tdash
[ -x ./target/debug/tdash ] || cargo build -p tdash

step() {
	echo "night: $1 $(date +%H:%M)" | tee -a "$log"
}

run() {
	caffeinate -i scripts/quiet.sh "$@" >>"$log" 2>&1
}

if [ ! -f "$drive/stages/objects/tracks.json" ]; then
	step objects
	run "$tdash" objects "$drive"
fi
if [ ! -f "$drive/stages/calib/rig.json" ]; then
	step calibrate
	run "$tdash" calibrate "$drive" \
		--windows "${CALIB:-5-13,30-38,82-90,108-116,141-148,284-291}"
	run "$tdash" objects "$drive" --retrack
fi
if [ ! -f "$drive/stages/ground/ground.json" ]; then
	step ground
	run "$tdash" ground "$drive"
fi
if [ ! -f "$drive/stages/plants/.whole" ]; then
	step plants
	run "$tdash" plants "$drive"
	touch "$drive/stages/plants/.whole"
fi
step splats
caffeinate -i scripts/splat-drive.sh "$drive" >>"$log" 2>&1
step done

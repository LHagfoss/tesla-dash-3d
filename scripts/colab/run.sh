#!/bin/bash
# On the rented GPU (after or during setup.sh): boxes, traffic lights, then
# the windows given as arguments (their start seconds), then the road. Each
# stage is skipped when its output is there. Results land in /content/out,
# whole or not at all, for `saver` to fetch: the machine can vanish.
export LD_LIBRARY_PATH=/usr/lib64-nvidia:$LD_LIBRARY_PATH QUIET=0
export BRUSH=/content/bin/brush-cli
until [ -d /content/tdash/scripts ]; do sleep 1; done; cd /content/tdash
T=/content/bin/tdash D=data/drives/.dev-calib O=/content/out
mkdir -p $O target/release; until [ -x $T ] && grep -q 'SETUP data' /content/data.log; do sleep 3; done
ln -sf $T target/release/tdash
say() { echo "RUN $(date +%T) $*"; }
keep() { tar czf $O/$1.part -C $D/stages "${@:2}" && mv $O/$1.part $O/$1.tgz; }
if [ ! -f $D/.boxes ]; then
	say boxes
	$T objects $D --model data/models/rfdetr/rfdetr_medium.onnx &&
		$T paint $D && $T lights $D && touch $D/.boxes || { say FAIL boxes; exit 1; }
	keep objects objects
	say DONE boxes
fi
until [ -x $BRUSH ]; do sleep 3; done
for t in "$@"; do
	n=w$t-30
	[ -f $D/stages/splat/$n/.whole ] && continue
	say window $n
	sh scripts/splat-drive.sh $D 30 15000 "$t" $((t + 30)) || { say FAIL $n; continue; }
	keep splat-$n splat/$n/splat.ply splat/$n/raw.ply splat/$n/origin.json
	keep calib calib
	say DONE $n
done
if [ ! -f $D/.ground ]; then
	say road
	$T ground $D && touch $D/.ground && keep ground ground || say FAIL road
fi
say ALL DONE

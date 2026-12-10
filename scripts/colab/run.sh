#!/bin/bash
# On a rented Linux GPU (after setup.sh): boxes, poses, road, then the
# windows given as arguments (their start seconds). Each stage is skipped
# when its output is there. Results land in /content/out.
export LD_LIBRARY_PATH=/usr/lib64-nvidia:$LD_LIBRARY_PATH QUIET=0
export BRUSH=/content/brush/target/release/brush-cli
cd /content/tdash || exit 1
T=target/release/tdash D=data/drives/.dev-calib O=/content/out
mkdir -p $O/splat
say() { echo "RUN $(date +%T) $*"; }
if [ ! -f $D/.boxes ]; then
	say boxes
	$T objects $D --model data/models/rfdetr/rfdetr_medium.onnx &&
		$T paint $D && touch $D/.boxes || { say FAIL boxes; exit 1; }
	tar czf $O/objects.tgz -C $D/stages objects
fi
for t in "$@"; do
	n=w$t-30
	[ -f $D/stages/splat/$n/.whole ] && continue
	say window $n
	sh scripts/splat-drive.sh $D 30 15000 "$t" $((t + 30)) || { say FAIL $n; continue; }
	(cd $D/stages/splat/$n && tar czf $O/splat/$n.tgz splat.ply origin.json)
	say DONE $n
done
if [ ! -f $D/.ground ]; then
	say road
	$T ground $D && touch $D/.ground || say FAIL road
	tar czf $O/ground.tgz -C $D/stages ground calib
fi
say ALL DONE

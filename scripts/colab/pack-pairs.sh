#!/bin/sh
# scripts/pairs.sh's pictures as four films and a list, to send to the rented
# GPU: pack-pairs.sh data/training/<id>; into its `pack/`. STEP: seconds
# between the chase view's pictures.
set -eu
cd "$1"
rm -rf pack && mkdir -p pack/l
for k in real ours mask; do : >"pack/l/$k"; done
for p in $(ls -d [0-9]* | sort -n); do
	for f in "$p"/real/*.png; do
		n=$(basename "$f")
		[ -f "$p/ours/$n" ] && [ -f "$p/mask/$n" ] || continue
		for k in real ours mask; do echo "file '$PWD/$p/$k/$n'" >>"pack/l/$k"; done
		echo "$p/${n%.png}"
	done
done >pack/l/names
python3 -I -c "import json,sys; print(json.dumps(open(sys.argv[1]).read().split()))" pack/l/names >pack/names.json
film() { # <name> <quality> <input...>
	n=$1 q=$2
	shift 2
	nice -n 10 ffmpeg -nostdin -y -loglevel error "$@" -vf scale=1024:576:flags=area -fps_mode passthrough \
		-c:v libx264 -preset fast -pix_fmt yuv420p -crf "$q" "pack/$n.mp4"
}
for k in real ours; do film $k 14 -f concat -safe 0 -r 24 -i pack/l/$k; done
film mask 20 -f concat -safe 0 -r 24 -i pack/l/mask
film chase 14 -framerate 24 -pattern_type glob -i 'chase/f-*.png'
python3 -I -c "
import json, os
n = sum(f.startswith('f-') for f in os.listdir('chase'))
json.dump([round(i * ${STEP:-0.5}, 3) for i in range(n)], open('pack/chase.json', 'w'))"
rm -r pack/l
ls -l pack

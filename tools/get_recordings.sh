#!/bin/sh
# Downloads the public museum recordings (about 640 MB) and converts them.
#
#     pip install rosbags numpy
#     tools/get_recordings.sh [short]      short: only the four-minute walk
#
# Source: the Cartographer project, "Real-Time Loop Closure in 2D LIDAR SLAM" (2016),
# Apache 2.0 licence.
set -e
cd "$(dirname "$0")/.."
base=https://storage.googleapis.com/cartographer-public-data/bags/backpack_2d
bags="b0-2014-07-21-12-42-53"
[ "$1" = short ] || bags="$bags b0-2014-07-11-10-58-16 b2-2014-12-12-14-41-29 cartographer_paper_deutsches_museum"
mkdir -p data
for bag in $bags; do
  [ -f "data/$bag.bag" ] || curl -fL --retry 3 -o "data/$bag.bag.part" "$base/$bag.bag"
  [ -f "data/$bag.bag" ] || mv "data/$bag.bag.part" "data/$bag.bag"
  python3 tools/bag_to_scans.py "data/$bag.bag" "data/$bag.scans"
done

#!/bin/bash
# Fetch EuRoC MAV sequences (ASL format) into ${1:-./data}/EuRoC/<SEQ>/mav0/...
#   docker/fetch_euroc.sh /path/data [SEQ ...]   (default: MH_01_easy MH_03_medium V1_02_medium V2_02_medium)
# The original ETH server (robotics.ethz.ch/~asl-datasets) is gone; EuRoC now lives in the ETH Research
# Collection (DOI 10.3929/ethz-b-000690084) as one zip per environment (6-12 GB). remote_zip.py extracts only
# the inner per-sequence ASL zip with HTTP range requests. Supported: MH_0x (machine_hall), V1_0x, V2_0x.
set -e
OUT=${1:-data}/EuRoC; shift || true
SEQS=${*:-MH_01_easy MH_03_medium V1_02_medium V2_02_medium}
API=https://www.research-collection.ethz.ch/server/api/core/bitstreams
HERE="$(cd "$(dirname "$0")" && pwd)"
mkdir -p "$OUT"
for S in $SEQS; do
  case $S in
    MH_*) URL=$API/7b2419c1-62b5-4714-b7f8-485e5fe3e5fe/content; SIZE=12683729426; ENV=machine_hall;;
    V1_*) URL=$API/02ecda9a-298f-498b-970c-b7c44334d880/content; SIZE=6042263426;  ENV=vicon_room1;;
    V2_*) URL=$API/ea12bc01-3677-4b4c-853d-87c7870b8c44/content; SIZE=6013384949;  ENV=vicon_room2;;
    *) echo "unknown sequence $S"; exit 1;;
  esac
  if [ -s "$OUT/$S/mav0/state_groundtruth_estimate0/data.csv" ]; then echo "already present: $OUT/$S"; continue; fi
  if [ ! -s "$OUT/$S.zip" ]; then
    python3 -I "$HERE/remote_zip.py" "$URL" $SIZE "$ENV/$S/$S.zip" "$OUT/$S.zip.part"
    mv "$OUT/$S.zip.part" "$OUT/$S.zip"
  fi
  mkdir -p "$OUT/$S"
  python3 -I -c "import zipfile,sys; zipfile.ZipFile(sys.argv[1]).extractall(sys.argv[2])" "$OUT/$S.zip" "$OUT/$S"
  rm -rf "$OUT/$S/__MACOSX" "$OUT/$S.zip"
  ls "$OUT/$S/mav0"
done

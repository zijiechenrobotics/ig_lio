#!/bin/bash
# Download NCLT session 2013-01-10 (the paper's nclt_5; public S3 bucket, no sign-up):
#   docker/fetch_nclt.sh <data>/nclt_raw [VEL_MB]
# Fetches the ground-truth CSV, ms25.csv (IMU) from the sensor tarball, and only the first VEL_MB
# (default 500) MB of the 2.9 GB velodyne tarball: velodyne_hits.bin is time ordered, so a prefix is a
# shorter recording. Use VEL_MB=3000 for the whole sequence. Convert it with docker/demo/nclt_to_bag.py
# (see the Dockerfile header).
set -euo pipefail
d=${1:?usage: fetch_nclt.sh <out dir> [VEL_MB]}
VEL_MB=${2:-500}
s=${NCLT_SESSION:-2013-01-10}
B=https://s3.us-east-2.amazonaws.com/nclt.perl.engin.umich.edu
mkdir -p "$d"
[ -s "$d/groundtruth_$s.csv" ] || curl -sSfL "$B/ground_truth/groundtruth_$s.csv" -o "$d/groundtruth_$s.csv"
[ -s "$d/ms25.csv" ] || curl -sSfL "$B/sensor_data/${s}_sen.tar.gz" \
    | tar xzf - -C "$d" --strip-components=1 --wildcards '*/ms25.csv'
if [ ! -s "$d/velodyne_hits.bin" ]; then
  # a truncated gzip stream makes tar exit non-zero; the extracted prefix is still usable
  curl -sSL -r 0-$((VEL_MB * 1000000)) "$B/velodyne_data/${s}_vel.tar.gz" \
      | tar xzf - -C "$d" --strip-components=1 2>/dev/null || true
fi
ls -la "$d"

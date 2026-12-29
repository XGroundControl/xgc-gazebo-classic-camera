#!/usr/bin/env bash
# Check both independently versioned runtime inputs before building or installing.
set -euo pipefail
minimum=1.0.0-3
for package in python3-xgc-camera-contract ros-noetic-xgc-camera-context; do
  actual="$(dpkg-query -W -f='${db:Status-Status} ${Version}' "$package")"
  if [[ "$actual" != installed\ * ]] || ! dpkg --compare-versions "${actual#installed }" ge "$minimum"; then
    echo "Expected installed $package >= $minimum, found $actual" >&2
    exit 1
  fi
done

#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Run on a fresh runner with a trusted triplex_node build.
set -euo pipefail
b="${RUNNER_TEMP:?}/host"
s="$RUNNER_TEMP/lab"
python3 -B simulation/distributed/test_distributed.py --build "$b"
python3 -B simulation/distributed/test_replay_lanes.py --build "$b"
python3 -B simulation/distributed/test_station_cap.py --build "$b"
python3 -B simulation/distributed/test_sustained.py --build "$b"
python3 -B simulation/lab.py --build "$b" --out "$s" "$@"
python3 -B assurance/simulation/test_distributed.py --run "$s/records" "$@"
python3 -B simulation/feedback/run.py --run "$s/records"
python3 -B simulation/viewer/build.py "$s/records/loss-feedforward" --out "$RUNNER_TEMP/loss.html" --lang en
for page in index english compare timing; do
  test -s "$s/review/$page.html"
done
test -s "$RUNNER_TEMP/loss.html"

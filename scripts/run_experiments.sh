#!/usr/bin/env bash
# Run the baseline and fallback experiments back to back, each on a freshly
# restarted PX4 so neither inherits the other's parameter state, then build the
# comparison plots.
set -euo pipefail
cd "$(dirname "$0")/.."

PY=.venv/bin/python
RUNS=("${@:-baseline fallback}")

for cfg in ${RUNS[@]}; do
  echo
  echo "######## $cfg ########"
  ./scripts/px4_sitl.sh
  extra=""
  [ "$cfg" = "fallback_flow" ] && extra="--enable-flow --no-vio"
  $PY -m frozo_gnss.run_demo --config "config/${cfg}.yaml" $extra
done

echo
echo "######## analysis ########"
$PY -m frozo_gnss.analysis.report

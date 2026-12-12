#!/usr/bin/env bash
# Run all 220 Bench2Drive routes in order, one at a time. Resumable: skips routes whose result already exists.
cd "$(dirname "$0")/.."
S=scenario_sweep_220_30nov
echo "sweep start $(date '+%F %T') on $(git rev-parse --short HEAD) + working tree"
for i in $(seq 1 220); do
  read r t < <(sed -n "${i}p" $S/routes.txt)
  name=$(printf "%03d_%s" "$r" "$t")
  if ls $S/runs/$name/res/bench2drive_*.json >/dev/null 2>&1; then echo "[$i/220] $name done, skipping"; continue; fi
  bash $S/run_one.sh "$i"
done
echo "sweep end $(date '+%F %T')"

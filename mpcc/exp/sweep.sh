#!/bin/bash
# [1211_mpcc] sweep.sh CFG SPEED -> obstacles 5 x dev seeds x 10 laps, one run at a time (seeds already in results/CFG.txt are skipped)
E=$(cd "$(dirname "$0")" && pwd)
for s in ${SEEDS:-2026 7 42 4001 4002 4003 11 100 5 13 21 33 77 123 555 999}; do
  grep -q "^obs=5 seed=$s " $E/results/$1.txt 2>/dev/null && continue
  bash $E/trial.sh $1 5 $2 10 $s
done

#!/bin/bash
# [1211_mpcc] sweep.sh CFG SPEED  -> obs 3 and 5 x dev seeds, 10 laps, one run at a time
E=$(cd "$(dirname "$0")" && pwd)
for o in 5 3; do for s in ${SEEDS:-2026 7 42 4001 4002}; do bash $E/trial.sh $1 $o $2 10 $s; done; done

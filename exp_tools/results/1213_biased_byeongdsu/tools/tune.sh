#!/bin/bash
# tune.sh TAG CFG "SEEDS" OBS [MAXLAPS]  -> 결과 한 줄씩 results.tsv 에 추가 (odom=model: GT 없음)
TAG=$1; CFG=$2; SEEDS=$3; OBS=${4:-5}; ML=${5:-10}
D=~/shared_dir/exp_tools/tuning_byeongsu
for s in $SEEDS; do
 for try in 1 2; do
  bash ~/shared_dir/exp_tools/tools/run_exp.sh ${TAG}_o${OBS}_s$s odom=model params=$CFG obs=$OBS seed=$s eval=1 maxlaps=$ML dur=180 $EXTRA > $D/last.out 2>&1
  grep -q "^laps=" $D/last.out && break
  sleep 5
 done
  sleep 3
  python3 - "$TAG" "$OBS" "$s" "$D/last.out" >> $D/results.tsv <<'P'
import sys,re,statistics as st
tag,obs,seed,f=sys.argv[1:]; t=open(f).read()
m=re.search(r'laps=(\d+) best=([\d.]+|-\S*) total_hits=(\d+)',t); lt=re.search(r'lap times: (.*)',t)
laps=[float(x) for x in lt.group(1).split()] if lt else []
stop=re.search(r'stopped: (.*)',t)
print('\t'.join([tag,obs,seed,m.group(1) if m else '?',m.group(3) if m else '?',f'{min(laps):.2f}' if laps else '-',f'{st.median(laps):.2f}' if laps else '-',f'{sum(laps):.1f}' if laps else '-',(stop.group(1) if stop else '?')[:60]]))
P
done

#!/bin/bash
# sess.sh TAG CFG "SEEDS" OBS [STALL_S]  : 평가 방식(세션·재출발)으로 3분 시험, 결과를 sess_results.tsv 에 추가
TAG=$1; CFG=$2; SEEDS=$3; OBS=${4:-5}; STALL=${5:-0}
D=~/shared_dir/exp_tools/tuning_byeongsu
for s in $SEEDS; do
 for try in 1 2; do
  ( source /opt/ros/humble/setup.bash; source ~/forza_ws/race_stack/install/setup.bash
    sleep 25; exec python3 $D/restart_operator.py 4.0 $STALL ) > $D/operator.out 2>&1 &
  OP=$!
  bash ~/shared_dir/exp_tools/tools/run_exp.sh ${TAG}_o${OBS}_s$s odom=model params=$CFG obs=$OBS seed=$s eval=0 recover=0 dur=200 $EXTRA > $D/last.out 2>&1
  kill $OP 2>/dev/null; pkill -f restart_operator.py 2>/dev/null
  OUTDIR=$(grep -m1 '^OUT=' $D/last.out | cut -d= -f2)
  ls $OUTDIR/race_result_*.json >/dev/null 2>&1 && break
  sleep 5
 done
 python3 - "$TAG" "$OBS" "$s" "$OUTDIR" "$D/operator.out" >> $D/sess_results.tsv <<'P'
import sys,json,glob
tag,obs,seed,out,opf=sys.argv[1:]
try:
    d=json.load(open(sorted(glob.glob(out+'/race_result_*.json'))[-1])); ss=d.get('sessions') or []
    mx=max([x['lap_count'] for x in ss],default=0)
    best=min([x['best_lap'] for x in ss if x['lap_count']==mx and x.get('best_lap')],default=None) if mx else None
    col=d['collisions']['total']
    mv=sum(1 for l in open(opf) if '[operator] move' in l)
    ends=','.join(f"{x['lap_count']}:{x['ended_by']}" for x in ss)
    print('\t'.join(map(str,[tag,obs,seed,mx,best if best else '-',len(ss),col,mv,ends[:90]])))
except Exception as e:
    print('\t'.join([tag,obs,seed,'?','-','?','?','?',f'ERR {e}'[:60]]))
P
done

#!/bin/bash
# [1211_mpcc] one MPCC run: trial.sh CFG OBS SPEED LAPS SEED  (env BMPCC_<CONST>=v overrides obstacles.py constants)
# result line appended to exp/results/CFG.txt; run logs in $RUNS (not committed)
E=$(cd "$(dirname "$0")" && pwd)
RUNS=${RUNS:-/tmp/claude-1000/s/319226504929/scratchpad/mpcc/runs}
cd /home/misys/forza_ws/race_stack && set +u && source /opt/ros/humble/setup.bash && source install/setup.bash && export ROS_DOMAIN_ID=30
N=$1_o$2_s$5; rm -rf $RUNS/$N; mkdir -p $RUNS
timeout 260 python3 $E/run_trial.py $2 $RUNS/$N $3 $4 $5 planner/local_planners/berlin_mpcc/mpcc_node.py none > $RUNS/$N.out 2>&1
python3 - $RUNS/$N $2 $5 "$(env | grep ^BMPCC_ | tr '\n' ' ')" >> $E/results/$1.txt <<'P'
import json,glob,sys
o,obs,seed,env=sys.argv[1:5]
try: d=json.load(open(glob.glob(o+'/race_result*.json')[0]))
except Exception as e: print(f"obs={obs} seed={seed} ERROR {e}"); sys.exit()
stop='Stopped after' in open(o+'.out').read()
ev=d.get('collision_events') or []
end='coll:'+ev[0]['kind']+'@(%.2f,%.2f)'%(ev[0]['x'],ev[0]['y']) if ev else ('stop' if stop else 'ok')
t=[round(l['time'],2) for l in d['laps']]
print(f"obs={obs} seed={seed} laps={d['laps_completed']} end={end} best={d['best_lap']} times={t} {env}")
P
tail -1 $E/results/$1.txt

#!/bin/bash
# Usage: mpcc_trial.sh NAME OBSTACLES SPEED LAPS SEED  (records GT for offline analysis only)
D=/home/misys/forza_ws/berlin-speed-data.WiRZGW; OUT=$D/mpcc-runs/$1
cd /home/misys/forza_ws/race_stack && source /opt/ros/humble/setup.bash && source install/setup.bash && export ROS_DOMAIN_ID=30
$D/sim_ctl.sh ensure
# Leftovers of an earlier trial (harness-started only) would drive or publish obstacles.
LEFT=$(pgrep -f "^python3 -u [^ ]*berlin_mpcc/mpcc_node.py|^/usr/bin/python3 /opt/ros/humble/bin/ros2 launch race_manager |^/usr/bin/python3 [^ ]*/lib/race_manager/(scorer|obstacle_spawner) ")
if [ -n "$LEFT" ]; then echo "WARN killing leftover trial processes: $LEFT"; kill -9 $LEFT; sleep 1; fi
mkdir -p $D/mpcc-runs/code/$1 && cp planner/local_planners/berlin_mpcc/*.py $D/mpcc-runs/code/$1/
python3 $D/record_estimation.py $D/mpcc-runs/$1.est & REC=$!
timeout ${TRIAL_TIMEOUT:-260} python3 $D/run_trial.py $2 $OUT $3 $4 $5 planner/local_planners/berlin_mpcc/mpcc_node.py none > /dev/null 2>&1
kill -INT $REC; wait $REC 2>/dev/null
LEFT=$(pgrep -f "^python3 -u [^ ]*berlin_mpcc/mpcc_node.py|^/usr/bin/python3 /opt/ros/humble/bin/ros2 launch race_manager |^/usr/bin/python3 [^ ]*/lib/race_manager/(scorer|obstacle_spawner) ")
if [ -n "$LEFT" ]; then echo "WARN trial left processes behind, killed: $LEFT"; kill -9 $LEFT; fi
python3 - $OUT <<'P'
import json,glob,sys,numpy as np
o=sys.argv[1]; d=json.load(open(glob.glob(o+'/race_result*.json')[0]))
L=open(o+'/drive.log').read().splitlines()
plan=[l.split() for l in L if l.startswith('PLAN ') and len(l.split())==10]
ms=np.array([float(p[6])*1e3 for p in plan]); fails=sum(1 for p in plan if p[7]=='-1.0')
age=np.array([float(l.split()[2]) for l in L if l.startswith('AGE ')])
c=np.array([[float(x) for x in l.split()[1:]] for l in L if l.startswith('CMD ') and len(l.split())==4])
if c.ndim<2 or len(c)<3: print("no driver output", d["collisions"], d.get("collision_events")); sys.exit()
st=c[:,2]; ds=np.diff(st); big=np.abs(ds)>0.01; rev=np.sum(np.diff(np.sign(ds[big]))!=0)/(c[-1,0]-c[0,0])
print(f"laps {d['laps_completed']} times {[l['time'] for l in d['laps']]} best {d['best_lap']} coll {d['collisions']['total']} {d.get('collision_events')}")
print(f"solve ms med {np.median(ms):.1f} p95 {np.percentile(ms,95):.1f} max {ms.max():.0f} | fails {fails}/{len(plan)} | pose age med {np.median(age)*1e3:.0f} ms max {age.max()*1e3:.0f} | steer reversals {rev:.2f}/s | vmax cmd {c[:,1].max():.1f}")
P
python3 $D/estimation_error.py $D/mpcc-runs/$1.est
python3 $D/refined_error.py $OUT/drive.log $D/mpcc-runs/$1.est
python3 $D/detection_accuracy.py $OUT/drive.log $D/mpcc-runs/$1.est

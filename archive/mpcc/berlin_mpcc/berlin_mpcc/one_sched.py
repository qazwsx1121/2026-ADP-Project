"""Run one per-lap schedule offline: one_sched.py SCHED.json SEED N"""
import json, sys
import sim_offline_obs as so
from mpcc import MpccConfig
L = json.load(open(sys.argv[1]))
l = next(l for l in L if l['seed'] == int(sys.argv[2]) and l['n'] == int(sys.argv[3]))
sched = [[tuple(o) for o in lap] for lap in l['schedule']]
for i, lap in enumerate(sched):
    print('lap', i, [tuple(round(v, 3) for v in o) for o in lap])
print(so.run(None, len(sched), MpccConfig(), schedule=sched))

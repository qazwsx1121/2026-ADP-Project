"""Run one generated layout offline: one_layout.py LAYOUTS.json SEED N LAP [laps]"""
import json, sys
import sim_offline_obs as so
from mpcc import MpccConfig
L = json.load(open(sys.argv[1]))
l = next(l for l in L if l['seed'] == int(sys.argv[2]) and l['n'] == int(sys.argv[3]) and l['lap'] == int(sys.argv[4]))
print('obstacles', [tuple(round(v, 3) for v in o) for o in l['obstacles']])
print(so.run([tuple(o) for o in l['obstacles']], int(sys.argv[5]) if len(sys.argv) > 5 else 1, MpccConfig()))

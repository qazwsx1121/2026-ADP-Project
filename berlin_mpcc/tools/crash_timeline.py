"""Analysis only: timeline before a run's first collision (GT used for diagnosis)."""
import ast, glob, json, sys, numpy as np
run = sys.argv[1]; window = float(sys.argv[2]) if len(sys.argv) > 2 else 1.2
d = json.load(open(glob.glob(run + '/race_result*.json')[0]))
ev = d['collision_events'][0]; print('collision', ev)
est = run.rstrip('/') + '.est'
gt = np.array([list(map(float, l.split()[1:6])) for l in open(est) if l.startswith('GT ')])
L = open(run + '/drive.log').read().splitlines()
# Collision time in monotonic clock: first GT sample within 5 cm of the event where the car then stops.
dist = np.hypot(gt[:, 1] - ev['x'], gt[:, 2] - ev['y'])
tc = gt[np.argmax(dist < 0.05), 0]
print(f"collision at monotonic {tc:.2f}")
rp = np.array([list(map(float, l.split()[1:5])) for l in L if l.startswith('RPOSE ')])
for l in L:
    f = l.split()
    if f[0] not in ('PLAN', 'OBS', 'SOLVER_FAIL') or not tc - window < float(f[1]) < tc + 0.1: continue
    t = float(f[1])
    if f[0] == 'PLAN':
        i = np.searchsorted(gt[:, 0], t); g = gt[min(i, len(gt) - 1)]
        j = np.searchsorted(rp[:, 0], t) - 1
        rerr = np.hypot(rp[j, 1] - np.interp(rp[j, 0], gt[:, 0], gt[:, 1]), rp[j, 2] - np.interp(rp[j, 0], gt[:, 0], gt[:, 2])) if j >= 0 else -1
        print(f"{t - tc:+.2f} PLAN est ({float(f[2]):.2f},{float(f[3]):.2f}) v {float(f[5]):.1f} | GT ({g[1]:.2f},{g[2]:.2f}) v {g[4]:.1f} | "
              f"est-GT {np.hypot(float(f[2]) - g[1], float(f[3]) - g[2]):.2f} | last refine err {rerr:.2f} | ms {float(f[6]) * 1e3:.0f} ok {f[7]}")
    elif f[0] == 'OBS':
        print(f"      OBS {[o for o in ast.literal_eval(l.split(' ', 2)[2]) if np.hypot(o[0] - ev['x'], o[1] - ev['y']) < 3]}")
    else:
        print('      ', l[:70])
gl = [l for l in open(est) if l.startswith('OB ') and abs(float(l.split()[1]) - tc) < 0.5]
if gl: print('GT obstacles:', gl[-1].split()[2:])

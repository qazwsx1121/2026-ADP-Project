"""near-miss metric: per pass of the lap, count passes where |steer| >= 0.33 while v >= 4.0 (any s), and where in s 40..45.
usage: panic.py <tag prefix>..."""
import csv,glob,sys
import numpy as np
def f(r,k):
    try: return float(r[k])
    except: return float('nan')
for tag in sys.argv[1:]:
    laps=0; ev_all=0; ev_c=0; dmax=[]
    for d in glob.glob(f'*_{tag}_s*'):
        try: rows=list(csv.DictReader(open(d+'/trace.csv')))
        except Exception: continue
        ev=[float(r['t']) for r in csv.DictReader(open(d+'/events.csv')) if r['event']=='obstacles']
        if not ev: continue
        bounds=ev+[1e9]
        for i in range(len(ev)):
            seg=[r for r in rows if bounds[i]<=f(r,'t')<bounds[i+1] and f(r,'v')>0.3]
            if len(seg)<100: continue
            laps+=1
            hit=[r for r in seg if abs(f(r,'steer_cmd'))>=0.33 and f(r,'v')>=4.0]
            ev_all+=bool(hit)
            ev_c+=any(40<=f(r,'s')<=45 for r in hit)
            c=[f(r,'d') for r in seg if 40<=f(r,'s')<=44]
            if c: dmax.append(max(c))
    dm=np.median(dmax) if dmax else float('nan')
    print(f"{tag:12s} laps {laps:4d} | high-speed full-steer laps {ev_all:3d} ({100*ev_all/max(1,laps):4.1f}%) | in s40-45 {ev_c:3d} ({100*ev_c/max(1,laps):4.1f}%) | d(s40-44) max median {dm:.2f}")

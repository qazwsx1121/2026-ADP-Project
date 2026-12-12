"""Run sim_offline_obs over many layouts in parallel (development tool).
Usage: batch_offline.py LAYOUTS.json [workers] [laps] [key=value ...]"""
import json
import sys
from multiprocessing import Pool

def job(args):
    layout, laps, overrides = args
    import sim_offline_obs as so
    from mpcc import MpccConfig
    cfg = MpccConfig()
    for key, value in overrides:
        setattr(cfg, key, type(getattr(cfg, key))(value))
    if 'schedule' in layout:
        schedule = [[tuple(o) for o in lap] for lap in layout['schedule']]
        return layout, so.run(None, len(schedule), cfg, schedule=schedule)
    obstacles = [tuple(o) for o in layout['obstacles']]
    return layout, so.run(obstacles, laps, cfg)

if __name__ == '__main__':
    layouts = json.load(open(sys.argv[1]))
    workers = int(sys.argv[2]) if len(sys.argv) > 2 else 4
    laps = int(sys.argv[3]) if len(sys.argv) > 3 else 1
    overrides = [a.split('=') for a in sys.argv[4:]]
    crashes = 0
    with Pool(workers) as pool:
        for layout, result in pool.imap_unordered(job, [(l, laps, overrides) for l in layouts]):
            bad = 'crash None' not in result
            crashes += bad
            print(f"{'CRASH' if bad else 'ok   '} seed {layout['seed']} n {layout['n']} lap {layout['lap']} | {result}", flush=True)
    print(f"total {len(layouts)} layouts, crashes {crashes}")

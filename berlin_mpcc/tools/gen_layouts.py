"""Development layouts from the Race Manager's own placement module (imported, not
modified), with its default parameters and *development* seeds. Each seed gives the
same lap-by-lap sequence the spawner would draw.
Usage: gen_layouts.py OUT.json SEED_FROM SEED_TO LAPS"""
import json, math, random, sys
sys.path.insert(0, '/home/misys/forza_ws/race_stack/utilities/nodes/race_manager')
from race_manager.placement import draw, generate_candidates, parse_recipe
from race_manager.track import Track
WP = '/home/misys/forza_ws/race_stack/stack_master/maps/berlin/global_waypoints.json'
P = dict(size=0.30, wall_margin=0.15, car_width=0.31, squeeze_clearance=0.05)
RECIPES = ['chicane:1:0.10 forced:1:0.20', 'forced:2:0.20', 'chicane:2:0.10', 'forced:1:0.30 either:1:0.20']
track = Track(WP)
cands = generate_candidates(track, spacing=0.5, d_step=0.10, thetas=[0.0, math.pi / 8, math.pi / 4, 3 * math.pi / 8],
                            exclusion_ahead=5.0, exclusion_behind=1.0, min_severity=0.0, **P)
recipes = [(r, *parse_recipe(r)) for r in RECIPES]
out = []
for seed in range(int(sys.argv[2]), int(sys.argv[3])):
    for n in (1, 3, 5):
        rng = random.Random(seed)
        for lap in range(int(sys.argv[4])):
            recipe, spread, slots = rng.choice(recipes)
            chosen, _ = draw(cands, n, rng, track, min_obstacle_gap=0.50, slots=slots, chicane_span=2.5, spread=spread, **P)
            out.append({'seed': seed, 'n': n, 'lap': lap, 'obstacles': [(c.x, c.y, c.theta) for c in chosen]})
json.dump(out, open(sys.argv[1], 'w'))
print(len(out), 'layouts')

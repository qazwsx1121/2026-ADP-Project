"""Exact Race Manager layouts for development seeds: the spawner's own placement
module (imported, not modified) with the installed race_manager_params.yaml.
Usage: gen_layouts2.py OUT.json "SEEDS" "COUNTS" LAPS"""
import json, math, random, sys, yaml
sys.path.insert(0, '/home/misys/forza_ws/race_stack/utilities/nodes/race_manager')
from race_manager.placement import draw, generate_candidates, parse_recipe
from race_manager.track import Track
P = yaml.safe_load(open('/home/misys/forza_ws/race_stack/install/race_manager/share/race_manager/config/race_manager_params.yaml'))['obstacle_spawner']['ros__parameters']
WP = '/home/misys/forza_ws/race_stack/stack_master/maps/berlin/global_waypoints.json'
track = Track(WP)
common = dict(size=P['obstacle_size'], wall_margin=P['wall_margin'], car_width=P['car_width'], squeeze_clearance=P['squeeze_clearance'])
cands = generate_candidates(track, spacing=P['candidate_spacing'], d_step=P['candidate_d_step'], thetas=list(P['candidate_thetas']),
                            exclusion_ahead=P['exclusion_ahead'], exclusion_behind=P['exclusion_behind'], min_severity=P['min_severity'], **common)
recipes = [(r, *parse_recipe(r)) for r in P['recipes']]
out = []
for seed in map(int, sys.argv[2].split()):
    for n in map(int, sys.argv[3].split()):
        rng = random.Random(seed)
        for lap in range(int(sys.argv[4])):
            recipe, spread, slots = rng.choice(recipes)
            chosen, _ = draw(cands, n, rng, track, min_obstacle_gap=P['min_obstacle_gap'], slots=slots,
                             chicane_span=P['chicane_span'], spread=spread, **common)
            out.append({'seed': seed, 'n': n, 'lap': lap, 'recipe': recipe, 'ids': [c.id for c in chosen],
                        'obstacles': [(c.x, c.y, c.theta) for c in chosen]})
json.dump(out, open(sys.argv[1], 'w'))
print(len(out), 'layouts')

"""LiDAR obstacles -> per-stage lateral corridor for the MPCC (no ground truth).

1. Scan points farther than WALL_GAP from any mapped wall are obstacle points
   (the Berlin map is static map data, not ground truth).
2. Points are projected to path coordinates (s along the raceline, n lateral,
   left positive) and clustered along s.
3. A short memory keeps obstacles that left the field of view (the car passes
   alongside them while the LiDAR sees them only partly).
4. For every obstacle a passing side is chosen: the feasible side that needs
   the smaller lateral shift from the current path, with hysteresis so the
   choice does not flip while passing. The MPCC lateral bounds of the stages
   that overlap the obstacle in s are then narrowed to that side.
"""
import itertools
import math
from pathlib import Path

import numpy as np
import yaml
from PIL import Image
from scipy.ndimage import distance_transform_edt
from scipy.spatial import cKDTree

WALL_GAP = 0.12          # scan points this far from mapped walls are obstacles ...
WALL_GAP_PER_M = 0.015   # ... plus this per metre of range (heading error grows with range)
TRACK_EDGE_GAP = 0.10    # and this far inside the track bounds of the raceline
CONFIRM_SCANS = 2        # an obstacle is used after this many detections
SCAN_OFFSET = 0.27       # LiDAR ahead of base_link (sim.yaml scan_distance_to_base_link)
MAX_RANGE = 8.0          # ignore farther points (sparse, noisy)
CLUSTER_GAP = 0.25       # points closer than this along the boundary belong together
MIN_POINTS = 3
MIN_WIDTH = 0.30         # assumed lateral extent of a partly seen obstacle (0.3 m box)
MIN_DEPTH = 0.45         # hidden side of an obstacle: assumed depth along s (0.3 m box, any yaw)
MEMORY = 1.0             # seconds an unseen obstacle is kept
MATCH_DISTANCE = 0.5     # same obstacle across scans if centers are closer
LATERAL_MARGIN = 0.06    # extra clearance beside an obstacle (beyond the footprint)
LONGITUDINAL_MARGIN = 0.10
SIDE_HYSTERESIS = 0.15   # metres of extra shift tolerated before switching sides
WEAVE_SPEED = 4.0        # speed at which a weave between obstacles is judged [m/s]
SWITCH_RATIO_BASE = 1.2  # weaving between obstacles needs this many m per m of lateral change
SWITCH_RATIO_PER_SPEED = 0.15
INFEASIBLE_COST = 10.0
WEAVE_DEFICIT_COST = 100.0  # per m of lateral change that does not fit between two obstacles
LOCK_BREAK_COST = 3.0    # cost of giving up an already committed side
CAP_DECEL = 6.0          # deceleration assumed ahead of a speed cap [m/s^2]
SQUEEZE_SPEED = 3.0      # a side is passable if the margins fit at this speed [m/s]
SQUEEZE_EXTRA = 0.02     # ... with this much to spare [m]
WEAVE_SPEED_MIN = 2.5    # lowest speed cap for a tight weave [m/s]
WEAVE_LAT_ACC = 6.0      # lateral acceleration allowed in the S-curve between two obstacles [m/s^2]
WEAVE_CURVE_MIN = 1.5    # floor of the S-curve speed cap [m/s]
DEFICIT_COST = 50.0      # per m of missing width on an infeasible side
WEAVE_FAIL_COUNT = 2     # MPCC failures among the last WEAVE_FAIL_WINDOW solves while weaving ...
WEAVE_FAIL_WINDOW = 5    # ... mark the weave as not executable
WEAVE_FAIL_COST = 10.0   # cost added to a weave the MPCC failed to execute
import os as _os
DEBUG_SIDES = bool(_os.environ.get('DEBUG_SIDES'))
# [담당] 이 파일의 함수는 서병수 담당. weave_pairs 함수와 시험용 env 설정 3개(BERLIN_WEAVE_ALL_PAIRS, BERLIN_OBS_MARGIN,
#        BERLIN_ROOM_WEIGHT)만 지민혁 담당 (12/11~12/12)
# Weave check between every pair of obstacles, not only neighbours in s order (env BERLIN_WEAVE_ALL_PAIRS,
# default 1; 0 = neighbours only = behaviour before 12/11). With three obstacles, one far to the side can sit between
# two close ones in s order; the neighbour-only check then accepted 'left of the first, right of the second'
# 1 m later (12/11 ROS runs: s46.6/46.6/47.6 cluster, 4 of 4 crashed).
WEAVE_ALL_PAIRS = _os.environ.get('BERLIN_WEAVE_ALL_PAIRS', '1') != '0'
# Test override of the clearance beside obstacles (env BERLIN_OBS_MARGIN [m], default 0.06 above).
LATERAL_MARGIN = float(_os.environ.get('BERLIN_OBS_MARGIN') or LATERAL_MARGIN)
OBS_SPEED_GAIN = 1.2     # speed cap near obstacles: gain * raceline speed + offset
OBS_SPEED_OFFSET = 0.5
OBS_SPEED_MAX = 5.0      # ... and never above this: what lies behind an obstacle is hidden
                         # until the car is beside it, so keep enough time to react [m/s]
POINT_GRID = 0.03         # obstacle point memory resolution [m]
MAX_POINTS = 300
FEASIBLE_EXTRA = 0.10    # a side is passable with this much room to spare
LOCK_HITS = 5            # detections before a side can be locked
ROOM_WEIGHT = 1.0        # side choice: metres of shift traded per metre of spare room ...
ROOM_CAP = 0.6           # ... counting spare room up to this much
# Side choice: weight of spare room against the lateral shift (env BERLIN_ROOM_WEIGHT, default 1.0 = before 12/11).
# 3.0 prefers the wide side of an obstacle over a tight one that needs less shift (offline, 12/11: crashes
# 38 -> 32 on the 154 eval layouts and 38 -> 32 on 144 layouts of other seeds, lap time unchanged).
ROOM_WEIGHT = float(_os.environ.get('BERLIN_ROOM_WEIGHT') or ROOM_WEIGHT)
REF_BUFFER = 0.05        # the lateral reference passes this much wider than the bound
RAMP_BASE = 1.5          # the reference starts shifting RAMP_BASE + RAMP_PER_SPEED * v
RAMP_PER_SPEED = 0.25    # metres (in s) before the obstacle zone, and returns as fast


class Obstacle:
    def __init__(self, points, s, n, t):
        self.side = 0            # +1 pass left, -1 pass right, 0 undecided
        self.locked = False      # side frozen once the avoidance manoeuvre has started
        self.hits = 0
        self.points = np.empty((0, 2))
        self.sn = np.empty((0, 2))
        self.update(points, s, n, t)

    def update(self, points, s, n, t, length=None):
        # Obstacles are static: different viewpoints show different faces, so the
        # extent is the union of everything seen (thinned on a POINT_GRID grid).
        if length is not None and len(self.sn):
            s = self.sn[0, 0] + (s - self.sn[0, 0] + length / 2) % length - length / 2
        pts = np.vstack((self.points, points))
        sn = np.vstack((self.sn, np.column_stack((s, n))))
        _, keep = np.unique(np.round(pts / POINT_GRID).astype(int), axis=0, return_index=True)
        keep = np.sort(keep)[-MAX_POINTS:]
        self.points, self.sn = pts[keep], sn[keep]
        self.center = self.points.mean(axis=0)
        self.s_min, self.s_max = float(self.sn[:, 0].min()), float(self.sn[:, 0].max())
        self.n_min, self.n_max = float(self.sn[:, 1].min()), float(self.sn[:, 1].max())
        self.seen = t
        self.hits += 1

    @property
    def confirmed(self):
        return self.hits >= CONFIRM_SCANS


class ObstacleField:
    def __init__(self, track, map_yaml, half_width, half_length, footprint_offset=0.0,
                 boundary_margin=0.0, margin_speed=0.0):
        self.track = track
        self.half_width = half_width
        # Clearance the MPCC keeps from every corridor edge: margin + margin_speed * v.
        self.boundary_margin = boundary_margin
        self.margin_speed = margin_speed
        self.half_length = half_length
        # The footprint spans [offset - half_length, offset + half_length] ahead of base_link.
        self.front = footprint_offset + half_length
        self.rear = footprint_offset - half_length
        meta = yaml.safe_load(open(map_yaml))
        image = np.array(Image.open(Path(map_yaml).parent / meta['image']).convert('L'))[::-1]
        free = (255 - image) / 255.0 < meta['occupied_thresh']
        self.wall_distance = distance_transform_edt(free) * meta['resolution']
        self.resolution = meta['resolution']
        self.origin = np.array(meta['origin'][:2], dtype=float)
        # Dense raceline for vectorized projection.
        L = track.length
        s = np.arange(0.0, L, 0.02)
        self.dense_s = s
        self.dense_xy = np.column_stack((np.interp(s, track.s, track.x), np.interp(s, track.s, track.y)))
        psi = np.interp(s, track.s, track.psi)
        self.dense_t = np.column_stack((np.cos(psi), np.sin(psi)))
        self.tree = cKDTree(self.dense_xy)
        self.obstacles = []
        self.weave_caps = []
        # Solver feedback: weaves (pairs of obstacles passed on opposite sides)
        # the MPCC could not execute. The side choice only approximates the
        # vehicle's limits (turning radius in a curved track); a weave the
        # optimiser finds infeasible is given up for the other combinations.
        self.active_weaves = []
        self.failed_weaves = set()
        self.recent_results = []

    def solver_result(self, ok):
        """Report whether the last MPCC solve succeeded."""
        # Failures need not be consecutive: a weave at the edge of what the
        # car can do alternates between failed and barely solved plans.
        self.recent_results = (self.recent_results + [ok])[-WEAVE_FAIL_WINDOW:]
        if not ok and self.recent_results.count(False) >= WEAVE_FAIL_COUNT and self.active_weaves:
            # The nearest weave is the one being executed.
            self.failed_weaves.add(self.active_weaves[0])

    # ------------------------------------------------------------ detection
    def to_path(self, xy):
        _, i = self.tree.query(xy)
        d = xy - self.dense_xy[i]
        t = self.dense_t[i]
        along = np.sum(d * t, axis=1)
        s = (self.dense_s[i] + along) % self.track.length
        n = t[:, 0] * d[:, 1] - t[:, 1] * d[:, 0]
        return s, n

    def update(self, ranges, angle_min, angle_increment, pose, now):
        """ranges: scan; pose: (x, y, yaw) of base_link at scan time."""
        ranges = np.asarray(ranges, dtype=float)
        angles = angle_min + angle_increment * np.arange(len(ranges))
        valid = np.isfinite(ranges) & (ranges > 0.05) & (ranges < MAX_RANGE)
        x, y, yaw = pose
        lx, ly = x + SCAN_OFFSET * math.cos(yaw), y + SCAN_OFFSET * math.sin(yaw)
        a = yaw + angles[valid]
        r = ranges[valid]
        xy = np.column_stack((lx + r * np.cos(a), ly + r * np.sin(a)))
        col = np.floor((xy[:, 0] - self.origin[0]) / self.resolution).astype(int)
        row = np.floor((xy[:, 1] - self.origin[1]) / self.resolution).astype(int)
        inside = (col >= 0) & (col < self.wall_distance.shape[1]) & (row >= 0) & (row < self.wall_distance.shape[0])
        away = np.zeros(len(xy), dtype=bool)
        away[inside] = self.wall_distance[row[inside], col[inside]] > WALL_GAP + WALL_GAP_PER_M * r[inside]
        if np.any(away):
            s_pts, n_pts = self.to_path(xy[away])
            d_left, d_right = self.track.lateral_bounds(s_pts)
            on_track = (n_pts < d_left - TRACK_EDGE_GAP) & (n_pts > -d_right + TRACK_EDGE_GAP)
            away[np.flatnonzero(away)[~on_track]] = False
        points = xy[away]
        clusters = []
        if len(points) >= MIN_POINTS:
            # Scan order is angular order, so split where consecutive points jump.
            breaks = np.flatnonzero(np.hypot(*np.diff(points, axis=0).T) > CLUSTER_GAP) + 1
            for group in np.split(points, breaks):
                if len(group) >= MIN_POINTS:
                    clusters.append(group)
        for group in clusters:
            s, n = self.to_path(group)
            s = self.track_unwrap(s)
            center = group.mean(axis=0)
            match = min(self.obstacles, key=lambda o: np.hypot(*(o.center - center)), default=None)
            if match is not None and np.hypot(*(match.center - center)) < MATCH_DISTANCE:
                match.update(group, s, n, now, self.track.length)
            else:
                self.obstacles.append(Obstacle(group, s, n, now))
        self.obstacles = [o for o in self.obstacles if now - o.seen < MEMORY]
        return len(points)

    def alignment_error(self, ranges, angle_min, angle_increment, pose, max_range=6.0):
        """Median distance of scan points to mapped walls for a given pose."""
        ranges = np.asarray(ranges, dtype=float)[::4]
        angles = angle_min + 4 * angle_increment * np.arange(len(ranges))
        valid = np.isfinite(ranges) & (ranges > 0.05) & (ranges < max_range)
        if np.count_nonzero(valid) < 30:
            return math.nan
        x, y, yaw = pose
        a = yaw + angles[valid]
        px = x + SCAN_OFFSET * math.cos(yaw) + ranges[valid] * np.cos(a)
        py = y + SCAN_OFFSET * math.sin(yaw) + ranges[valid] * np.sin(a)
        col = np.floor((px - self.origin[0]) / self.resolution).astype(int)
        row = np.floor((py - self.origin[1]) / self.resolution).astype(int)
        inside = (col >= 0) & (col < self.wall_distance.shape[1]) & (row >= 0) & (row < self.wall_distance.shape[0])
        if np.count_nonzero(inside) < 30:
            return math.nan
        return float(np.median(self.wall_distance[row[inside], col[inside]]))

    def track_unwrap(self, s):
        """Keep a cluster's s contiguous across the start line."""
        L = self.track.length
        ref = s[0]
        return ref + (s - ref + L / 2) % L - L / 2

    def signature(self):
        """Identity and passing side of the confirmed obstacles: when it changes,
        the MPCC constraints changed abruptly."""
        return tuple(sorted((id(o), o.side) for o in self.obstacles if o.confirmed))

    # ------------------------------------------------------------- corridor
    # weave_pairs 함수는 지민혁 담당
    @staticmethod
    def weave_pairs(options, sides):
        """(option, side) pairs to check for a lateral change; options are sorted by s."""
        items = list(zip(options, sides))
        if WEAVE_ALL_PAIRS:
            return list(itertools.combinations(items, 2))
        return list(zip(items, items[1:]))

    # corridor_function 함수는 서병수 담당 (S자 검사에서 weave_pairs 를 부르는 두 줄만 지민혁)
    def corridor_function(self, car_s, car_n, car_v=0.0):
        """Return f(s_bar) -> (low, high) for the MPCC, deciding passing sides."""
        L = self.track.length
        active = []
        for o in self.obstacles:
            if not o.confirmed:
                continue
            # Hidden depth: the far side is at least MIN_DEPTH beyond the visible face.
            ahead = (o.s_min - car_s + L / 2) % L - L / 2
            s_lo = car_s + ahead
            s_hi = s_lo + max(o.s_max - o.s_min, MIN_DEPTH)
            if s_hi < car_s + self.rear - 1.0:
                continue
            active.append((s_lo, s_hi, o))
        active.sort(key=lambda a: a[0])
        # Width the MPCC needs between obstacle and wall: obstacle clearance plus
        # the car and its speed-dependent margins on both sides.
        fixed_width = LATERAL_MARGIN + 2 * (self.half_width + self.boundary_margin)
        # Comfortable at the current speed (preference) ...
        width_fast = fixed_width + 2 * self.margin_speed * car_v + FEASIBLE_EXTRA
        # ... and passable at all, slowly (feasibility).
        width_min = fixed_width + 2 * self.margin_speed * SQUEEZE_SPEED + SQUEEZE_EXTRA
        need = self.half_width + LATERAL_MARGIN
        # Per obstacle: lateral limits for passing left / right and the cost of each side.
        options = []
        for s_lo, s_hi, o in active:
            # Track width over the whole stretch where the footprint is beside the obstacle.
            dl, dr = self.track.lateral_bounds(np.linspace(s_lo - self.front - LONGITUDINAL_MARGIN,
                                                           s_hi - self.rear + LONGITUDINAL_MARGIN, 9))
            # A partly seen obstacle may extend further on either side: assume the
            # hidden part (up to MIN_WIDTH in total) lies on the side being evaluated.
            edge_left = max(o.n_max, o.n_min + MIN_WIDTH)
            edge_right = min(o.n_min, o.n_max - MIN_WIDTH)
            room = {1: float(np.min(dl)) - edge_left, -1: edge_right + float(np.min(dr))}
            n_pass = {1: edge_left + need, -1: edge_right - need}   # car centre limit
            cost, fit_speed = {}, {}
            for side in (1, -1):
                shift = max(0.0, side * (n_pass[side] - car_n))
                spare = room[side] - width_fast
                deficit = width_min - room[side]
                cost[side] = (shift - ROOM_WEIGHT * min(spare, ROOM_CAP)
                              + (INFEASIBLE_COST + DEFICIT_COST * deficit if deficit > 0 else 0.0)
                              - (SIDE_HYSTERESIS if o.side == side else 0.0))
                # Highest speed at which the MPCC margins still fit beside the obstacle.
                fit_speed[side] = (room[side] - fixed_width - SQUEEZE_EXTRA) / (2 * self.margin_speed) \
                    if self.margin_speed > 0 else math.inf
            # Commit to the side once the reference has started to shift:
            # switching sides close to an obstacle cannot be completed in time.
            # Never lock a side that does not fit (yet): more of the obstacle may show up.
            if (o.side != 0 and o.hits >= LOCK_HITS and room[o.side] >= width_min
                    and s_lo - self.front - car_s < RAMP_BASE + RAMP_PER_SPEED * car_v):
                o.locked = True
            elif o.locked and room[o.side] < width_min:
                # More of the obstacle showed up and the committed side no longer fits.
                o.locked = False
            options.append((s_lo, s_hi, o, n_pass, cost, fit_speed))
        # Choose all sides jointly: weaving between two close obstacles needs
        # enough longitudinal distance for the lateral change.
        # The MPCC can brake for a weave, so judge it at a moderate speed.
        switch_ratio = SWITCH_RATIO_BASE + SWITCH_RATIO_PER_SPEED * min(car_v, WEAVE_SPEED)
        best, best_cost = None, math.inf
        for combo in itertools.product((1, -1), repeat=len(options)):
            # A locked side can still be given up (e.g. a second obstacle shows up
            # behind the first), but only for a clear gain; the shift cost already
            # accounts for how far the car is from the new side.
            total = sum(opt[4][side] + (LOCK_BREAK_COST if opt[2].locked and opt[2].side != side else 0.0)
                        for opt, side in zip(options, combo))
            for (a, sa), (b, sb) in self.weave_pairs(options, combo):
                if sa == sb:
                    continue
                if (id(a[2]), id(b[2])) in self.failed_weaves:
                    total += WEAVE_FAIL_COST
                # Lateral change forced by the two limits (none if they overlap).
                lateral = max(0.0, sa * (a[3][sa] - b[3][sb]))
                distance = b[0] - a[1] - (self.front - self.rear)
                # No lateral change (the car fits between the two limits) is
                # always possible, even if the obstacles overlap along the path.
                if lateral > 0.0 and distance < lateral * switch_ratio:
                    # Penalise by the lateral change that cannot be made in time.
                    # A weave that does not fit is a physical impossibility (turning
                    # radius), worse than a side that is only tighter than the margins.
                    total += 2 * INFEASIBLE_COST + WEAVE_DEFICIT_COST * (lateral - max(distance, 0.0) / switch_ratio)
            if total < best_cost:
                best, best_cost = combo, total
        for opt, side in zip(options, best or ()):
            opt[2].side = side
        self.active_weaves = [(id(a[2]), id(b[2]))
                              for (a, sa), (b, sb) in zip(zip(options, best or ()), zip(options[1:], (best or ())[1:]))
                              if sa != sb]
        alive = {id(o) for o in self.obstacles}
        self.failed_weaves = {w for w in self.failed_weaves if w[0] in alive and w[1] in alive}
        # A weave between two close obstacles is only possible slowly: cap the
        # speed from before the first to the second obstacle accordingly.
        self.weave_caps = []
        for opt, side in zip(options, best or ()):
            if opt[5][side] < car_v + 3.0:
                # A tight side: pass no faster than the margins allow.
                self.weave_caps.append((opt[0] - self.front - RAMP_BASE,
                                        opt[1] - self.rear, max(opt[5][side], WEAVE_SPEED_MIN)))
        for (a, sa), (b, sb) in self.weave_pairs(options, best or ()):
            lateral = max(0.0, sa * (a[3][sa] - b[3][sb]))
            if sa == sb or lateral <= 0.0:
                continue
            distance = max(b[0] - a[1] - (self.front - self.rear), 0.0)
            v_weave = (distance / lateral - SWITCH_RATIO_BASE) / SWITCH_RATIO_PER_SPEED
            v_weave = max(v_weave, WEAVE_SPEED_MIN)
            # S-curve between the two obstacles: a lateral change over the gap
            # needs a curvature of about 4 * lateral / gap^2 (two arcs), so the
            # speed must keep the lateral acceleration v^2 * kappa bounded.
            gap = max(b[0] - a[1], 0.1)
            v_curve = gap * math.sqrt(WEAVE_LAT_ACC / (4.0 * lateral))
            v_weave = min(v_weave, max(v_curve, WEAVE_CURVE_MIN))
            if v_weave < car_v + 3.0:
                self.weave_caps.append((a[0] - self.front - RAMP_BASE, b[1] - self.rear, v_weave))
        if DEBUG_SIDES and options:
            print('   sides car_s %.2f n %.2f v %.1f best %s cost %.2f' % (car_s, car_n, car_v, best, best_cost))
            for opt in options:
                print('      s %.2f..%.2f pass %s cost %s locked %s' % (opt[0], opt[1], {k: round(v, 2) for k, v in opt[3].items()},
                                                                       {k: round(v, 2) for k, v in opt[4].items()}, opt[2].locked))

        def corridor(s_bar, speeds=None):
            d_left, d_right = self.track.body_bounds(s_bar)
            low, high = -d_right.copy(), d_left.copy()
            n_ref = np.zeros_like(s_bar)
            v_cap = np.full(len(s_bar), np.inf)
            for s_from, s_to, v_weave in self.weave_caps:
                # Constant cap over the stretch, and a braking ramp up to it.
                before = np.maximum(s_from - s_bar, 0.0)
                profile = np.sqrt(v_weave**2 + 2.0 * CAP_DECEL * before)
                v_cap = np.where(s_bar <= s_to, np.minimum(v_cap, profile), v_cap)
            for k, s in enumerate(s_bar):
                v = 0.0 if speeds is None else float(speeds[k])
                # Stage s is the base_link progress; the footprint covers
                # [s + rear, s + front]. Half a stage of travel is added both ways.
                pad = LONGITUDINAL_MARGIN + 0.5 * v * 0.05
                ramp = RAMP_BASE + RAMP_PER_SPEED * v
                for s_lo, s_hi, o in active:
                    zone_lo, zone_hi = s_lo - self.front - pad, s_hi - self.rear + pad
                    if zone_lo - ramp <= s <= zone_hi:
                        # Avoiding leaves the raceline: do not exceed its speed
                        # profile (plus a margin) while beside or swerving to an obstacle.
                        v_cap[k] = min(v_cap[k], OBS_SPEED_MAX,
                                       OBS_SPEED_GAIN * float(np.interp(s, self.track.s, self.track.speed))
                                       + OBS_SPEED_OFFSET)
                    elif s < zone_lo - ramp:
                        # Brake towards the zone cap before reaching it.
                        v_cap[k] = min(v_cap[k], math.sqrt(OBS_SPEED_MAX**2 + 2.0 * CAP_DECEL * (zone_lo - ramp - s)))
                    if zone_lo <= s <= zone_hi:
                        if o.side > 0:
                            low[k] = max(low[k], o.n_max + LATERAL_MARGIN)
                        else:
                            high[k] = min(high[k], o.n_min - LATERAL_MARGIN)
                    # Lateral reference: shift early and smoothly to the passing side.
                    before = zone_lo - s
                    after = s - zone_hi
                    weight = 1.0 - max(before, after, 0.0) / ramp
                    if weight <= 0:
                        continue
                    offset = self.half_width + LATERAL_MARGIN + REF_BUFFER
                    if o.side > 0:
                        n_ref[k] = max(n_ref[k], weight * max(o.n_max + offset, 0.0))
                    else:
                        n_ref[k] = min(n_ref[k], weight * min(o.n_min - offset, 0.0))
            # Never hand the solver an empty corridor; the slack handles the rest.
            bad = low > high - 2 * self.half_width
            mid = 0.5 * (low + high)
            low[bad] = mid[bad] - self.half_width
            high[bad] = mid[bad] + self.half_width
            n_ref = np.clip(n_ref, low + self.half_width, high - self.half_width)
            return low, high, n_ref, v_cap
        return corridor

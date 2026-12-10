"""Build fallback course inputs from the original Gym Berlin occupancy raster."""

import json
from pathlib import Path
import shutil


def generate_waypoints(image, config, output):
    import numpy as np
    from matplotlib.figure import Figure
    from PIL import Image
    from scipy import ndimage

    with Image.open(image) as source:
        free = np.asarray(source.convert("L")) >= 255 * (1 - config["free_thresh"])
    resolution = float(config["resolution"])
    ox, oy = config["origin"][:2]
    start = np.array([0.5, 1.25])
    spawn_col = int((start[0] - ox) / resolution)
    spawn_row = free.shape[0] - 1 - int((start[1] - oy) / resolution)
    labels, _ = ndimage.label(free)
    if labels[spawn_row, spawn_col] == 0:
        raise RuntimeError("The Berlin start pose is outside the free track")
    track = labels == labels[spawn_row, spawn_col]
    filled = ndimage.binary_fill_holes(track)
    holes, count = ndimage.label(filled & ~track)
    if not count:
        raise RuntimeError("Berlin track does not enclose an infield")
    areas = np.bincount(holes.ravel())[1:]
    infield = holes == areas.argmax() + 1
    outside_dist = ndimage.distance_transform_edt(filled)
    inside_dist = ndimage.distance_transform_edt(~infield)
    contours = Figure().subplots().contour(outside_dist - inside_dist, levels=[0]).allsegs[0]
    loops = [line for line in contours if len(line) > 100 and np.allclose(line[0], line[-1])]
    if not loops:
        raise RuntimeError("Could not extract a closed Berlin centerline")
    pixels = max(loops, key=len)
    xy = np.column_stack((ox + (pixels[:, 0] + 0.5) * resolution,
                          oy + (free.shape[0] - pixels[:, 1] - 0.5) * resolution))
    distance = np.r_[0., np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
    samples = np.arange(0., distance[-1], 0.10)
    xy = np.column_stack([np.interp(samples, distance, xy[:, axis]) for axis in (0, 1)])
    xy = ndimage.gaussian_filter1d(xy, sigma=1.8, axis=0, mode="wrap")
    index = np.argmin(np.linalg.norm(xy - start, axis=1))
    xy = np.roll(xy, -int(index), axis=0)
    if (xy[1] - xy[-1]) @ [np.cos(-0.7), np.sin(-0.7)] < 0:
        xy = np.r_[xy[:1], xy[:0:-1]]
    rows = free.shape[0] - 1 - np.floor((xy[:, 1] - oy) / resolution).astype(int)
    cols = np.floor((xy[:, 0] - ox) / resolution).astype(int)
    clearance = ndimage.distance_transform_edt(track)[rows, cols] * resolution
    if clearance.min() < 0.25:
        raise RuntimeError(f"Generated Berlin centerline has insufficient wall clearance: {clearance.min():.2f} m")
    xy = np.r_[xy, xy[:1]]
    increments = np.linalg.norm(np.diff(xy, axis=0), axis=1)
    distance = np.r_[0., np.cumsum(increments)]
    headings = xy[1:] - xy[:-1]
    headings = np.r_[headings, headings[:1]]
    widths = np.r_[clearance, clearance[:1]]
    points = [{"id": i, "s_m": float(s), "x_m": float(x), "y_m": float(y),
               "d_right": float(w), "d_left": float(w), "vx_mps": 2.0,
               "psi_rad": float(np.arctan2(dy, dx))}
              for i, ((x, y), (dx, dy), w, s) in enumerate(zip(xy, headings, widths, distance))]
    waypoint_array = {"header": {"frame_id": "map"}, "wpnts": points}
    payload = {
        "map_info_str": {"data": "Berlin shakedown centerline derived from the Gym occupancy map"},
        "est_lap_time": {"data": float(distance[-1] / 2.0)},
        "centerline_markers": {"markers": []},
        "centerline_waypoints": waypoint_array,
        "global_traj_markers_iqp": {"markers": []},
        "global_traj_wpnts_iqp": waypoint_array,
        "global_traj_markers_sp": {"markers": []},
        "global_traj_wpnts_sp": waypoint_array,
        "trackbounds_markers": {"markers": []},
    }
    Path(output).write_text(json.dumps(payload))
    return len(points), float(distance[-1]), float(clearance.min())


def prepare_fallback(target, missing, record):
    from PIL import Image
    import yaml

    gym = Path("original").resolve()
    config = yaml.safe_load((gym / "berlin.yaml").read_text())
    target_yaml = target / "berlin.yaml"
    if target_yaml.exists() and yaml.safe_load(target_yaml.read_text()) != config:
        raise RuntimeError("Existing Berlin YAML differs from the original Gym map")
    staged = Path("generated").resolve()
    staged.mkdir(exist_ok=True)
    shutil.copyfile(gym / "berlin.yaml", staged / "berlin.yaml")
    with Image.open(gym / "berlin.png") as src:
        raster = src.convert("L")
        raster.save(staged / "berlin.png")
    existing = target / "berlin.png"
    if existing.is_file():
        with Image.open(existing) as src:
            if src.size != raster.size or src.convert("L").tobytes() != raster.tobytes():
                raise RuntimeError("Existing Berlin raster differs from the original Gym map")
    if "global_waypoints.json" in missing:
        count, length, clearance = generate_waypoints(
            staged / "berlin.png", config, staged / "global_waypoints.json"
        )
        record(f"Generated shakedown centerline: {count} points, {length:.2f} m, minimum wall clearance {clearance:.2f} m")
    (staged / "speed_scaling.yaml").write_text("speed_scaler:\n  ros__parameters:\n    global_limit: 1.0\n")
    return staged

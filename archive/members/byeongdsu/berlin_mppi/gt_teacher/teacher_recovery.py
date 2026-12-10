"""Forward-only, clearance-checked search for a GT teacher corridor."""
import numpy as np


def search_corridor(state, steering, points, arc, position, clearance, length=4.2):
    """Return a PP-checkable corridor, or None when this search finds no route."""
    step = .20
    segments = int(np.ceil(length / step))
    stations = (position + np.arange(segments + 1) * step) % arc[-1]
    track = np.column_stack([np.interp(stations, arc, points[:, axis]) for axis in range(2)])
    heading = np.interp(stations, arc, np.unwrap(points[:, 2]))
    commands = np.linspace(-.4189, .4189, 9)
    paths = np.array([[[*state[:3], steering, float(clearance(*state[:3]))]]])
    costs = np.zeros(1)
    for level in range(segments):
        parents = np.repeat(paths[:, -1], len(commands), axis=0)
        x, y, yaw, old, _ = parents.T
        steer = np.clip(np.tile(commands, len(paths)), old - .20, old + .20)
        minimum = np.full(len(parents), np.inf)
        for _ in range(4):
            x = x + .05 * np.cos(yaw)
            y = y + .05 * np.sin(yaw)
            yaw = yaw + .05 * np.tan(steer) / .3302
            minimum = np.minimum(minimum, clearance(x, y, yaw))
        angle = (yaw - heading[level + 1] + np.pi) % (2 * np.pi) - np.pi
        cross = np.linalg.norm(np.column_stack((x, y)) - track[level + 1], axis=1)
        score = (np.repeat(costs, len(commands)) + .14 * cross**2 + .05 * angle**2
                 + .045 * (steer - old)**2 + 9. * np.maximum(.34 - minimum, 0.)**2)
        feasible = np.flatnonzero((minimum >= .215) & (np.abs(angle) < 1.15) & (cross < 2.))
        if not len(feasible):
            return None
        chosen, bins = [], set()
        for idx in feasible[np.argsort(score[feasible])]:
            key = tuple(np.rint([x[idx] / .13, y[idx] / .13, yaw[idx] / .12, steer[idx] / .20]))
            if key in bins:
                continue
            bins.add(key)
            chosen.append(idx)
            if len(chosen) == 72:
                break
        data = np.column_stack((x, y, yaw, steer, minimum))[chosen]
        paths = np.concatenate((paths[np.asarray(chosen) // len(commands)], data[:, None]), axis=1)
        costs = score[chosen]
    for index in np.argsort(costs):
        x, y, yaw, steer, margin = paths[index].T
        if np.hypot(x[-1] - track[-1, 0], y[-1] - track[-1, 1]) > .9:
            continue
        distance = np.arange(len(x)) * step
        return distance, margin, x, y, yaw, steer
    return None

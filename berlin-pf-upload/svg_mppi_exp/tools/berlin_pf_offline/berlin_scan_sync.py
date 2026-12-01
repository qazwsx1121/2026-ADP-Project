"""Apply scan-time scheduling to the provided PF in offline replay only."""
from bisect import bisect_left
import math

import numpy as np


def stamp_ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def install(cls):
    lidar_original = cls.lidarCB
    reset_original = cls.clicked_pose

    def state(node):
        if not hasattr(node, "_scan_sync"):
            node._scan_sync = {"times": [], "odom": [], "scans": {}, "anchor": None,
                               "used_stamp": -1, "scan_sequence": 0}
        return node._scan_sync

    def receive_scan(node, msg):
        data = state(node)
        stamp = stamp_ns(msg.header.stamp)
        data["scan_sequence"] += 1
        if stamp > data["used_stamp"]:
            import time
            data["scans"][stamp] = (msg, data["scan_sequence"], time.monotonic_ns())
            if len(data["scans"]) > 256:
                del data["scans"][min(data["scans"])]

    def receive_odom(node, msg):
        data = state(node)
        stamp = stamp_ns(msg.header.stamp)
        times, odom = data["times"], data["odom"]
        if times and stamp <= times[-1]:
            return
        pose = msg.pose.pose
        q = pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        times.append(stamp)
        odom.append(np.array((pose.position.x, pose.position.y, yaw, msg.twist.twist.linear.x)))
        if len(times) > 256:
            del times[0]
            del odom[0]

        scans = data["scans"]
        ready = [t for t in scans if t <= stamp]
        if len(times) < 2 or not ready:
            return
        # Keep the supplied PF's one-update-per-EKF-callback compute budget.
        selected = max(ready)
        scan, sequence, arrival = scans[selected]
        for t in ready:
            del scans[t]
        if selected < times[0] or selected <= data["used_stamp"]:
            return
        i = bisect_left(times, selected)
        if times[i] == selected:
            at_scan = odom[i]
        else:
            a, b = odom[i - 1], odom[i]
            fraction = (selected - times[i - 1]) / (times[i] - times[i - 1])
            difference = b - a
            difference[2] = wrap(difference[2])
            at_scan = a + fraction * difference

        before = data["anchor"]
        action = np.zeros(3)
        if before is not None:
            x, y, angle = at_scan[:3] - before[:3]
            c, s = math.cos(before[2]), math.sin(before[2])
            action[:] = (c*x + s*y, -s*x + c*y, wrap(angle))

        node._pf_replay_selected_scan = (selected, sequence, arrival, stamp)
        lidar_original(node, scan)
        node.odometry_data = action
        node.current_speed = float(at_scan[3])
        node.last_stamp = scan.header.stamp
        node.odom_initialized = True
        iteration = node.iters
        node.update()
        if node.iters != iteration:
            data["anchor"] = at_scan
            data["used_stamp"] = selected

    def reset(node, msg):
        result = reset_original(node, msg)
        data = state(node)
        data["anchor"] = None
        data["scans"].clear()
        return result

    cls.lidarCB = receive_scan
    cls.odomCB = receive_odom
    cls.clicked_pose = reset

"""Opt-in PF instrumentation installed only by the Berlin offline runner."""
import atexit
import csv
import os
from pathlib import Path
import sys
import time

if os.path.basename(sys.argv[0]) == "particle_filter" and "BERLIN_PF_AB_MODE" in os.environ:
    import numpy as np
    from particle_filter.particle_filter import ParticleFiler as PF

    from berlin_scan_sync import install, stamp_ns

    mode = os.environ["BERLIN_PF_AB_MODE"]
    if mode == "synced":
        install(PF)
    if "BERLIN_PF_AB_SEED" in os.environ:
        np.random.seed(int(os.environ["BERLIN_PF_AB_SEED"]))

    output = (Path(os.environ["BERLIN_PF_AB_DIR"]) / "updates.csv").open("w", newline="")
    atexit.register(output.close)
    writer = csv.writer(output)
    writer.writerow(("stamp_ns", "scan_ns", "scan_seq", "trigger_ekf_ns", "x", "y",
                     "yaw", "pred_yaw", "dx", "dy", "dyaw", "wall_ns", "scan_callback_age_ms"))
    lidar, odom, motion, publish = PF.lidarCB, PF.odomCB, PF.motion_model, PF.publish_tf

    def read_scan(self, msg):
        self._probe_scan = (stamp_ns(msg.header.stamp), getattr(self, "_probe_seq", 0) + 1,
                            time.monotonic_ns())
        self._probe_seq = self._probe_scan[1]
        return lidar(self, msg)

    def read_odom(self, msg):
        self._probe_odom = stamp_ns(msg.header.stamp)
        return odom(self, msg)

    def predict(self, particles, action):
        result = motion(self, particles, action)
        self._probe_action = tuple(action)
        self._probe_pred = float(particles[:, 2].mean())
        return result

    def report(self, pose, stamp=None):
        result = publish(self, pose, stamp)
        if stamp is not None and hasattr(self, "_probe_action"):
            if mode == "synced":
                scan, sequence, arrival, trigger = self._pf_replay_selected_scan
            else:
                scan, sequence, arrival = self._probe_scan
                trigger = self._probe_odom
            now = time.monotonic_ns()
            writer.writerow((stamp_ns(stamp), scan, sequence, trigger, *pose[:3],
                             self._probe_pred, *self._probe_action, now, (now-arrival)/1e6))
            if self.iters % 50 == 0:
                output.flush()
        return result

    PF.lidarCB, PF.odomCB, PF.motion_model, PF.publish_tf = read_scan, read_odom, predict, report

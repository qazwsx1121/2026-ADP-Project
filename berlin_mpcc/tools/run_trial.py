import json
import pathlib
import math
import signal
import subprocess
import sys
import time

count = int(sys.argv[1])
lap_limit = int(sys.argv[4]) if len(sys.argv) > 4 else 1
root = pathlib.Path(sys.argv[2])
root.mkdir()
def stop(p):
    if p is not None and p.poll() is None:
        p.send_signal(signal.SIGINT)
        try:
            p.wait(timeout=8)
        except subprocess.TimeoutExpired:
            p.terminate()
            p.wait(timeout=6)

import os
start_args = ['--sim-config', os.environ['START_CFG']] if os.environ.get('START_CFG') else []
subprocess.run(['ros2', 'run', 'stack_master', 'berlin_start',
                'stack_master/maps/berlin/global_waypoints.json'] + start_args, check=True)
with (root/'manager.log').open('w') as manager_out, (root/'drive.log').open('w') as drive_out:
    manager = subprocess.Popen(['ros2', 'launch', 'race_manager', 'race_manager_launch.xml',
                                'map_name:=berlin', f'seed:={sys.argv[5]}', f'num_obstacles:={count}',
                                'plot:=false', f'log_dir:={root}'], stdout=manager_out, stderr=subprocess.STDOUT)
    drive = None
    try:
        for _ in range(150):
            if 'lap 0 [' in (root/'manager.log').read_text():
                break
            if manager.poll() is not None:
                raise RuntimeError('Race Manager exited before placement')
            time.sleep(.1)
        else:
            raise RuntimeError('Race Manager placement did not finish')
        drive = subprocess.Popen(['python3', '-u', sys.argv[6],
                                  '--solver', sys.argv[7], '--drive', '--speed', sys.argv[3] if len(sys.argv) > 3 else '1.0'], stdout=drive_out, stderr=subprocess.STDOUT)
        path = next(root.glob('race_result*.json'))
        deadline = time.monotonic()+180
        stationary_since = None
        while time.monotonic() < deadline:
            with (root/'drive.log').open('rb') as log:
                log.seek(max(0, (root/'drive.log').stat().st_size - 4096))
                plans = [line.split() for line in log.read().decode(errors='replace').splitlines()
                         if line.startswith('PLAN ') and len(line.split()) == 10]
            if plans:
                position = tuple(map(float, plans[-1][2:4]))
                if stationary_since is None or math.dist(position, stationary_position) >= .10:
                    stationary_since = time.monotonic()
                    stationary_position = position
                elif time.monotonic() - stationary_since > 5:
                    print('Stopped after 5 seconds without 0.10 m of displacement', flush=True)
                    break
            try:
                summary = json.loads(path.read_text())
            except json.JSONDecodeError:
                time.sleep(.25)
                continue
            if summary['laps_completed'] >= lap_limit or summary['collisions']['total'] or drive.poll() is not None:
                break
            time.sleep(.25)
        if drive.poll() not in (None, 0):
            raise RuntimeError(f'driver exited with status {drive.returncode}')
    finally:
        stop(drive)
        stop(manager)
print(path.read_text(),flush=True)

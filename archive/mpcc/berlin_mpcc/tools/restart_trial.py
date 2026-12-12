"""Test harness (not part of the driving stack): one evaluation-style run with the
operator's restart rule emulated. After every collision the car is put back
RESTART_BACK m behind it on the raceline with /initialpose, as an operator would
with RViz 2D Pose Estimate. Uses GT pose only to play the operator.
Usage: restart_trial.py OUTDIR OBSTACLES SEED [SECONDS]"""
import json, math, os, pathlib, signal, subprocess, sys, time
import numpy as np, rclpy, yaml
from geometry_msgs.msg import PoseWithCovarianceStamped, PoseStamped
from std_msgs.msg import String

RS = pathlib.Path('/home/misys/forza_ws/race_stack')
RESTART_BACK = 4.0
out, count, seed = pathlib.Path(sys.argv[1]), int(sys.argv[2]), int(sys.argv[3])
seconds = float(sys.argv[4]) if len(sys.argv) > 4 else 200.0
out.mkdir(parents=True, exist_ok=True)
wp = json.load(open(RS / 'stack_master/maps/berlin/global_waypoints.json'))['global_traj_wpnts_iqp']['wpnts']
X = np.array([[p['x_m'], p['y_m'], p['psi_rad'], p['s_m']] for p in wp])
L = X[-1, 3]
sp = yaml.safe_load(open(RS / 'stack_master/config/SIM/sim.yaml'))['bridge']['ros__parameters']

rclpy.init()
node = rclpy.create_node('restart_operator')
pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
state = {'pose': None, 'collisions': []}
node.create_subscription(PoseStamped, '/car_state/pose', lambda m: None, 1)
from nav_msgs.msg import Odometry
node.create_subscription(Odometry, '/car_state/odom_GT', lambda m: state.__setitem__('pose', (m.pose.pose.position.x, m.pose.pose.position.y)), 10)
state['prev'] = 'none'
def on_collision(m):
    if m.data in ('obstacle', 'wall') and state['prev'] == 'none':
        state['collisions'].append((time.monotonic(), m.data))
    state['prev'] = m.data
node.create_subscription(String, '/sim/collision', on_collision, 10)

def put(x, y, yaw):
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = 'map'
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.pose.pose.position.x, msg.pose.pose.position.y = float(x), float(y)
    msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    for _ in range(3):
        pub.publish(msg); rclpy.spin_once(node, timeout_sec=0.05)

def spin(t):
    end = time.monotonic() + t
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)

spin(1.0)
put(sp['sx'], sp['sy'], sp['stheta'])          # start pose (same for simulator and PF)
spin(1.0)
mlog, dlog = open(out / 'manager.log', 'w'), open(out / 'drive.log', 'w')
manager = subprocess.Popen(['ros2', 'launch', 'race_manager', 'race_manager_launch.xml', 'map_name:=berlin',
                            f'seed:={seed}', f'num_obstacles:={count}', 'plot:=false', f'log_dir:={out}'],
                           stdout=mlog, stderr=subprocess.STDOUT, start_new_session=True, cwd=RS)
for _ in range(150):
    if 'lap 0 [' in (out / 'manager.log').read_text():
        break
    spin(0.1)
drive = subprocess.Popen(['python3', '-u', str(RS / 'planner/local_planners/berlin_mpcc/mpcc_node.py'), '--drive', '--speed', '8'],
                         stdout=dlog, stderr=subprocess.STDOUT, start_new_session=True, cwd=RS)
handled = 0
end = time.monotonic() + seconds
restarts = []
while time.monotonic() < end and drive.poll() is None:
    spin(0.1)
    if len(state['collisions']) > handled and time.monotonic() - state['collisions'][handled][0] > 1.5:
        handled = len(state['collisions'])
        x, y = state['pose']
        i = int(np.argmin(np.hypot(X[:, 0] - x, X[:, 1] - y)))
        s_back = (X[i, 3] - RESTART_BACK) % L
        j = int(np.argmin(np.abs(X[:, 3] - s_back)))
        put(X[j, 0], X[j, 1], X[j, 2])
        restarts.append((round(time.monotonic() - end + seconds, 1), round(X[i, 3], 2), round(X[j, 3], 2)))
for p in (drive, manager):
    try:
        os.killpg(p.pid, signal.SIGINT); p.wait(timeout=10)
    except Exception:
        os.killpg(p.pid, signal.SIGKILL)
print('restarts (t, s_collision, s_put)', restarts)
for f in sorted(out.glob('race_result*.json')):
    d = json.load(open(f))
    print(json.dumps({k: d[k] for k in d if k in ('laps_completed', 'best_lap', 'sessions', 'collisions', 'teleports')})[:1500])

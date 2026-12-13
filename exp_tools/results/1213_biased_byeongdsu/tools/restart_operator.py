"""시험 도구 (주행 코드 아님): 평가 때 사람이 하는 재출발을 흉내낸다.
충돌(/sim/collision) 후 충돌 지점 s - BACK m 로 레이스라인 위에 /initialpose 를 찍는다 (RViz 2D Pose Estimate 와 같음).
GT 는 이 '사람 역할'에만 쓴다. 주행 노드는 쓰지 않는다.
사용: python3 restart_operator.py [BACK=4.0] [STALL_S=0] (STALL_S>0: 충돌 없이 그 시간[s] 멈춰 있으면 같은 방식으로 옮김)"""
import json, math, sys, time, pathlib
import numpy as np, rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String

BACK = float(sys.argv[1]) if len(sys.argv) > 1 else 4.0
STALL_S = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0
WP = '/home/misys/forza_ws/race_stack/stack_master/maps/berlin/global_waypoints.json'
wp = json.load(open(WP))['global_traj_wpnts_iqp']['wpnts']
X = np.array([[p['x_m'], p['y_m'], p['psi_rad'], p['s_m']] for p in wp])
L = X[-1, 3]

rclpy.init()
node = rclpy.create_node('restart_operator')
pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
st = {'xy': None, 'v': 0.0, 'prev': 'none', 'hit_t': None, 'still_t': None, 'n_col': 0, 'n_stall': 0, 'last_move': 0.0}

def on_odom(m):
    st['xy'] = (m.pose.pose.position.x, m.pose.pose.position.y)
    st['v'] = math.hypot(m.twist.twist.linear.x, m.twist.twist.linear.y)
def on_col(m):
    if m.data in ('obstacle', 'wall') and st['prev'] == 'none':
        st['hit_t'] = time.monotonic(); st['n_col'] += 1
    st['prev'] = m.data
node.create_subscription(Odometry, '/car_state/odom_GT', on_odom, 10)
node.create_subscription(String, '/sim/collision', on_col, 10)

def s_of(xy):
    d = np.hypot(X[:, 0] - xy[0], X[:, 1] - xy[1]); return X[int(np.argmin(d)), 3]
def put_back(s_ref):
    s = (s_ref - BACK) % L
    i = int(np.argmin(np.abs(X[:, 3] - s)))
    x, y, yaw = X[i, 0], X[i, 1], X[i, 2]
    for _ in range(3):
        msg = PoseWithCovarianceStamped(); msg.header.frame_id = 'map'
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(x), float(y)
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.25; msg.pose.covariance[35] = 0.07
        pub.publish(msg); rclpy.spin_once(node, timeout_sec=0.1)
    st['last_move'] = time.monotonic()
    print(f'[operator] move to s={s:.1f} (ref {s_ref:.1f}) x={x:.2f} y={y:.2f}', flush=True)

t0 = time.monotonic()
while rclpy.ok():
    rclpy.spin_once(node, timeout_sec=0.05)
    now = time.monotonic()
    if st['xy'] is None: continue
    if st['hit_t'] is not None and now - st['hit_t'] > 1.5:   # 충돌 후 1.5 s 뒤 사람이 옮김
        put_back(s_of(st['xy'])); st['hit_t'] = None; st['still_t'] = None; continue
    if STALL_S > 0 and now - t0 > 15 and now - st['last_move'] > 8:
        if st['v'] < 0.1:
            st['still_t'] = st['still_t'] or now
            if now - st['still_t'] > STALL_S:
                st['n_stall'] += 1; put_back(s_of(st['xy'])); st['still_t'] = None
        else:
            st['still_t'] = None
print(f"[operator] done collisions={st['n_col']} stall_moves={st['n_stall']}", flush=True)

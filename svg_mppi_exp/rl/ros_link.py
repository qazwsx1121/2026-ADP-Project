#!/usr/bin/env python3
"""[1208_v2] 학습 actor 와 시뮬레이션 인스턴스 사이의 ROS 연결 (한 프로세스 = 한 ROS_DOMAIN_ID).

받는 것: /mppi/rl_obs (노드가 만든 관측), /car_state/odom (PF 추정 위치: 리셋 확인용), /sim/collision (학습 보상·종료 전용)
내는 것: /mppi/rl_action, /mppi/rl_reset (1 정지+초기화 / 0 해제), /initialpose (에피소드 시작 자세: 시뮬레이터 차량 + PF)
/car_state/odom_GT 는 구독하지 않는다.
"""
import math
import os
import sys
import threading
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "svg_mppi", "scripts"))
from rl_policy import parse  # noqa: E402


class RosLink:
    def __init__(self, domain, name="rl_actor"):
        os.environ["ROS_DOMAIN_ID"] = str(domain)
        import rclpy
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from nav_msgs.msg import Odometry
        from std_msgs.msg import Float32MultiArray, Int32, String

        self.rclpy = rclpy
        self.ctx = rclpy.Context()
        rclpy.init(context=self.ctx, domain_id=domain)
        self.node = rclpy.create_node(name, context=self.ctx)
        self._M = dict(PoseWithCovarianceStamped=PoseWithCovarianceStamped, Float32MultiArray=Float32MultiArray, Int32=Int32)
        self.cv = threading.Condition()
        self.obs = None          # latest parsed rl_obs
        self.obs_n = 0
        self.pose = None         # (x, y, yaw) PF estimate
        self.coll = None         # first collision kind since clear_collision()
        self.pub_act = self.node.create_publisher(Float32MultiArray, "/mppi/rl_action", 10)
        self.pub_reset = self.node.create_publisher(Int32, "/mppi/rl_reset", 10)
        self.pub_init = self.node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self.node.create_subscription(Float32MultiArray, "/mppi/rl_obs", self._on_obs, 10)
        self.node.create_subscription(Odometry, "/car_state/odom", self._on_odom, 10)
        self.node.create_subscription(String, "/sim/collision", self._on_coll, 50)
        from rclpy.executors import SingleThreadedExecutor
        self.ex = SingleThreadedExecutor(context=self.ctx)
        self.ex.add_node(self.node)
        self._run = True
        self.th = threading.Thread(target=self._spin, daemon=True)
        self.th.start()

    def _spin(self):
        while self._run and self.ctx.ok():
            self.ex.spin_once(timeout_sec=0.05)

    def _on_obs(self, m):
        try:
            o = parse(m.data)
        except ValueError:
            return
        o["t_recv"] = time.monotonic()
        with self.cv:
            self.obs = o
            self.obs_n += 1
            self.cv.notify_all()

    def _on_odom(self, m):
        q = m.pose.pose.orientation
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y,
                     math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)))

    def _on_coll(self, m):
        if m.data and m.data != "none" and self.coll is None:
            self.coll = m.data

    # ---------- api ----------
    def clear_collision(self):
        self.coll = None

    def wait_obs(self, pred, timeout):
        """Block until the latest obs satisfies pred(obs); returns it or None."""
        t_end = time.monotonic() + timeout
        with self.cv:
            while True:
                if self.obs is not None and pred(self.obs):
                    return self.obs
                rem = t_end - time.monotonic()
                if rem <= 0:
                    return None
                self.cv.wait(rem)

    def send_action(self, seq, a):
        m = self._M["Float32MultiArray"]()
        m.data = [float(seq)] + [float(x) for x in a]
        self.pub_act.publish(m)

    def hold(self, on):
        m = self._M["Int32"]()
        m.data = 1 if on else 0
        self.pub_reset.publish(m)

    def teleport(self, x, y, yaw):
        m = self._M["PoseWithCovarianceStamped"]()
        m.header.frame_id = "map"
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = x, y
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        m.pose.covariance[0] = m.pose.covariance[7] = 0.01  # same as tools/init_pf_pose.py
        m.pose.covariance[35] = 0.005
        self.pub_init.publish(m)

    def close(self):
        self._run = False
        self.th.join(timeout=1)
        self.node.destroy_node()
        self.rclpy.try_shutdown(context=self.ctx)

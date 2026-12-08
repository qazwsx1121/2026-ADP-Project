#!/usr/bin/env python3
"""[1208_v2] 평가용 RL 정책 노드: /mppi/rl_obs -> 고정 정책(가중치 변경·온라인 학습 없음) -> /mppi/rl_action.

/drive 는 내지 않는다 (발행 주체는 svg_mppi_node 하나). 이 노드가 죽거나 늦으면 svg_mppi_node 가
rl.action_timeout 뒤 설정 파일 값으로 돌아간다 (같은 규칙, 모든 run 동일).
입력은 노드가 만든 센서·지도 기반 특징뿐이다 (GT, 절대 좌표, 트랙 구간 번호, seed 없음).

  ros2 run svg_mppi rl_agent_node.py --ros-args -p mode:=sac -p policy:=<actor.npz>
  mode: sac (정책 파일, 결정적 출력) | rule (규칙 기반 비교군) | const (-p const:=[a0, ...])
"""
import os
import sys

import numpy as np
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from rl_policy import FLAG_INVALID, NumpyActor, parse, rule_action  # noqa: E402


class RlAgent(Node):
    def __init__(self):
        super().__init__("rl_agent")
        self.mode = self.declare_parameter("mode", "sac").value
        policy = self.declare_parameter("policy", "").value
        self.const = np.asarray(self.declare_parameter("const", [0.0]).value, dtype=np.float64)
        self.speed_lo = self.declare_parameter("speed_min", 0.70).value
        self.speed_hi = self.declare_parameter("speed_max", 1.05).value
        # ablation: action dims replaced by the value that maps to the config default (0 speed, 1 radius, 2 collision)
        # ranges must match the rl: block of the params file (defaults = configs/rl/rl_base*.yaml)
        lo = [self.speed_lo, self.declare_parameter("radius_min", 0.15).value, self.declare_parameter("cw_min", 0.5).value]
        hi = [self.speed_hi, self.declare_parameter("radius_max", 0.25).value, self.declare_parameter("cw_max", 3.0).value]
        dflt = [1.0, self.declare_parameter("radius_default", 0.15).value, 1.0]
        # dynamic typing: the launch file turns rl_fix:=1 into an integer, rl_fix:="1,2" into a string
        fix = str(self.declare_parameter("fix", "none", ParameterDescriptor(dynamic_typing=True)).value)
        self.fix = {int(k): 2.0 * (dflt[int(k)] - lo[int(k)]) / (hi[int(k)] - lo[int(k)]) - 1.0
                    for k in fix.replace(",", " ").split() if k != "none"}
        self.actor = None
        if self.mode == "sac":
            if not policy or not os.path.exists(policy):
                raise SystemExit(f"rl_agent: policy file not found: {policy!r}")
            self.actor = NumpyActor(policy)
        self.pub = self.create_publisher(Float32MultiArray, "/mppi/rl_action", 10)
        self.create_subscription(Float32MultiArray, "/mppi/rl_obs", self.on_obs, 10)
        self.n, self.acc = 0, None
        self.get_logger().info(f"rl_agent ready: mode={self.mode} policy={policy} "
                               f"act_dim={self.actor.act_dim if self.actor else len(self.const)} fixed dims {self.fix}")

    def on_obs(self, msg):
        try:
            o = parse(msg.data)
            if o["flags"] & FLAG_INVALID:
                return
            if self.mode == "sac":
                a = self.actor.act(o["feat"], deterministic=True)
            elif self.mode == "rule":
                a = rule_action(o["feat"], self.speed_lo, self.speed_hi)
            else:
                a = self.const
            a = np.clip(np.nan_to_num(a, nan=0.0), -1.0, 1.0)
            for k, v in self.fix.items():
                if k < len(a):
                    a[k] = v
        except Exception as e:  # noqa: BLE001  -> no action published -> controller falls back after the timeout
            self.get_logger().error(f"rl_agent: inference failed: {e}", throttle_duration_sec=2.0)
            return
        out = Float32MultiArray()
        out.data = [float(o["seq"])] + [float(x) for x in a]
        self.pub.publish(out)
        self.n += 1
        self.acc = a if self.acc is None else self.acc + a
        if self.n % 300 == 0:
            self.get_logger().info(f"rl_agent: {self.n} actions, mean action {np.round(self.acc / self.n, 3).tolist()}")


def main():
    rclpy.init()
    node = RlAgent()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()

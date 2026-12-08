#!/usr/bin/env python3
"""[1208_v2] 실시간 시뮬레이터 위의 에피소드 환경 (gymnasium 과 같은 reset/step 규약).

reset(): 차를 세우고(/mppi/rl_reset 1: 정지 + solver warm start·조향·guide 상태 초기화) /initialpose 로 출발 자세에 놓는다.
         (/initialpose = gym_bridge 차량 상태 리셋 + PF 재초기화, 공식 인터페이스). PF 추정이 출발 자세에 모인 것을 확인한 뒤
         정지 상태의 관측을 돌려준다. 정지는 첫 step() 에서 풀린다 (정책 갱신 중에는 차가 서 있음).
step(a): 직전 관측 seq 로 action 을 보내고, 다음 관측(0.1 s 뒤)을 기다린다. 노드가 그 action 을 적용했는지(applied seq)를
         info 로 돌려준다.

보상 (스텝 0.1 s, 단위는 각 항목 옆):
  + 1.0 x 진행 거리 ds [m]  (PF 추정 위치의 레이스라인 진행, [-0.5, 1.5] m 로 자름, PF 위치 튐이 있던 스텝은 0)
  - 100 충돌 (/sim/collision, 학습 전용) -> terminated
  - 20  5 s 동안 진행 0.5 m 미만 -> terminated (정지·전후 반복 해킹 방지)
  - 0.02 x 조향 방향 전환 수,  - 0.05 x |a - a_prev|^2,  - 0.5 x 제어 주기 초과 수
  laps 바퀴 또는 max_steps 에서 truncated (bootstrap 유지)
"""
import json
import math
import os
import time
from collections import deque

import numpy as np

from rl_policy import FLAG_HOLD, FLAG_INVALID  # noqa: F401  (sys.path set by ros_link)
from sim_instance import START, WPNTS


def track_length():
    w = json.load(open(WPNTS))["global_traj_wpnts_iqp"]["wpnts"]
    return w[-1]["s_m"] + math.hypot(w[0]["x_m"] - w[-1]["x_m"], w[0]["y_m"] - w[-1]["y_m"])


class RewardCfg:
    progress = 1.0
    collision = -100.0
    stuck = -20.0
    stuck_window = 50      # steps (5 s)
    stuck_min = 0.5        # m
    flip = -0.02
    dact = -0.05
    overrun = -0.5
    ds_lo, ds_hi = -0.5, 1.5


class EpisodeEnv:
    def __init__(self, link, laps=3, max_steps=600, start=START, step_timeout=0.6, reward=RewardCfg):
        self.link, self.laps, self.max_steps, self.start = link, laps, max_steps, start
        self.step_timeout, self.R = step_timeout, reward
        self.L = track_length()
        self.o = None

    # ---------- reset ----------
    def reset(self, timeout=20.0):
        lk = self.link
        t0 = time.monotonic()
        rc0 = lk.obs["reset_count"] if lk.obs else -1
        o = None
        while o is None and time.monotonic() - t0 < timeout:
            lk.hold(True)
            o = lk.wait_obs(lambda o: (o["flags"] & FLAG_HOLD) and o["reset_count"] > rc0, 1.0)
        if o is None:
            raise RuntimeError("controller did not acknowledge the reset")
        t_ack = time.monotonic()
        x0, y0, yaw0 = self.start
        ok = False
        for _ in range(5):
            lk.teleport(x0, y0, yaw0)
            t1 = time.monotonic()
            while time.monotonic() - t1 < 3.0:
                p = lk.pose
                if p and math.hypot(p[0] - x0, p[1] - y0) < 0.3 and abs(math.atan2(math.sin(p[2] - yaw0), math.cos(p[2] - yaw0))) < 0.3:
                    ok = True
                    break
                time.sleep(0.05)
            if ok:
                break
        if not ok:
            raise RuntimeError("PF did not converge to the start pose")
        t_pf = time.monotonic()
        time.sleep(0.3)  # gym collision flag is cleared by env.reset; let the guide see the new surroundings
        lk.clear_collision()
        o = lk.wait_obs(lambda o: (o["flags"] & FLAG_HOLD) and not (o["flags"] & FLAG_INVALID) and o["t_recv"] > t_pf + 0.3, 5.0)
        if o is None:
            raise RuntimeError("no valid observation after reset")
        self.o, self.prev_a, self.steps, self.progress = o, None, 0, 0.0
        self.hist = deque(maxlen=self.R.stuck_window)
        self.released = False
        self.reset_s = dict(ack=t_ack - t0, pf=t_pf - t_ack, total=time.monotonic() - t0)
        return o["feat"].copy()

    # ---------- step ----------
    def step(self, a):
        lk, R = self.link, self.R
        a = np.clip(np.asarray(a, dtype=np.float64), -1.0, 1.0)
        seq = self.o["seq"]
        lk.send_action(seq, a)
        if not self.released:
            lk.hold(False)
            self.released = True
        o2 = lk.wait_obs(lambda o: o["seq"] > seq, self.step_timeout)
        if o2 is None:  # controller stalled: end the episode without a terminal penalty
            lk.hold(True)
            return self.o["feat"].copy(), 0.0, False, True, dict(error="obs timeout", coll=None)
        inf = o2["info"]
        ds = 0.0 if inf["pf_jumps"] > 0 else float(np.clip(inf["ds"], R.ds_lo, R.ds_hi))
        r = R.progress * ds + R.flip * inf["flips"] + R.overrun * inf["overruns"]
        if self.prev_a is not None:
            r += R.dact * float(np.sum((a - self.prev_a) ** 2))
        self.prev_a = a
        self.progress += ds
        self.hist.append(ds)
        self.steps += 1
        terminated, why = False, ""
        if lk.coll is not None:
            terminated, why = True, lk.coll
            r += R.collision
        elif len(self.hist) == self.hist.maxlen and sum(self.hist) < R.stuck_min:
            terminated, why = True, "stuck"
            r += R.stuck
        truncated = not terminated and (self.progress >= self.laps * self.L or self.steps >= self.max_steps)
        if terminated or truncated:
            lk.hold(True)
        info = dict(inf, coll=lk.coll, why=why, applied_ok=o2["applied"] == seq, dseq=o2["seq"] - seq,
                    lag=o2["t_recv"] - self.o["t_recv"], progress=self.progress, laps=self.progress / self.L)
        self.o = o2
        return o2["feat"].copy(), r, terminated, truncated, info

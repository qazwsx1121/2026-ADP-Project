#!/usr/bin/env python3
"""[1208_v2] RL Adaptive SVG-MPPI: /mppi/rl_obs 메시지 구조와 numpy 정책 추론 (학습·평가 공용, torch 불필요).

/mppi/rl_obs (std_msgs/Float32MultiArray, svg_mppi_node 가 10 Hz 로 발행) 구조:
  [0] obs seq  [1] 노드가 적용 중인 action seq  [2] 시간 [s]  [3] flags (1 hold, 2 fallback, 4 rl.enable, 8 feature invalid)
  [4] reset count
  [5:20]  정책 입력 15개 (FEAT_KEYS, 노드에서 정규화됨)
  [20:32] info 12개 (INFO_KEYS, 보상·기록 전용, 정책 입력 아님)
/mppi/rl_action: [obs seq, a0, a1, a2] (a in [-1, 1]; 0 속도 배율, 1 회피 여유 반경, 2 충돌 비용 배율. 없는 차원은 설정값)
"""
import numpy as np

HDR = 5
FEAT_KEYS = ["v", "yaw_rate", "d", "heading", "kappa_now", "kappa_ahead", "obs_dist", "lat_clear", "wall_clear", "guide_off",
             "coll_rate", "flips_1s", "speed_mult_n", "radius_n", "cw_n"]
INFO_KEYS = ["ds", "s", "calc_max", "overruns", "flips", "pf_jumps", "speed_cmd", "steer_cmd", "speed_mult", "radius", "cw", "n_obs"]
FEAT = slice(HDR, HDR + len(FEAT_KEYS))
INFO = slice(HDR + len(FEAT_KEYS), HDR + len(FEAT_KEYS) + len(INFO_KEYS))
OBS_LEN = HDR + len(FEAT_KEYS) + len(INFO_KEYS)
FLAG_HOLD, FLAG_FALLBACK, FLAG_RL, FLAG_INVALID = 1, 2, 4, 8
FEAT_CLIP = 5.0  # features are already normalized to ~[-1, 1]; clip outliers


def parse(data):
    """-> dict(seq, applied, t, flags, reset_count, feat (np.float32[15]), info (dict))"""
    a = np.asarray(data, dtype=np.float32)
    if a.shape[0] < OBS_LEN:
        raise ValueError(f"rl_obs length {a.shape[0]} < {OBS_LEN}")
    feat = np.clip(np.nan_to_num(a[FEAT], nan=0.0, posinf=0.0, neginf=0.0), -FEAT_CLIP, FEAT_CLIP)
    return dict(seq=int(a[0]), applied=int(a[1]), t=float(a[2]), flags=int(a[3]), reset_count=int(a[4]), feat=feat,
                info=dict(zip(INFO_KEYS, (float(x) for x in a[INFO]))))


class NumpyActor:
    """SB3 SAC actor (MlpPolicy, ReLU) in numpy: latent = relu(W1 relu(W0 x + b0) + b1); mu, log_std heads; a = tanh(.)."""

    def __init__(self, path):
        z = np.load(path)
        self.layers = []
        i = 0
        while f"W{i}" in z:
            self.layers.append((z[f"W{i}"].astype(np.float64), z[f"b{i}"].astype(np.float64)))
            i += 1
        self.Wmu, self.bmu = z["Wmu"].astype(np.float64), z["bmu"].astype(np.float64)
        self.Wls, self.bls = z["Wls"].astype(np.float64), z["bls"].astype(np.float64)
        self.obs_idx = z["obs_idx"].astype(int) if "obs_idx" in z else np.arange(len(FEAT_KEYS))
        self.act_dim = int(self.bmu.shape[0])

    def _latent(self, feat):
        x = np.asarray(feat, dtype=np.float64)[self.obs_idx]
        for W, b in self.layers:
            x = np.maximum(W @ x + b, 0.0)
        return x

    def act(self, feat, deterministic=True, rng=None):
        h = self._latent(feat)
        mu = self.Wmu @ h + self.bmu
        if deterministic:
            return np.tanh(mu)
        log_std = np.clip(self.Wls @ h + self.bls, -20.0, 2.0)
        rng = rng or np.random.default_rng()
        return np.tanh(mu + np.exp(log_std) * rng.standard_normal(mu.shape))


def export_sb3_actor(model, path, obs_idx=None):
    """SB3 SAC model -> npz for NumpyActor (run in the training environment, needs torch)."""
    actor = model.actor
    out = {}
    lin = [m for m in actor.latent_pi if m.__class__.__name__ == "Linear"]
    for i, m in enumerate(lin):
        out[f"W{i}"] = m.weight.detach().cpu().numpy()
        out[f"b{i}"] = m.bias.detach().cpu().numpy()
    out["Wmu"], out["bmu"] = actor.mu.weight.detach().cpu().numpy(), actor.mu.bias.detach().cpu().numpy()
    out["Wls"], out["bls"] = actor.log_std.weight.detach().cpu().numpy(), actor.log_std.bias.detach().cpu().numpy()
    if obs_idx is not None:
        out["obs_idx"] = np.asarray(obs_idx)
    np.savez(path, **out)


def rule_action(feat, speed_lo=0.70, speed_hi=1.05):
    """규칙 기반 비교군 C (속도 배율만): 앞 4 m 안에 장애물이 있으면 회피 경로의 가로 여유로 감속.
    여유 0.25 m 이하 -> 배율 0.80, 0.50 m 이상 -> 1.0, 사이는 선형. 장애물이 없으면 1.0. 반환 = 정규화 action[1]."""
    f = dict(zip(FEAT_KEYS, feat))
    mult = 1.0
    if f["obs_dist"] * 6.5 < 4.0:
        mult = 0.80 + 0.20 * float(np.clip((f["lat_clear"] - 0.25) / 0.25, 0.0, 1.0))
    return np.array([2.0 * (mult - speed_lo) / (speed_hi - speed_lo) - 1.0])

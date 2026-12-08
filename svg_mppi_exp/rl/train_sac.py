#!/usr/bin/env python3
"""[1208_v2] 분산 SAC 학습: actor 프로세스 N 개(각자 시뮬레이션 인스턴스 1 개, numpy 정책으로 실시간 주행)가 transition 을
보내고, learner(이 프로세스, SB3 SAC, torch CPU)가 학습해 actor 가중치를 주기적으로 내려보낸다.
정책 갱신은 주행 타이밍과 분리된다 (actor 는 추론만 한다).

  PYTHONPATH=svg_mppi_exp/pylib_rl python3 train_sac.py --name D1 --act-dim 1 --actors 2 --hours 8 \
      --params svg_mppi_exp/configs/rl/rl_base.yaml
  --bench-learner : 시뮬레이션 없이 gradient step 시간만 잰다

출력 (svg_mppi_exp/rl_runs/<name>/): episodes.csv (에피소드별 보상·진행·충돌·action 통계), learner.csv,
  actor_latest.npz / actor_<steps>.npz (평가용 numpy 정책), sac.zip + replay.pkl (이어서 학습), actor_<i>/ (인스턴스 로그)
"""
import argparse
import csv
import multiprocessing as mp
import os
import queue
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "..", "svg_mppi", "scripts"))
from rl_policy import FEAT_KEYS  # noqa: E402

OBS_DIM = len(FEAT_KEYS)
OBS_CYCLE = [1, 3, 5, 3, 0, 5, 1, 3]  # obstacle counts an actor cycles through (one evaluation policy for all counts)


def numpy_weights(model):
    a = model.actor
    lin = [m for m in a.latent_pi if m.__class__.__name__ == "Linear"]
    w = {}
    for i, m in enumerate(lin):
        w[f"W{i}"], w[f"b{i}"] = m.weight.detach().cpu().numpy().copy(), m.bias.detach().cpu().numpy().copy()
    w["Wmu"], w["bmu"] = a.mu.weight.detach().cpu().numpy().copy(), a.mu.bias.detach().cpu().numpy().copy()
    w["Wls"], w["bls"] = a.log_std.weight.detach().cpu().numpy().copy(), a.log_std.bias.detach().cpu().numpy().copy()
    return w


# ============================== actor process ==============================
def actor_main(idx, args, q_out, q_w, stop):
    import traceback
    from ros_link import RosLink
    from sim_instance import SimInstance
    from episode_env import EpisodeEnv
    from rl_policy import NumpyActor

    out = os.path.join(args.out, f"actor_{idx}")
    domain = 40 + idx
    rng = np.random.default_rng(args.seed * 1000 + idx)
    inst = SimInstance(domain, out, args.params, cpus=None, log=lambda m: q_out.put(("log", f"[a{idx}] {m}")))
    link = None
    try:
        k_cfg = 0
        n_obs = OBS_CYCLE[(idx + k_cfg) % len(OBS_CYCLE)]
        seed = args.seed + idx * 100000 + k_cfg
        inst.start_base()
        inst.init_pf()
        inst.start_race(n_obs, seed)
        inst.start_mppi(omp_passive=args.omp_passive)
        link = RosLink(domain)
        env = EpisodeEnv(link, laps=args.laps, max_steps=args.max_steps)
        q_out.put(("log", f"[a{idx}] up in {inst.timeline['mppi_ready'] - inst.timeline['t0']:.1f} s (domain {domain})"))
        actor = None
        ep = 0
        while not stop.is_set():
            try:  # newest weights only
                while True:
                    w = q_w.get_nowait()
                    np.savez(os.path.join(out, "w.npz"), **w)
                    actor = NumpyActor(os.path.join(out, "w.npz"))
            except queue.Empty:
                pass
            if ep > 0 and ep % args.switch_every == 0:  # new obstacle count / seed
                k_cfg += 1
                n_obs = OBS_CYCLE[(idx + k_cfg) % len(OBS_CYCLE)]
                seed = args.seed + idx * 100000 + k_cfg
                inst.stop("race")
                inst.start_race(n_obs, seed)
            t_r = time.monotonic()
            o = env.reset()
            reset_s = time.monotonic() - t_r
            ep_ret, acts, trans, infos = 0.0, [], [], []
            while True:
                if actor is None:
                    a = rng.uniform(-1, 1, args.act_dim)
                else:
                    a = actor.act(o, deterministic=False, rng=rng)
                o2, r, term, trunc, inf = env.step(a)
                trans.append((o, a, r, o2, term, trunc))
                ep_ret += r
                acts.append(a)
                infos.append(inf)
                o = o2
                if term or trunc:
                    break
            early = inf.get("coll") is not None and env.steps <= 10  # crash right after release: start-pose artefact
            if not early and "error" not in inf:
                q_out.put(("trans", trans))
            acts = np.array(acts)
            q_out.put(("ep", dict(actor=idx, ep=ep, obs=n_obs, seed=seed, steps=env.steps, ret=round(ep_ret, 2),
                                  laps=round(env.progress / env.L, 3), end=inf.get("why") or ("trunc" if trunc else ""),
                                  error=inf.get("error", ""), stored=int(not early and "error" not in inf),
                                  a_mean=np.round(acts.mean(0), 3).tolist(), a_std=np.round(acts.std(0), 3).tolist(),
                                  applied_ok=round(float(np.mean([i.get("applied_ok", False) for i in infos])), 3),
                                  lag_p95=round(float(np.percentile([i.get("lag", 0) for i in infos], 95)), 3),
                                  calc_max=round(max(i.get("calc_max", 0) for i in infos), 1),
                                  overruns=int(sum(i.get("overruns", 0) for i in infos)),
                                  reset_s=round(reset_s, 2), policy=int(actor is not None))))
            ep += 1
    except Exception:  # noqa: BLE001
        q_out.put(("log", f"[a{idx}] crashed:\n{traceback.format_exc()}"))
    finally:
        try:
            if link:
                link.hold(True)
                link.close()
        except Exception:  # noqa: BLE001
            pass
        inst.stop_all()
        q_out.put(("dead", idx))
        q_out.cancel_join_thread()  # never block process exit on unread queue data


# ============================== learner ==============================
def make_model(args, out):
    import gymnasium as gym
    import torch
    from stable_baselines3 import SAC
    from stable_baselines3.common.logger import configure

    torch.set_num_threads(args.torch_threads)

    class Spaces(gym.Env):
        observation_space = gym.spaces.Box(-5.0, 5.0, (OBS_DIM,), np.float32)
        action_space = gym.spaces.Box(-1.0, 1.0, (args.act_dim,), np.float32)

        def reset(self, seed=None, options=None):
            return np.zeros(OBS_DIM, np.float32), {}

        def step(self, a):
            return np.zeros(OBS_DIM, np.float32), 0.0, True, False, {}

    zip_path = os.path.join(out, "sac.zip")
    if args.resume and os.path.exists(zip_path):
        model = SAC.load(zip_path, env=Spaces(), device="cpu")
        rb = os.path.join(out, "replay.pkl")
        if os.path.exists(rb):
            model.load_replay_buffer(rb)
    else:
        model = SAC("MlpPolicy", Spaces(), learning_rate=args.lr, buffer_size=args.buffer, batch_size=args.batch, gamma=args.gamma,
                    tau=0.005, ent_coef="auto", learning_starts=0, train_freq=1, gradient_steps=1, device="cpu",
                    policy_kwargs=dict(net_arch=[64, 64]), seed=args.seed, verbose=0)
    model.set_logger(configure(os.path.join(out, "sb3_log"), ["csv"]))
    return model


def bench_learner(args):
    import tempfile
    out = tempfile.mkdtemp()
    model = make_model(args, out)
    rng = np.random.default_rng(0)
    for _ in range(5000):
        o, o2 = rng.normal(size=(1, OBS_DIM)).astype(np.float32), rng.normal(size=(1, OBS_DIM)).astype(np.float32)
        model.replay_buffer.add(o, o2, rng.uniform(-1, 1, (1, args.act_dim)).astype(np.float32), np.array([rng.normal()]),
                                np.array([False]), [{}])
    for n in (50, 500):
        t0 = time.time()
        model.train(gradient_steps=n, batch_size=args.batch)
        dt = time.time() - t0
        print(f"learner: {n} gradient steps (batch {args.batch}, 2x64, torch threads {args.torch_threads}) "
              f"-> {1e3 * dt / n:.2f} ms/step = {n / dt:.0f} steps/s", flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--name", required=True)
    ap.add_argument("--params", default=os.path.join(HERE, "..", "configs", "rl", "rl_base.yaml"))
    ap.add_argument("--act-dim", type=int, default=1)
    ap.add_argument("--actors", type=int, default=2)
    ap.add_argument("--hours", type=float, default=1.0)
    ap.add_argument("--max-transitions", type=int, default=10 ** 9)
    ap.add_argument("--laps", type=int, default=3)
    ap.add_argument("--max-steps", type=int, default=600)
    ap.add_argument("--switch-every", type=int, default=4)
    ap.add_argument("--warmup", type=int, default=2000, help="uniform random actions until the buffer has this many")
    ap.add_argument("--utd", type=float, default=1.0, help="gradient steps per new transition")
    ap.add_argument("--lr", type=float, default=3e-4)
    ap.add_argument("--gamma", type=float, default=0.99)
    ap.add_argument("--batch", type=int, default=256)
    ap.add_argument("--buffer", type=int, default=300000)
    ap.add_argument("--torch-threads", type=int, default=2)
    ap.add_argument("--seed", type=int, default=10000)
    ap.add_argument("--omp-passive", type=int, default=1)
    ap.add_argument("--resume", action="store_true")
    ap.add_argument("--bench-learner", action="store_true")
    ap.add_argument("--out", default=None)
    args = ap.parse_args()
    if args.bench_learner:
        return bench_learner(args)
    args.params = os.path.abspath(args.params)
    args.out = os.path.abspath(args.out or os.path.join(HERE, "..", "rl_runs", args.name))
    os.makedirs(args.out, exist_ok=True)
    with open(os.path.join(args.out, "args.txt"), "a") as f:
        f.write(time.strftime("%F %T ") + " ".join(sys.argv) + "\n")
    model = make_model(args, args.out)
    from rl_policy import export_sb3_actor

    ctx = mp.get_context("spawn")
    q_out, stop = ctx.Queue(), ctx.Event()
    q_ws = [ctx.Queue() for _ in range(args.actors)]
    procs = [ctx.Process(target=actor_main, args=(i, args, q_out, q_ws[i], stop), daemon=False) for i in range(args.actors)]
    for p in procs:
        p.start()
        time.sleep(2.0)  # stagger startups
    ep_csv = os.path.join(args.out, "episodes.csv")
    lr_csv = os.path.join(args.out, "learner.csv")
    t_start, last_ck, last_log, last_w = time.time(), time.time(), time.time(), 0
    n_new, n_total, owed, dead, policy_on = 0, model.replay_buffer.size(), 0.0, set(), model.replay_buffer.size() >= args.warmup
    if policy_on:
        w = numpy_weights(model)
        for q in q_ws:
            q.put(w)
    t_train = 0.0
    try:
        while time.time() - t_start < args.hours * 3600 and n_total < args.max_transitions and len(dead) < args.actors:
            got = False
            try:
                while True:
                    kind, val = q_out.get(timeout=0.05 if not got else 0.0)
                    got = True
                    if kind == "trans":
                        for (o, a, r, o2, term, trunc) in val:
                            model.replay_buffer.add(o[None].astype(np.float32), o2[None].astype(np.float32), np.asarray(a, np.float32)[None],
                                                    np.array([r]), np.array([term or trunc]), [{"TimeLimit.truncated": bool(trunc and not term)}])
                        n_new += len(val)
                        n_total += len(val)
                        owed += args.utd * len(val)
                    elif kind == "ep":
                        val["t"] = round(time.time() - t_start, 1)
                        val["buffer"] = model.replay_buffer.size()
                        new = not os.path.exists(ep_csv)
                        with open(ep_csv, "a", newline="") as f:
                            wr = csv.DictWriter(f, fieldnames=list(val.keys()))
                            if new:
                                wr.writeheader()
                            wr.writerow(val)
                    elif kind == "log":
                        print(val, flush=True)
                    elif kind == "dead":
                        dead.add(val)
            except queue.Empty:
                pass
            if model.replay_buffer.size() >= args.warmup and owed >= 1:
                k = int(min(owed, 200))  # train in slices so the queue keeps draining
                t0 = time.time()
                model.train(gradient_steps=k, batch_size=args.batch)
                t_train += time.time() - t0
                owed -= k
                if not policy_on or model._n_updates - last_w >= 500:
                    policy_on, last_w = True, model._n_updates
                    w = numpy_weights(model)
                    for q in q_ws:
                        while not q.empty():
                            try:
                                q.get_nowait()
                            except queue.Empty:
                                break
                        q.put(w)
            if time.time() - last_log > 60:
                el = time.time() - t_start
                row = dict(t=round(el), transitions=n_total, per_hour=round(n_new / (time.time() - last_log) * 3600),
                           updates=model._n_updates, train_frac=round(t_train / (time.time() - last_log), 3), owed=round(owed),
                           alive=args.actors - len(dead))
                new = not os.path.exists(lr_csv)
                with open(lr_csv, "a", newline="") as f:
                    wr = csv.DictWriter(f, fieldnames=list(row.keys()))
                    if new:
                        wr.writeheader()
                    wr.writerow(row)
                print("learner", row, flush=True)
                n_new, t_train, last_log = 0, 0.0, time.time()
            if time.time() - last_ck > 600:
                model.save(os.path.join(args.out, "sac.zip"))
                export_sb3_actor(model, os.path.join(args.out, "actor_latest.npz"))
                export_sb3_actor(model, os.path.join(args.out, f"actor_{n_total:07d}.npz"))
                last_ck = time.time()
    finally:
        stop.set()
        # keep draining q_out while the actors shut down: a child blocks at exit until its queued data is read
        t_end = time.time() + 90
        while time.time() < t_end and any(p.is_alive() for p in procs):
            try:
                kind, val = q_out.get(timeout=0.2)
                if kind == "log":
                    print(val, flush=True)
            except queue.Empty:
                pass
        for p in procs:
            if p.is_alive():
                print(f"actor pid {p.pid} did not exit, terminating", flush=True)
                p.terminate()
                p.join(timeout=5)
        model.save(os.path.join(args.out, "sac.zip"))
        model.save_replay_buffer(os.path.join(args.out, "replay.pkl"))
        export_sb3_actor(model, os.path.join(args.out, "actor_latest.npz"))
        export_sb3_actor(model, os.path.join(args.out, f"actor_{n_total:07d}.npz"))
        print(f"done: {n_total} transitions, {model._n_updates} updates", flush=True)


if __name__ == "__main__":
    main()

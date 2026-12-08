#!/usr/bin/env python3
"""[1207_학습1] 여러 설정 파일을 같은 조건(장애물 수 x seed)에서 평가 방식으로 돌리고 CSV 에 기록한다.

평가 규정: eval=1 (자동 복구 없음), init_source=map (시뮬 설정의 출발점), pose=pf. 제어기는 GT 를 받지 않는다.
같은 (장애물 수, seed) 에서 설정들을 연달아 돌려, 시간에 따른 PC 상태 변화가 설정들에 고르게 들어가게 한다.

사용 (컨테이너):
  python3 learn_grid.py --csv <out.csv> --stage s2 --obs "1 3" --seeds "101 102" --laps 3 \
      --cfg name1=<yaml> --cfg name2=<yaml> [--note name1="guide.enable=false ..."]
"""
import argparse
import glob
import os
import subprocess

EXP = os.path.expanduser("~/shared_dir/svg_mppi_exp")
START = ["init_x=0.5", "init_y=1.25", "init_yaw=-0.7"]  # stack_master/config/SIM/sim.yaml sx, sy, stheta


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", required=True)
    ap.add_argument("--stage", required=True)
    ap.add_argument("--obs", default="1 3")
    ap.add_argument("--seeds", default="101 102 103 104")
    ap.add_argument("--laps", type=int, default=3)
    ap.add_argument("--cfg", action="append", required=True, help="name=yaml")
    ap.add_argument("--note", action="append", default=[], help="name=changed params (CSV params 열)")
    ap.add_argument("--extra", default="", help="run_exp.sh 에 그대로 넘길 옵션")
    ap.add_argument("--cfg-extra", action="append", default=[], help='name="rl=1 rl_mode=rule" : 그 설정에만 더할 run_exp.sh 옵션')
    a = ap.parse_args()
    cfgs = [c.split("=", 1) for c in a.cfg]
    notes = dict(n.split("=", 1) for n in a.note)
    cextra = dict(n.split("=", 1) for n in a.cfg_extra)
    cases = [(o, s) for s in a.seeds.split() for o in a.obs.split()]
    total, n = len(cases) * len(cfgs), 0
    for o, s in cases:
        for name, yaml in cfgs:
            n += 1
            tag = f"L1{a.stage}_{name}_o{o}_s{s}"
            subprocess.run(["bash", os.path.join(EXP, "tools/run_exp.sh"), tag, "eval=1", "dur=180", f"maxlaps={a.laps}",
                            f"obs={o}", f"seed={s}", f"nseed={s}", "pose=pf", "init_source=map", f"params={yaml}"]
                           + START + a.extra.split() + cextra.get(name, "").split(), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            run = sorted(glob.glob(os.path.join(EXP, "runs", f"*_{tag}")))[-1]
            print(f"[{n}/{total}] ", end="", flush=True)
            subprocess.run(["python3", os.path.join(EXP, "tools/learn_log.py"), a.csv, run, "--stage", a.stage,
                            "--param", f"cfg={name} {notes.get(name, '')} {cextra.get(name, '')}".strip()])
    print("=== done", flush=True)


if __name__ == "__main__":
    main()

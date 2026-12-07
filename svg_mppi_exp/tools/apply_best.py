#!/usr/bin/env python3
"""tune.py 의 best_schedule.yaml(default 표)을 svg_mppi 설정 yaml 에 덮어써서 새 설정 파일을 만든다 (검증용).
사용: python3 apply_best.py <base.yaml> <best_schedule.yaml> <out.yaml>
'a.b' 키 = 들여쓰기 4칸의 a: 섹션 안 6칸의 b: 줄. 값만 바꾸고 주석은 남긴다."""
import re
import sys
import yaml

def fmt_float(x):
    v = f"{x:.4g}"
    return v if any(c in v for c in ".e") else v + ".0"  # ROS 2 는 2 와 2.0 의 타입을 구분한다


base, best, out = sys.argv[1:4]
lines = open(base).read().split("\n")
table = yaml.safe_load(open(best)) or {}
if table.get("obstacle"):
    sys.exit("apply_best: obstacle-scope values are not supported (no runtime switching)")
for key, val in (table.get("default") or {}).items():
    sec, name = key.split(".", 1)
    i = next((k for k, l in enumerate(lines) if l.rstrip() == f"    {sec}:"), None)
    if i is None:
        sys.exit(f"apply_best: section {sec} not found")
    j = i + 1
    done = False
    while j < len(lines) and (not lines[j].strip() or len(lines[j]) - len(lines[j].lstrip()) > 4):
        m = re.match(rf"^(\s{{6}}{re.escape(name)}:\s*)([^#\s]+)(.*)$", lines[j])
        if m:
            v = ("true" if val else "false") if isinstance(val, bool) else (fmt_float(val) if isinstance(val, float) else str(val))
            lines[j] = m.group(1) + v + m.group(3)
            done = True
            break
        j += 1
    if not done:
        sys.exit(f"apply_best: {key} not found")
    print(f"{key} = {val}")
open(out, "w").write("\n".join(lines))

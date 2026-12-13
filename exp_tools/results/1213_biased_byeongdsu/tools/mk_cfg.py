#!/usr/bin/env python3
"""mk_cfg.py BASE.yaml OUT.yaml sec.key=value ...  (sec = mppi|vehicle|cost|priors). 있으면 값 교체, 없으면 섹션 맨 위에 추가."""
import re, sys
base, out, *edits = sys.argv[1:]
L = open(base).read().split('\n')
for e in edits:
    k, v = e.split('=', 1); sec, name = k.split('.')
    hi = next(i for i, l in enumerate(L) if re.match(rf'^\s{{4}}{sec}:', l))
    end = next((i for i in range(hi + 1, len(L)) if re.match(r'^\s{4}\S', L[i])), len(L))
    for i in range(hi + 1, end):
        m = re.match(rf'^(\s+{name}:\s*)([^#\s]+|\[[^\]]*\])(.*)$', L[i])
        if m: L[i] = f'{m.group(1)}{v}{m.group(3)}'; break
    else:
        L.insert(hi + 1, f'      {name}: {v}')
open(out, 'w').write('\n'.join(L))

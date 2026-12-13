#!/usr/bin/env python3
import collections,statistics as st
R=collections.defaultdict(list)
for l in open(__import__('os').path.expanduser('~/shared_dir/exp_tools/tuning_byeongsu/results.tsv')):
    f=l.rstrip('\n').split('\t'); R[(f[0],f[1])].append(f)
print(f"{'tag':22}{'obs':4}{'runs':5}{'10랩':5}{'충돌':5}{'랩합/10':9}{'중앙랩':8}{'최고랩':8}  실패")
for (tag,obs),rs in R.items():
    ok=[r for r in rs if r[3]=='10' and r[4]=='0']
    fails=[f"s{r[2]}:{r[3]}랩 {r[8][:28]}" for r in rs if r not in ok]
    tot=[float(r[7]) for r in ok]; med=[float(r[6]) for r in rs if r[6]!='-']; best=[float(r[5]) for r in rs if r[5]!='-']
    print(f"{tag:22}{obs:4}{len(rs):<5}{len(ok):<5}{sum(int(r[4]) for r in rs if r[4].isdigit()):<5}{(st.mean(tot) if tot else 0):<9.1f}{(st.median(med) if med else 0):<8.2f}{(min(best) if best else 0):<8.2f}  {'; '.join(fails)}")

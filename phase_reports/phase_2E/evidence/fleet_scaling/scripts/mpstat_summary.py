#!/usr/bin/env python3
"""Mean %busy (100 - %idle) per CPU from `mpstat -P ALL 5`. usage: mpstat_summary.py <file> [from_hhmmss] [to_hhmmss]"""
import collections, sys
f = sys.argv[1]; a = sys.argv[2] if len(sys.argv) > 2 else "00:00:00"; b = sys.argv[3] if len(sys.argv) > 3 else "99:99:99"
acc = collections.defaultdict(list)
for line in open(f):
    p = line.split()
    if len(p) >= 12 and p[1] not in ("CPU",) and ":" in p[0] and a <= p[0] <= b and not line.startswith("Average"):
        try: acc[p[1]].append(100 - float(p[-1]))
        except ValueError: pass
print(" ".join(f"cpu{k}={sum(v)/len(v):.0f}%" if k != "all" else f"all={sum(v)/len(v):.0f}%" for k, v in sorted(acc.items(), key=lambda x: (x[0] != "all", x[0].zfill(3)))))

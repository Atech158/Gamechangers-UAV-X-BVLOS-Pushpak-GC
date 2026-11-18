#!/usr/bin/env python3
"""Summarise pmp_profile.sh output. usage: pmp_summary.py <pmp file> [thread=1] [depth=10]
Prints, per sample, the thread's innermost frames (function names only), then counts of 'interesting' frames."""
import collections, re, sys
txt = open(sys.argv[1], errors="replace").read(); want = sys.argv[2] if len(sys.argv) > 2 else "1"; depth = int(sys.argv[3]) if len(sys.argv) > 3 else 10
cnt = collections.Counter(); n = 0
for s in txt.split("=== SAMPLE_END")[:-1]:
    m = re.search(rf"\nThread {want} \(.*?\n(.*?)(?:\n\nThread |\Z)", "\n" + s, re.S)
    if not m: continue
    n += 1
    fn = [re.sub(r"\(.*", "", f.split(" in ")[-1] if " in " in f else f.split()[1]) for f in re.findall(r"^#\d+\s+(.*)$", m.group(1), re.M)]
    short = [re.sub(r"<.*?>", "", x)[-60:] for x in fn[:depth]]
    print(" | ".join(short))
    for x in set(fn):
        x = re.sub(r"<.*?>", "", x)
        if re.search(r"gz::|dart::|ogre|Ogre|ArduPilot|Physics|Sensor|Render|fcl|ode|bullet", x, re.I): cnt[x[-90:]] += 1
print(f"\n{n} samples; frames present in >=25% of samples:")
for k, v in cnt.most_common(40):
    if v >= max(1, n // 4): print(f"{v:3d}  {k}")

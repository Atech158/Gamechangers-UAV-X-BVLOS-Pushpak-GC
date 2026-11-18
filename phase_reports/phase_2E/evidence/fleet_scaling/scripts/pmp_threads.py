#!/usr/bin/env python3
"""Per-thread roles and busy fraction from pmp_profile.sh output.
A thread is 'blocked' if its innermost frames are a wait primitive; otherwise 'running'.
Role = first distinctive frame found in its stack. usage: pmp_threads.py <pmp file>"""
import collections, re, sys
WAIT = re.compile(r"futex|pthread_cond_(timed)?wait|__GI___poll|epoll_wait|nanosleep|clock_nanosleep|select|recvmsg|recvfrom|__libc_recv|sem_wait|ppoll|Barrier::Wait|sleep_for|__GI___libc_read|syscall", re.I)
ROLES = [("ArduPilotPlugin", r"ArduPilotPlugin|ardupilot"), ("Physics(DART)", r"dart::|Physics::Update|PhysicsPrivate"),
         ("Sensors/render", r"Sensors|RenderUtil|gz::rendering|Ogre|ogre|SensorsPrivate|RenderThread"),
         ("SimRunner main", r"SimulationRunner::Run|runServer"), ("gz-transport", r"gz::transport|zmq|NodeShared"),
         ("Barrier worker", r"Barrier|PostUpdate|systemsUpdate|UpdateSystems"), ("nvidia driver", r"nvidia|_nv\d"),
         ("ruby VM", r"ruby_|rb_")]
txt = open(sys.argv[1], errors="replace").read()
role_n = collections.Counter(); role_run = collections.Counter(); samples = 0; detail = collections.Counter()
for s in txt.split("=== SAMPLE_END")[:-1]:
    samples += 1
    for m in re.finditer(r"\nThread (\d+) \(Thread 0x\w+ \(LWP (\d+)\)[^\n]*\n(.*?)(?=\nThread \d+ \(|\Z)", "\n" + s, re.S):
        tid, lwp, body = m.groups()
        frames = re.findall(r"^#\d+\s+(?:0x\w+ in )?(\S+)", body, re.M)
        stack = " ".join(frames)
        role = next((r for r, pat in ROLES if re.search(pat, stack)), "other:" + (frames[-1][:40] if frames else "?"))
        running = not any(WAIT.search(f) for f in frames[:3])
        key = f"{role} [T{tid}]" if role.startswith(("Physics", "SimRunner")) else role
        role_n[role] += 1; role_run[role] += running
        if running: detail[(role, " < ".join(f[:45] for f in frames[:4]))] += 1
print(f"{samples} samples\nrole: thread-samples, running-samples, mean running threads per sample")
for r, n in role_n.most_common():
    print(f"  {r:40s} {n:4d} {role_run[r]:4d}  {role_run[r]/samples:.2f}")
print("\nmost common running stacks:")
for (r, st), n in detail.most_common(15):
    print(f"  {n:3d} {r}: {st}")

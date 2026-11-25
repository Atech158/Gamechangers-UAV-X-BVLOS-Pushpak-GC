"""
Phase 1.2: the last check before arming that what is RUNNING is what was authorized. Reads only; every problem refuses.

The operator writes the pins file from the flight authorization (never from the running system):
{"mission_commit": "<40 hex>",
 "files": {"config/first_flight_1uav.yaml": "<sha256>", "config/uavsim_link_failsafe_overlay.parm": "<sha256>",
           "/abs/manifest.json": "<sha256>", ...},            # relative paths are relative to this repository
 "processes": {"arducopter": "<sha256>", "webots-bin": "<sha256>"},   # every running process of that name must match
 "sitl_last_defaults_sha256": "<sha256 of the overlay>",              # last --defaults entry of EVERY running arducopter
 "manifest": "/abs/manifest.json", "config": "config/first_flight_1uav.yaml"}
"""
from __future__ import annotations

import hashlib
import json
import os
import re
import subprocess
from typing import Any, Dict, List, Optional, Tuple

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
OVERLAY = "config/uavsim_link_failsafe_overlay.parm"
REQUIRED_PROCESSES = ("arducopter", "webots-bin")
HEX64, HEX40 = re.compile(r"[0-9a-f]{64}"), re.compile(r"[0-9a-f]{40}")


def sha256_file(path: str) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for block in iter(lambda: fh.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def _git(root: str, *args: str) -> str:
    return subprocess.run(["git", "-C", root, *args], capture_output=True, text=True, timeout=30, check=True).stdout.strip()


def _running(proc: str, name: str) -> List[str]:
    """Processes by kernel name (first 15 bytes) or by executable base name."""
    out = []
    for pid in (d for d in os.listdir(proc) if d.isdigit()):
        try:
            with open(f"{proc}/{pid}/comm") as fh:
                comm = fh.read().strip()
        except OSError:
            continue
        if comm == name[:15]:
            out.append(pid)
    return sorted(out, key=int)


def _last_defaults(proc: str, pid: str) -> Tuple[Optional[str], str]:
    with open(f"{proc}/{pid}/cmdline", "rb") as fh:
        args = [a.decode("utf-8", "replace") for a in fh.read().split(b"\0") if a]
    value = None
    for i, a in enumerate(args):
        if a == "--defaults" and i + 1 < len(args):
            value = args[i + 1]
        elif a.startswith("--defaults="):
            value = a.split("=", 1)[1]
    if not value or not value.split(",")[-1]:
        return None, "no --defaults"
    last = value.split(",")[-1]
    # resolved inside the process's own mount namespace (the simulator may run in a container)
    base = f"{proc}/{pid}/root{last}" if last.startswith("/") else f"{proc}/{pid}/cwd/{last}"
    return base, last


def flight_pin_problems(path: Optional[str], root: str = ROOT, proc: str = "/proc") -> List[str]:
    if not path:
        return ["no --flight-pins file was given"]
    try:
        with open(path) as fh:
            pins: Dict[str, Any] = json.load(fh)
        commit, files, procs = pins["mission_commit"], pins["files"], pins["processes"]
        last, man, cfg = pins["sitl_last_defaults_sha256"], pins["manifest"], pins["config"]
        if not (isinstance(commit, str) and HEX40.fullmatch(commit) and isinstance(files, dict) and isinstance(procs, dict)):
            raise ValueError("wrong types")
        for what, value in [*files.items(), *procs.items(), ("sitl_last_defaults_sha256", last)]:
            if not (isinstance(value, str) and HEX64.fullmatch(value)):
                raise ValueError(f"{what}: not a sha256")
    except Exception as exc:  # noqa: BLE001
        return [f"unusable pins file: {exc!r}"]
    out = [f"pins do not cover {need}" for need in (OVERLAY, cfg, man) if need not in files]
    out += [f"pins do not cover process {p}" for p in REQUIRED_PROCESSES if p not in procs]
    if files.get(OVERLAY) != last:
        out.append("the pinned overlay and sitl_last_defaults_sha256 differ")
    try:
        head = _git(root, "rev-parse", "HEAD")
        if head != commit:
            out.append(f"mission commit is {head}, authorized {commit}")
        dirty = _git(root, "status", "--porcelain", "--", "src", "scripts", "config")
        if dirty:
            out.append(f"mission code differs from the commit: {dirty.splitlines()[:5]}")
    except Exception as exc:  # noqa: BLE001
        out.append(f"mission commit UNKNOWN: {exc!r}")
    for name, want in files.items():
        try:
            got = sha256_file(name if os.path.isabs(name) else os.path.join(root, name))
            if got != want:
                out.append(f"{name}: sha256 {got}, authorized {want}")
        except OSError as exc:
            out.append(f"{name}: unreadable ({exc})")
    for name, want in procs.items():
        pids = _running(proc, name)
        if not pids:
            out.append(f"{name}: not running here")
        for pid in pids:
            try:
                got = sha256_file(f"{proc}/{pid}/exe")
                if got != want:
                    out.append(f"{name} (pid {pid}): running binary {got}, authorized {want}")
            except OSError as exc:
                out.append(f"{name} (pid {pid}): running binary unreadable ({exc})")
            if name == "arducopter":
                try:
                    target, shown = _last_defaults(proc, pid)
                    if target is None or sha256_file(target) != last:
                        out.append(f"arducopter (pid {pid}): last --defaults entry {shown!r} is not the authorized overlay")
                except OSError as exc:
                    out.append(f"arducopter (pid {pid}): --defaults unreadable ({exc})")
    return out


# Never opened by the flight process: judge, schedule and simulator-internal files. Same idea as the Webots harness guard.
FORBIDDEN = re.compile(r"(ground_truth|roi_schedule|spawn_schedule|run_state|gz_adapter_log|scene_report|judge_poses"
                       r"|\.judge(/|$)|\.wbt$|/uavsim_runs/)")


def ground_truth_guard(event: str, args: Tuple[Any, ...]) -> None:
    """sys.addaudithook: opening such a file raises inside the mission, which ends in supervised recovery."""
    if event == "open" and args and isinstance(args[0], (str, bytes, os.PathLike)):
        name = os.fsdecode(args[0])
        if FORBIDDEN.search(name):
            raise PermissionError(f"the mission may not read {name}")

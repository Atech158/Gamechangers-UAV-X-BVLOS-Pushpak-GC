#!/usr/bin/env python3
"""Ops launcher: native Webots v1 8d78791, 1 km world, DEMO1 overlays, unpaced.
Uses NF_GEN (dev/world-1km-webots generator) with --world-size 1000 and no --forest
by default (blank floor). Pass --pushpak-test-world to plant the scoring-only
PUSHPAK test world (webots/scene/pushpak_test_scene.json). That JSON is for the
scorer and world build only; the mission runtime must not read it.
Does not modify organizer UAVSim files or the controllers repo. Writes a run dir only."""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def configure_world(text: str) -> str:
    text, n = re.subn(r"(?m)^\s*optimalThreadCount\s+\d+\s*$", "  optimalThreadCount 2", text)
    if n != 1:
        raise SystemExit("expected exactly one optimalThreadCount in generated world")
    return text


def command(args, **kwargs):
    return subprocess.run([str(a) for a in args], check=True, **kwargs)


def main() -> int:
    p = argparse.ArgumentParser()
    p.add_argument("--n", type=int, required=True)
    p.add_argument("--run-dir", required=True)
    p.add_argument("--markers", action="store_true")
    p.add_argument(
        "--pushpak-test-world",
        action="store_true",
        help="Build the 1 km world from the scoring-only PUSHPAK test world scene "
             "(not the official forest). Prepares ArUco textures and labels the run "
             "'PUSHPAK test world'.",
    )
    p.add_argument("--late-spawn-schedule-out", required=True)
    args = p.parse_args()
    if not args.pushpak_test_world:
        p.error("late schedule requires --pushpak-test-world")

    home = Path.home()
    repo = Path(os.environ["W"]).resolve()
    work = Path(os.environ["PUSHPAK_WEBOTS_WORK"]).resolve()
    webots = Path(os.environ["NF_WEBOTS"]).resolve()
    ap_bin = Path(os.environ["NF_AP"]).resolve()
    ap_src = Path(os.environ["NF_AP_SRC"]).resolve()
    ap_example = ap_src / "libraries/SITL/examples/Webots_Python"
    py = Path(os.environ.get("PYTHON", sys.executable))
    wb_sha = os.environ["NF_WB_SHA"]
    ap_sha = os.environ["NF_AP_SHA"]
    overlays = os.environ.get(
        "PUSHPAK_PARAM_OVERLAYS",
        "safety_overlay.parm,webots_iris_documented.parm,uavsim_link_failsafe_overlay.parm",
    ).split(",")

    if sha256_file(webots / "bin/webots-bin") != wb_sha:
        raise SystemExit("webots-bin sha mismatch")
    if sha256_file(ap_bin) != ap_sha:
        raise SystemExit("arducopter sha mismatch")

    run = Path(args.run_dir).resolve()
    project = run / "project"
    world = project / "worlds/pushpak.wbt"
    for d in ("worlds", "controllers", "params"):
        (project / d).mkdir(parents=True, exist_ok=True)
    (run / "evidence").mkdir(parents=True, exist_ok=True)

    shutil.copytree(ap_example / "protos", project / "protos", dirs_exist_ok=True)
    for src in (
        ap_example / "controllers/ardupilot_vehicle_controller",
        repo / "webots/controllers/pushpak_ardupilot_controller",
    ):
        shutil.copytree(src, project / "controllers" / src.name, dirs_exist_ok=True)
    shutil.copy2(ap_example / "params/iris.parm", project / "params/iris.parm")

    gen_repo = Path(os.environ.get("NF_GEN") or repo).resolve()
    gen_script = gen_repo / "webots/scripts/gen_webots_run.py"
    if not gen_script.is_file():
        gen_script = gen_repo / "scripts/gen_webots_run.py"
    if not gen_script.is_file():
        raise SystemExit(f"1 km generator missing: {gen_script}")
    gen = [
        py,
        gen_script,
        "--n",
        str(args.n),
        "--world-size",
        "1000",
        "--run-dir",
        run,
        "--manifest-out",
        run / "manifest.json",
        "--world-out",
        world,
        "--timestep-ms",
        "1",
    ]
    if args.markers:
        gen.append("--markers")
    scene_json = None
    scene_assets = None
    if args.pushpak_test_world:
        # Do not also plant the flat-floor --markers scaffold; the scene already has official plates.
        if args.markers and "--markers" in gen:
            gen.remove("--markers")
        # Optional per-phase scoring scene (P1.6 uses the narrower budget-reachable
        # segment in pushpak_test_scene_p1_6.json). Default remains the P1.5 scene.
        named = os.environ.get("PUSHPAK_TEST_SCENE", "").strip()
        candidates = []
        if named:
            named_path = Path(named)
            candidates.append(named_path if named_path.is_absolute() else gen_repo / named_path)
            candidates.extend((
                gen_repo / "webots/scene" / named_path.name,
                gen_repo / "scene" / named_path.name,
            ))
        if not named or not Path(named).is_file():
            raise SystemExit("explicit P1.8 test scene missing")
        candidates.extend((
            gen_repo / "webots/scene/pushpak_test_scene.json",
            gen_repo / "scene/pushpak_test_scene.json",
        ))
        for cand in candidates:
            if cand.is_file():
                scene_json = cand
                break
        if scene_json is None:
            raise SystemExit(f"PUSHPAK test world scene missing under {gen_repo}")
        prep = gen_repo / "webots/scripts/prepare_scene_assets.py"
        if not prep.is_file():
            prep = gen_repo / "scripts/prepare_scene_assets.py"
        if not prep.is_file():
            raise SystemExit(f"prepare_scene_assets.py missing under {gen_repo}")
        host_assets = work / "scene_assets"
        if not (host_assets / "assets_report.json").is_file():
            prep_cmd = [py, prep, "--out", host_assets, "--cache", work / "scene_assets_cache"]
            uavsim = os.environ.get("PUSHPAK_UAVSIM_DIR")
            if uavsim:
                prep_cmd.extend(["--uavsim", uavsim])
            command(prep_cmd)
        scene_assets = project / "scene_assets"
        scene_assets.mkdir(parents=True, exist_ok=True)
        for pat in ("*.obj", "*.png", "assets_report.json"):
            for src in host_assets.glob(pat):
                shutil.copy2(src, scene_assets / src.name)
        gen.extend(["--scene", scene_json, "--scene-assets", scene_assets, "--scene-report", run / "scene_report.json"])
    gen.extend(["--late-spawn-schedule-out", args.late_spawn_schedule_out])
    supervisor = gen_repo / "webots/controllers/pushpak_late_spawn"
    if not supervisor.is_dir():
        raise SystemExit(f"missing test-only Supervisor: {supervisor}")
    shutil.copytree(supervisor, project / "controllers/pushpak_late_spawn", dirs_exist_ok=True)
    with (run / "generator.log").open("w") as f:
        command(gen, stdout=f, stderr=subprocess.STDOUT)
    world.write_text(configure_world(world.read_text()))
    (run / "world.sha256").write_text(f"{sha256_file(world)}  {world.name}\n")
    label = "TEST-WORLD late-POI schedule from official draw, test-only Webots spawner"
    (run / "engine.txt").write_text(
        f"LABEL={label}\n"
        "engine=Webots v1 8d78791\n"
        f"webots-bin={wb_sha}\n"
        f"arducopter={ap_sha}\n"
        "mode=fast\n"
        "WEBOTS_PUSHPAK_RT_PACING=unset\n"
        f"overlays={','.join(overlays)}\n"
        "world_size=1000\n"
        f"generator={gen_script}\n"
        f"markers={0 if args.pushpak_test_world else int(args.markers)}\n"
        f"pushpak_test_world={int(args.pushpak_test_world)}\n"
        f"scene={scene_json or ''}\n"
        f"n={args.n}\n"
        f"world_sha256={sha256_file(world)}\n"
    )

    manifest = json.loads((run / "manifest.json").read_text())
    if len(manifest["vehicles"]) != args.n:
        raise SystemExit(f"manifest vehicle count {len(manifest['vehicles'])} != {args.n}")

    env = os.environ.copy()
    env.pop("WEBOTS_PUSHPAK_RT_PACING", None)
    env.update(
        {
            "WEBOTS_HOME": str(webots),
            "PUSHPAK_WEBOTS_SRC": str(repo / "webots"),
            "PUSHPAK_EVIDENCE_DIR": str(run / "evidence"),
            "PUSHPAK_FDM_KEEPALIVE": "0",
            "PATH": str(Path.home() / "uavx-env/bin") + ":" + str(py.parent) + ":" + env.get("PATH", ""),
        }
    )

    def glx(display: str):
        e = env.copy()
        e["DISPLAY"] = display
        return subprocess.run(
            ["glxinfo", "-B"],
            env=e,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            timeout=15,
        )

    display_up = (
        subprocess.run(
            ["xdpyinfo", "-display", ":0"],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        ).returncode
        == 0
    )
    if not display_up:
        raise SystemExit("DISPLAY :0 is not up; start start_xorg_nf.sh first and leave it running")

    probe = glx(":0")
    if probe.returncode != 0 or not re.search(r"OpenGL renderer string:.*NVIDIA", probe.stdout, re.I):
        (run / "renderer.txt").write_text(probe.stdout if probe else "no probe")
        raise SystemExit("DISPLAY :0 is not NVIDIA GL; refusing llvmpipe for this no-forest acceptance run")
    env.update({"DISPLAY": ":0", "__GLX_VENDOR_LIBRARY_NAME": "nvidia"})
    (run / "renderer.txt").write_text(probe.stdout)

    overlay_paths = [repo / "webots/params" / name.strip() for name in overlays if name.strip()]
    # P1.4: the official UAVSim gimbal mount is a committed, pinned part of the mission
    # checkout (config/uavsim_iris_gimbal_mount.parm), not an ad hoc env var. Auto-include
    # it whenever the mission checkout ($M) carries it, so flights no longer depend on
    # PUSHPAK_EXTRA_PARAM_OVERLAYS being set by hand.
    mission = os.environ.get("M")
    mount_overlay = Path(mission).resolve() / "config/uavsim_iris_gimbal_mount.parm" if mission else None
    if mount_overlay is not None and mount_overlay.is_file():
        overlay_paths.append(mount_overlay)
    extra = [Path(s.strip()).expanduser() for s in os.environ.get("PUSHPAK_EXTRA_PARAM_OVERLAYS", "").split(",") if s.strip()]
    extra = [path for path in extra if path not in overlay_paths]
    for path in list(overlay_paths) + extra:
        if not path.is_file():
            raise SystemExit(f"missing overlay {path}")
    overlay_paths.extend(extra)
    (run / "param_overlays.txt").write_text(",".join(map(str, overlay_paths)) + "\n")

    def spawn_daemon(argv, logfile, pidfile, cwd=None):
        """Double-fork via bash so this Python process does not own the child."""
        env_file = Path(str(logfile) + ".env")
        # write a tiny env export for WEBOTS_* only; inherit current env in bash -c
        quoted = " ".join(shlex.quote(str(a)) for a in argv)
        cd = f"cd {shlex.quote(str(cwd))} && " if cwd else ""
        wrapper = (
            "set -e; " + cd +
            f"nohup {quoted} >{shlex.quote(str(logfile))} 2>&1 & "
            f"echo $! > {shlex.quote(str(pidfile))}; wait $! || echo EXIT:$? >> {shlex.quote(str(logfile))}"
        )
        # The wait would block; we only want to record pid and return.
        wrapper = (
            "set +e; " + cd +
            f"nohup {quoted} >{shlex.quote(str(logfile))} 2>&1 & "
            f"echo $! > {shlex.quote(str(pidfile))}; disown || true"
        )
        subprocess.run(["bash", "-lc", wrapper], check=True, env=env)
        for _ in range(50):
            if Path(pidfile).exists() and Path(pidfile).read_text().strip().isdigit():
                return int(Path(pidfile).read_text().strip())
            time.sleep(0.05)
        raise SystemExit(f"failed to spawn {argv[0]}")

    import shlex
    pids = []
    lines = []
    for v in manifest["vehicles"]:
        ep = v["endpoints"]
        i = ep["sitl_instance"]
        mav = ep["mavlink"].rsplit(":", 1)[1]
        extra = ep["extra_out"][0].rsplit(":", 1)[1]
        lines.append("\t".join(map(str, (i, v["sysid"], ep["home"], mav, extra, v["name"]))))
        d = run / f"sitl_{i}"
        d.mkdir(exist_ok=True)
        overlay = d / "pushpak_overlay.parm"
        overlay.write_text(
            f"MAV_SYSID {v['sysid']}\n"
            "MAV1_EXTRA1 10\nMAV1_EXTRA2 10\nMAV1_EXTRA3 2\nMAV1_POSITION 10\nMAV1_EXT_STAT 2\nMAV1_RAW_SENS 2\n"
            "MAV2_EXTRA1 4\nMAV2_EXTRA3 2\nMAV2_POSITION 4\nMAV2_EXT_STAT 2\n"
        )
        defaults = ",".join(map(str, [project / "params/iris.parm", overlay, *overlay_paths]))
        sitl_argv = [
            str(ap_bin),
            "--model", "webots-python",
            "--speedup", "1",
            "-I", str(i),
            "-w",
            "--home", ep["home"],
            "--defaults", defaults,
            "--serial0", f"udpclient:127.0.0.1:{mav}",
            "--serial1", f"udpclient:127.0.0.1:{extra}",
        ]
        pid = spawn_daemon(sitl_argv, d / "sitl_console.txt", d / "sitl.pid", cwd=d)
        pids.append(("arducopter", pid, i))
    (run / "vehicles.tsv").write_text("\n".join(lines) + "\n")
    time.sleep(2)

    wpid = spawn_daemon(
        [str(webots / "webots"), "--batch", "--mode=fast", "--no-rendering", "--stdout", "--stderr", "--minimize", str(world)],
        run / "webots_console.txt",
        run / "webots.pid",
        cwd=None,
    )
    pids.append(("webots-bin", wpid, None))
    evlog = run / "evidence/readiness_watcher.log"
    evlog.parent.mkdir(parents=True, exist_ok=True)
    renv = env.copy()
    renv["PYTHONPATH"] = str(repo / "webots") + (":" + renv["PYTHONPATH"] if renv.get("PYTHONPATH") else "")
    rpid = spawn_daemon(
        [str(py), "-m", "pushpak_webots.readiness", str(run)],
        evlog,
        run / "readiness.pid",
        cwd=repo / "webots",
    )
    pids.append(("readiness", rpid, None))
    (run / "nf_pids.txt").write_text(
        "\n".join(f"{name} {pid} {inst if inst is not None else '-'}" for name, pid, inst in pids) + "\n"
    )

    latest = work / "runs/latest"
    latest.parent.mkdir(parents=True, exist_ok=True)
    if latest.is_symlink() or latest.exists():
        latest.unlink()
    latest.symlink_to(run)
    time.sleep(3)
    # The readiness watcher exits once every vehicle is marked ready; that is success.
    # Pid files may also name a short-lived wrapper. Check the real binaries.
    import subprocess as _sp
    ap = _sp.check_output(["bash","-lc","pgrep -x arducopter || true"], text=True).split()
    wb = _sp.check_output(["bash","-lc","pgrep -x webots-bin || true"], text=True).split()
    if len(ap) != args.n:
        raise SystemExit(f"arducopter count {len(ap)} != {args.n} after launch (pids={ap})")
    if len(wb) != 1:
        raise SystemExit(f"webots-bin count {len(wb)} != 1 after launch (pids={wb})")
    print(f"UP_OK run={run} n={args.n} world_sha={sha256_file(world)} webots_pid={wpid}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

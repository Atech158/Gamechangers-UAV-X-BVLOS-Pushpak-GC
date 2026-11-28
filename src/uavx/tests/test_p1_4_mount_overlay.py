"""
P1.4: the official UAVSim gimbal mount must be a committed, pinned overlay (config/uavsim_iris_gimbal_mount.parm),
not an ad hoc PUSHPAK_EXTRA_PARAM_OVERLAYS env var. With MNT1_TYPE=0 (the ArduPilot default), FrameCoverage rejects
every in-ROI, in-altitude, pose-synced frame for attitude (COVERAGE-09: accepted_frames=0).
"""
import os

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
OVERLAY_PATH = os.path.join(ROOT, "config", "uavsim_iris_gimbal_mount.parm")


def _read_parm(path):
    p = {}
    for line in open(path):
        line = line.split("#")[0].split()
        if line:
            p[line[0]] = float(line[1])
    return p


def test_committed_overlay_exists_and_enables_the_official_mount():
    assert os.path.isfile(OVERLAY_PATH), "config/uavsim_iris_gimbal_mount.parm must be committed in this repo"
    p = _read_parm(OVERLAY_PATH)
    assert p["MNT1_TYPE"] == 1
    assert p["MNT1_PITCH_MIN"] <= -90


def test_committed_overlay_does_not_carry_frame_class_or_battery_fields():
    p = _read_parm(OVERLAY_PATH)
    assert "FRAME_CLASS" not in p and "FRAME_TYPE" not in p
    assert not any(k.startswith("SIM_BATT") or k.startswith("BATT_") for k in p)


def test_committed_overlay_matches_the_official_source_mount_fields():
    """Mount-only fields must match the official UAVSim source exactly (read-only reference)."""
    source = "/home/azureuser/meity_grand_challenge/uavsim/config/gazebo-iris-gimbal.parm"
    if not os.path.isfile(source):
        import pytest
        pytest.skip("official UAVSim source not present in this environment")
    official = _read_parm(source)
    ours = _read_parm(OVERLAY_PATH)
    mount_keys = [k for k in official if k.startswith(("MNT1_", "RC6_", "RC7_", "RC8_", "SERVO9_", "SERVO10_", "SERVO11_"))]
    assert mount_keys, "official source has no mount fields to compare against"
    for key in mount_keys:
        assert ours.get(key) == official[key], f"{key}: {ours.get(key)!r} != official {official[key]!r}"

import pytest

from rwrumi_teleop.mapping import FALLBACK_ROMS, ORCA_JOINTS, Retargeter, orca_roms


def make(config=None, **kw):
    return Retargeter(config or {}, dict(FALLBACK_ROMS), **kw)


def test_identity_and_wrist():
    r = make()
    t = r.target({"index_mcp": 45.0, "thumb_abd": 10.0})
    assert set(t) == set(ORCA_JOINTS)
    assert t["index_mcp"] == 45.0 and t["thumb_abd"] == 10.0
    assert t["wrist"] == 0.0
    assert t["ring_pip"] == 0.0   # not reported -> 0


def test_scale_offset_and_clamp():
    r = make({"joints": {"index_mcp": {"scale": 2.0, "offset_deg": 5.0}}})
    assert r.target({"index_mcp": 10.0})["index_mcp"] == 25.0
    lo, hi = FALLBACK_ROMS["index_mcp"]
    assert r.target({"index_mcp": 500.0})["index_mcp"] == hi
    assert r.target({"index_mcp": -500.0})["index_mcp"] == lo
    assert make(wrist_deg=999.0).target({})["wrist"] == FALLBACK_ROMS["wrist"][1]


def test_speed_limit_and_smoothing():
    r = make(smoothing_s=0.0, max_speed_deg_s=100.0)
    assert r.step({"index_mcp": 0.0}, 0.01)["index_mcp"] == 0.0
    q = r.step({"index_mcp": 90.0}, 0.01)
    assert q["index_mcp"] == pytest.approx(1.0)   # 100 deg/s * 10 ms
    r = make(smoothing_s=0.05, max_speed_deg_s=1e9)
    r.step({"index_mcp": 0.0}, 0.01)
    q = r.step({"index_mcp": 90.0}, 0.01)
    assert 0.0 < q["index_mcp"] < 90.0
    for _ in range(200):
        q = r.step({"index_mcp": 90.0}, 0.01)
    assert q["index_mcp"] == pytest.approx(90.0, abs=1e-3)


def test_missing_joint_holds_last_target():
    r = make(smoothing_s=0.0)
    r.step({"pinky_pip": 30.0}, 0.01)
    assert r.step({}, 0.01)["pinky_pip"] == 30.0


def test_roms_cover_all_joints():
    roms, source = orca_roms()
    assert source.endswith("config.yaml")
    assert set(roms) == set(ORCA_JOINTS)
    for lo, hi in roms.values():
        assert lo < 0 < hi

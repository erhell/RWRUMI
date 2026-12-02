import os

import pytest

from rwrumi_joint_sensors.conversion import GloveModel
from rwrumi_joint_sensors.hub import DemoHub
from rwrumi_joint_sensors.protocol import DataLine, InfoLine, make_line, parse_line

CONFIG = os.path.join(os.path.dirname(__file__), "..", "config", "glove_v9e.yaml")


def test_parse_data_line_all_channels():
    values = list(range(100, 116)) + [11, 12, 13, 14, 15]
    msg = parse_line(make_line("DAT", 7, 123456, "FFFF", 5, *values))
    assert isinstance(msg, DataLine)
    assert msg.seq == 7 and msg.t_us == 123456
    assert msg.rotary == {c: 100 + c for c in range(16)}
    assert msg.force == [11, 12, 13, 14, 15]


def test_parse_partial_mask_and_info():
    msg = parse_line(make_line("DAT", 1, 2, "1001", 0, 5, 6))
    assert msg.rotary == {0: 5, 12: 6} and msg.force == []
    info = parse_line(make_line("INFO", "xiao_samd21", 12, "FFFF", 5, 8, 200, 4, 4, 10, 1, "1.1"))
    assert isinstance(info, InfoLine) and info.firmware == "1.1" and info.rate_hz == 200


@pytest.mark.parametrize("line", [
    "garbage", "$DAT,1,2,FFFF,0*00", "$DAT,1,2,0003,0,5*",
    make_line("DAT", 1, 2, "0003", 0, 5),          # one value missing
    make_line("DAT", 1, 2, "0001", 0, 5).replace("5", "6"),   # checksum no longer matches
])
def test_rejects_bad_lines(line):
    assert parse_line(line) is None


def test_glove_v9e_config():
    model = GloveModel.from_file(CONFIG)
    assert len(model.joints) == 16
    assert sorted(j.channel for j in model.joints) == list(range(16))
    assert model.joints[0].name == "thumb_cmc" and model.joints[4].name == "index_abd"


def test_angles_scale_direction_and_gear():
    model = GloveModel.from_file(CONFIG)
    zero = model.zero_from([{c: 2000 for c in range(16)}, {c: 2002 for c in range(16)}])
    assert zero["index_mcp"] == pytest.approx(2001)
    counts_per_10deg = 10 / model.deg_per_count
    rotary = {c: 2001 for c in range(16)}
    rotary[5] = 2001 - counts_per_10deg          # index_mcp, direction -1: reading falls on flexion
    rotary[8] = 2001 + 4 * counts_per_10deg      # middle_mcp, 4x gear, direction +1
    q = model.angles(rotary, zero)
    assert q["index_mcp"] == pytest.approx(10.0)
    assert q["middle_mcp"] == pytest.approx(10.0)
    assert q["ring_pip"] == pytest.approx(0.0)
    assert q["thumb_dip"] == 30.0                 # fixed on the glove, no sensor


def test_fixed_joint_and_saturation():
    model = GloveModel({"joints": {"a": {"channel": 0, "fixed": 45}, "b": {"channel": 1}}})
    assert model.angles({0: 0, 1: 100}, {"b": 100}) == {"a": 45.0, "b": 0.0}
    assert model.saturated({0: 0, 1: 4093}) == ["b"]


def test_demo_hub_round_trip():
    """The demo generates raw readings that the conversion turns back into its pose."""
    model = GloveModel.from_file(CONFIG)
    hub = DemoHub(model, rest_s=0.0)
    q = hub.pose(1.0)
    line = None
    while line is None:
        out = hub.read()
        line = out[0] if out else None
    zero = {j.name: hub.raw_zero for j in model.joints}
    got = model.angles(line.rotary, zero)
    want = hub.pose(line.t_us / 1e6)
    for name in q:
        assert got[name] == pytest.approx(want[name], abs=0.5)

"""orca_core's simulated hand only: nothing here opens a serial port or writes a calibration."""
import os

import pytest

from rwrumi_orca import hand as orca_hand
from rwrumi_orca.hand import (CalibrationMissing, calibration_path, joint_dict, mock_calibration_path,
                              model_config_path, open_hand)


def test_uses_orca_core_model_files():
    import orca_core

    root = os.path.dirname(orca_core.__file__)
    assert model_config_path() == os.path.join(root, "models", "v2", "orcahand-right", "config.yaml")
    assert os.path.isfile(model_config_path())
    assert calibration_path() == os.path.join(os.path.dirname(model_config_path()), "calibration.yaml")


def test_refuses_without_calibration(monkeypatch, tmp_path):
    monkeypatch.setattr(orca_hand, "calibration_path", lambda model_name="": str(tmp_path / "none.yaml"))
    with pytest.raises(CalibrationMissing, match="scripts/calibrate.py"):
        open_hand()


def test_mock_hand_moves_and_writes_nothing():
    existed = os.path.exists(calibration_path())
    hand = open_hand(mock=True)
    assert hand.config.calibration_path == mock_calibration_path() != calibration_path()   # never the real one
    ok, msg = hand.connect(interactive=False)
    assert ok, msg
    try:
        assert hand.calibrated
        hand.init_joints(force_calibrate=False, move_to_neutral=False)
        hand.set_joint_positions({"index_mcp": 40.0, "wrist": 0.0})
        assert joint_dict(hand)["index_mcp"] == pytest.approx(40.0, abs=1.0)
    finally:
        hand.disconnect()
    assert os.path.exists(calibration_path()) == existed   # a mock never writes a calibration
    assert not os.path.exists(mock_calibration_path())

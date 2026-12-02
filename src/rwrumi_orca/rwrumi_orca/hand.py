"""Opening the ORCA hand through the provided orca_core (../external/orca_core). No ROS in here.

The hand uses orca_core's own model files: the config is
  external/orca_core/orca_core/models/v2/<model>/config.yaml
and the calibration is the calibration.yaml next to it, which orca_core's own calibration script
writes:
  cd external/orca_core && python scripts/calibrate.py orca_core/models/v2/orcahand-right/config.yaml
This module never calibrates: without that file it refuses to open the hand.
"""
import dataclasses
import os
import tempfile

DEFAULT_MODEL = "orcahand-right"


class CalibrationMissing(RuntimeError):
    pass


def model_config_path(model_name: str = DEFAULT_MODEL) -> str:
    import orca_core

    return os.path.join(os.path.dirname(orca_core.__file__), "models", "v2", model_name, "config.yaml")


def calibration_path(model_name: str = DEFAULT_MODEL) -> str:
    """Where orca_core reads and writes the model's calibration (next to its config.yaml)."""
    return os.path.join(os.path.dirname(model_config_path(model_name)), "calibration.yaml")


def calibrate_command(model_name: str = DEFAULT_MODEL) -> str:
    return f"cd external/orca_core && python scripts/calibrate.py orca_core/models/v2/{model_name}/config.yaml"


def mock_calibration_path() -> str:
    """Where orca_core's simulated hand looks for a calibration: a path that never exists, so it uses
    its own made-up one. Its motors start at 0 rad, which only fits that one; paired with the real
    hand's calibration.yaml it reports wrong angles. (A mock never writes a calibration.)"""
    return os.path.join(tempfile.gettempdir(), "rwrumi_orca_mock", "calibration.yaml")


def open_hand(model_name: str = DEFAULT_MODEL, port: str = "", mock: bool = False):
    """Build (not connect) the orca_core hand from orca_core's model folder. `port` overrides the
    config's `port: auto`. A mock hand never reads or writes the real hand's calibration."""
    if not mock and not os.path.isfile(calibration_path(model_name)):
        raise CalibrationMissing(
            f"no ORCA calibration at {calibration_path(model_name)}. Calibrate the hand once with "
            f"orca_core's script: {calibrate_command(model_name)}")
    from orca_core import load_hand

    hand = load_hand(config_path=model_config_path(model_name),
                     calibration_path=mock_calibration_path() if mock else calibration_path(model_name),
                     mock=mock,
                     engage_feedback=False,   # plain ORCA: no joint encoders
                     engage_sensors=False)    # and no tactile sensors
    if port:
        hand.config = dataclasses.replace(hand.config, port=port)
    return hand


def joint_dict(hand) -> dict:
    """Measured joint angles in degrees (None for a joint orca_core cannot read)."""
    return dict(hand.get_joint_position().as_dict())

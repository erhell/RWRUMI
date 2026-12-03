"""Glove -> ORCA v2 conversion.

Reads the XIAO glove sensor hub (xiao_sensor_hub.ino, firmware 1.1 or newer) over USB
serial and turns its raw readings into ORCA v2 joint angles, using the calibration file
written by calibrate_glove.py.

The XIAO always reads every sensor: firmware 1.3 always reads all 16 mux channels, and on
connect this module sends "CH ALL" (for older firmware) and "FRC 5". Which joints and force
sensors are actually used is decided only by the calibration file.

Board settings (HZ, AVG, PRESC, SAMP, SETTLE; see BOARD_SETTINGS): the XIAO forgets them when it
is unplugged, so if the calibration file has a "board" entry (calibrate_glove.py asks for it),
they are sent again on every connect.

Joint angles. Each joint's "mode" in the calibration file decides how a raw reading becomes
degrees:
  encoder  (default for most joints) the encoder is used as a ruler, so a joint that turns
           120 degrees on the glove turns 120 degrees on the ORCA. Degrees per count come from
           the sensor spec (Bourns 3382H: 330 degrees over 0..4095). The middle of the glove's
           measured travel is placed on the middle of the ORCA joint's range.
  stops    middle and ring MCP. These use the v9b's geared MCP, so the encoder turns 4x the
           finger. The two glove stops map onto the real stop angles from the CAD
           (-5 and +68 degrees, 0 = straight finger).
  zero     finger abduction and thumb (and, from the quick calibration, every finger joint
           but the geared MCPs). One reading in a known pose is the encoder's zero; from there
           the encoder scale is used. Spread: the finger pointed along its spread encoder
           (ABD_ALONG_ENCODER). Thumb: the flat of the key at the top of the encoder
           (THUMB_AT_NOSE). Quick calibration: the straight hand (MCP and PIP 0).
  nose     older files only: thumb zeros from one bench reading ("nose_reading") shared by all
           encoders. Without that reading these joints use the encoder mapping.
  stretch  the glove's stops map onto the ORCA limits (older files without a mode).
  fixed    a deactivated joint: always "angle" degrees, whatever the glove does.
The quick calibration writes "zero" joints with a "direction" (+1/-1, from the CAD) instead of
the two end readings.
Every result is clamped to the ORCA joint's range.

Output, per sample, for the joints and force sensors marked available:
  joints  {"index_abd": 3.2, "index_mcp": 45.1, ...}
          ORCA v2 joint name -> angle in degrees, inside ORCA's range of motion. This is the
          same format orca_core uses, so it can go straight into hand.set_joint_positions().
  forces  {"thumb": 0.0, "index": 312.5, ...}
          raw 12-bit ADC counts minus the rest offset from calibration (0 = not pressed).

Command line (prints one JSON line per sample):
  python glove_to_orca.py
  python glove_to_orca.py --port COM5 --hz 50

In your own code:
  from glove_to_orca import Glove
  with Glove("glove_calibration.json") as glove:
      while True:
          joints, forces = glove.read()
          hand.set_joint_positions(joints)   # an orca_core OrcaHand, already connected

Needs: pip install pyserial
"""

import argparse
import json
import os
import sys
import time

import serial
import serial.tools.list_ports

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_CALIBRATION = os.path.join(HERE, "glove_calibration.json")

ADC_MAX = 4095
ENCODER_ANGLE = 330.0  # electrical angle over the full ADC range: Bourns 3382H (Alps RDC506018A: 333.3)
NUM_CHANNELS = 16
NUM_FORCE = 5
# Settings of xiao_sensor_hub.ino that can be changed over serial:
# (command, field in its $INFO line, lowest, highest, what it does)
BOARD_SETTINGS = [
    ("HZ", 5, 0, 5000, "sweeps per second (every sensor read once), 0 = as fast as possible"),
    ("AVG", 4, 1, 64, "ADC reads averaged per value (more = less noise, slower)"),
    ("PRESC", 6, 3, 7, "ADC clock divider, 3 = fastest .. 7 = slowest"),
    ("SAMP", 7, 0, 63, "extra ADC sampling time in half ADC clocks (more = more accurate, slower)"),
    ("SETTLE", 8, 0, 1000, "microseconds to wait after switching the mux channel"),
]
SEEED_USB_VID = 0x2886

# Mux channel -> ORCA v2 joint: thumb on C0-C3, then index, middle, ring, little. Each
# finger's sensors run base to tip on the perfboard (thumb S1..S4 = CMC, abduction, MCP, DIP;
# fingers S1 = abduction, S2 = MCP, S3 = PIP).
JOINT_CHANNELS = {
    0: "thumb_cmc", 1: "thumb_abd", 2: "thumb_mcp", 3: "thumb_dip",
    4: "index_abd", 5: "index_mcp", 6: "index_pip",
    7: "middle_abd", 8: "middle_mcp", 9: "middle_pip",
    10: "ring_abd", 11: "ring_mcp", 12: "ring_pip",
    13: "pinky_abd", 14: "pinky_mcp", 15: "pinky_pip",
}
CALIBRATION_FORMAT = "glove-orca-calibration/2"  # /2: thumb-first mux order

# Force sensors in the order the XIAO sends them (FORCE_PINS in the sketch).
FORCE_SENSORS = [("thumb", "A1"), ("index", "A2"), ("middle", "A3"), ("ring", "A4"), ("pinky", "A5")]

# ORCA v2 joint ranges of motion in degrees, [extended, flexed], from
# orca_core 0.14.0 orca_core/models/v2/shared.yaml (joint_roms). The wrist has no glove sensor.
ORCA_V2_ROMS = {
    "thumb_cmc": [-40.86, 29.43], "thumb_abd": [-14.72, 53.97],
    "thumb_mcp": [-21.26, 103.93], "thumb_dip": [-12.57, 106.29],
    "index_abd": [-22.07, 28.64], "index_mcp": [-22.75, 103.69], "index_pip": [-9.01, 106.43],
    "middle_abd": [-28.6, 24.72], "middle_mcp": [-24.91, 100.0], "middle_pip": [-12.5, 106.93],
    "ring_abd": [-27.31, 21.48], "ring_mcp": [-23.74, 101.55], "ring_pip": [-12.8, 104.21],
    "pinky_abd": [-30.86, 27.76], "pinky_mcp": [-21.4, 100.76], "pinky_pip": [-12.62, 108.4],
}


# Glove v9b geometry, measured in the CAD (Glove_v9b.step; index and pinky from glove_v9b_fingers).
# The glove is built on ORCA v2's own joint axes: its four spread axes and the thumb axes sit on
# orca_core's v2 kinematics within 0.05 mm. Angles are orca_core degrees (0 = straight finger,
# abduction + = toward the pinky).
#
# Middle and ring MCP: the v9b's geared MCP. The glove's finger link runs on an arc around the
# finger's own MCP and turns the encoder through a gear: a 128-tooth arc (module 0.9) on the
# link and a 32-tooth pinion on the encoder, so the encoder turns 4x the finger. The link's
# bearings hit the ends of their arc slots at -5.0 and +68.0 degrees. The arc's centre is the
# ORCA MCP axis (within 0.7 mm).
GEARED_MCP = {
    "middle_mcp": {"stops": [-5.0, 68.0], "gear_ratio": 4.0},
    "ring_mcp": {"stops": [-5.0, 68.0], "gear_ratio": 4.0},
}

# Finger abduction: the ORCA angle of a finger that points straight along its spread encoder
# (the encoder's pointed end, opposite its three pins). The glove's spread encoders point
# almost parallel, while ORCA's zero pose fans the fingers out, so these are not 0.
ABD_ALONG_ENCODER = {"index_abd": 4.7, "middle_abd": 0.2, "ring_abd": -8.3, "pinky_abd": -15.9}

# Thumb: the ORCA angle of each thumb joint when its key's flat faces the top of the encoder (its
# pointed end, away from the three pins). That is the pose the CAD is drawn in, for the v9b thumb and
# for Marc's own thumb alike (same axes). The keys are part of the printed links, so calibration
# just records each thumb joint in that pose. The IP's 0 is the least certain: nothing past the IP
# axis lines up with an ORCA part, so it assumes ORCA's straight thumb tip is the CAD's.
THUMB_AT_NOSE = {"thumb_cmc": -3.1, "thumb_abd": 0.0, "thumb_mcp": 19.4, "thumb_dip": 0.0}


class GloveError(Exception):
    pass


# ---- serial link to the XIAO ----

def checksum(body):
    value = 0
    for ch in body:
        value ^= ord(ch)
    return value


def parse_line(line):
    """Returns ("DAT", seq, t_us, {channel: raw}, [force raws]), ("INFO", fields), ("OK", fields),
    ("ERR", fields) or None."""
    line = line.strip()
    if not line.startswith("$") or len(line) < 4 or line[-3] != "*":
        return None
    body = line[1:-3]
    try:
        if int(line[-2:], 16) != checksum(body):
            return None
    except ValueError:
        return None
    f = body.split(",")
    try:
        if f[0] == "DAT" and len(f) >= 5:
            mask, n_frc = int(f[3], 16), int(f[4])
            channels = [c for c in range(NUM_CHANNELS) if mask & (1 << c)]
            values = [int(v) for v in f[5:]]
            if len(values) != len(channels) + n_frc:
                return None
            return ("DAT", int(f[1]), int(f[2]), dict(zip(channels, values)), values[len(channels):])
        if f[0] in ("INFO", "OK", "ERR"):
            return (f[0], f[1:])
    except ValueError:
        return None
    return None


def find_port():
    ports = list(serial.tools.list_ports.comports())
    seeed = [p.device for p in ports if p.vid == SEEED_USB_VID]
    if len(seeed) == 1:
        return seeed[0]
    names = ", ".join(p.device for p in ports) or "none"
    raise GloveError(f"Could not pick the XIAO's port automatically (ports found: {names}). Use --port.")


class GloveHub:
    """Serial connection to the XIAO, set to read every sensor."""

    def __init__(self, port=None):
        self.port = port or find_port()
        self.firmware = None
        self.info = None
        try:
            # pyserial raises DTR on open, which the XIAO needs before it streams.
            self.ser = serial.Serial(self.port, 115200, timeout=0.05)
        except serial.SerialException as e:
            raise GloveError(f"Could not open {self.port}: {e}") from e
        self._buf = b""
        for cmd in ("CH ALL", "FRC 5", "START", "INFO"):
            self.send(cmd)
        self._wait_for_all_sensors()

    def send(self, cmd):
        self.ser.write((cmd + "\n").encode())

    def close(self):
        self.ser.close()

    def _lines(self):
        """Yields the complete lines that have arrived, waiting at most the 50 ms read timeout."""
        self._buf += self.ser.read(max(1, self.ser.in_waiting))
        while b"\n" in self._buf:
            line, self._buf = self._buf.split(b"\n", 1)
            yield line.decode(errors="replace")

    def _wait_for_all_sensors(self, timeout=3.0):
        end = time.time() + timeout
        all_sensors = False
        while time.time() < end and not (all_sensors and self.firmware):
            for line in self._lines():
                msg = parse_line(line)
                if msg and msg[0] == "INFO" and len(msg[1]) >= 11:
                    self.firmware, self.info = msg[1][10], msg[1]
                if msg and msg[0] == "DAT" and len(msg[3]) == NUM_CHANNELS and len(msg[4]) == NUM_FORCE:
                    all_sensors = True
        if not all_sensors:
            raise GloveError(f"No data with all 16 channels and 5 force sensors from {self.port}. "
                         "Is xiao_sensor_hub.ino (firmware 1.1 or newer) running on the XIAO?")

    def settings(self):
        """The XIAO's current settings, {"HZ": 200, "AVG": 8, ...} (see BOARD_SETTINGS)."""
        return self.apply_settings({})

    def apply_settings(self, settings):
        """Sends {"HZ": 100, ...} to the XIAO, checks it took them and returns all its settings.
        The XIAO forgets them when it is unplugged."""
        names = [name for name, *_ in BOARD_SETTINGS]
        unknown = set(settings) - set(names)
        if unknown:
            raise GloveError(f"Unknown board setting {', '.join(sorted(unknown))} (known: {', '.join(names)})")
        wanted = {name: int(value) for name, value in settings.items()}
        for name, value in wanted.items():
            self.send(f"{name} {value}")
        self.send("INFO")
        # every change is answered with an $INFO line; wait for one that shows all of them
        current, errors, end = None, [], time.time() + 2.0
        while time.time() < end:
            for line in self._lines():
                msg = parse_line(line)
                if msg and msg[0] == "ERR":
                    errors.append(",".join(msg[1]))
                elif msg and msg[0] == "INFO" and len(msg[1]) >= 11:
                    self.info = msg[1]
                    current = {name: int(msg[1][field]) for name, field, *_ in BOARD_SETTINGS}
            if current and all(current[name] == value for name, value in wanted.items()):
                return current
        if current is None:
            raise GloveError(f"The XIAO on {self.port} didn't answer the settings commands.")
        wrong = [f"{name} {value} (it has {current[name]})" for name, value in wanted.items() if current[name] != value]
        raise GloveError(f"The XIAO didn't take {', '.join(wrong)}" + (f": {'; '.join(errors)}" if errors else ""))

    def rate(self, seconds=1.0):
        """(sweeps per second the XIAO sends, lines lost on the way), measured over `seconds`."""
        packets = self.collect(seconds)
        if len(packets) < 2:
            return 0.0, 0
        sweeps = (packets[-1][0] - packets[0][0]) & 0xFFFFFFFF
        span_us = (packets[-1][1] - packets[0][1]) & 0xFFFFFFFF
        return (sweeps * 1e6 / span_us if span_us else 0.0), max(0, sweeps + 1 - len(packets))

    def flush(self):
        """Drops everything received so far, so the next packet is fresh."""
        self.ser.reset_input_buffer()
        self._buf = b""

    def latest(self, timeout=1.0):
        """Returns the newest packet, waiting for one if none is pending."""
        end = time.time() + timeout
        newest = None
        while True:
            for line in self._lines():
                msg = parse_line(line)
                if msg and msg[0] == "DAT":
                    newest = msg[1:]
            if newest or time.time() > end:
                break
        if newest is None:
            raise GloveError("No data from the XIAO for %.1f s." % timeout)
        return newest

    def collect(self, seconds):
        """Returns all packets (seq, t_us, {channel: raw}, [force raws]) received during the next `seconds`."""
        self.flush()
        out, end = [], time.time() + seconds
        while time.time() < end:
            for line in self._lines():
                msg = parse_line(line)
                if msg and msg[0] == "DAT":
                    out.append(msg[1:])
        if not out:
            raise GloveError("No data from the XIAO for %.1f s." % seconds)
        return out


# ---- conversion ----

def joint_angle(cal, raw):
    """Turns a raw reading into an ORCA angle in degrees, clamped to the joint's range.

    See the module docstring for the modes. Files without a "mode" were written before
    "encoder" existed and use "stretch".
    """
    lo, hi = cal["rom"]
    mode = cal.get("mode", "stretch")
    if mode == "fixed":
        return cal["angle"]
    if mode == "zero" and "direction" in cal:  # quick calibration: one pose, direction from the CAD
        angle = cal["zero_angle"] + cal["direction"] * (raw - cal["raw_zero"]) * cal["deg_per_count"]
        return round(min(max(angle, lo), hi), 2)
    ext, flex = cal["raw_extend"], cal["raw_flex"]
    direction = 1 if flex >= ext else -1
    frac = (raw - ext) / (flex - ext) if flex != ext else 0.0
    if mode == "encoder":
        angle = (lo + hi) / 2 + direction * (raw - (ext + flex) / 2) * cal["deg_per_count"]
    elif mode == "zero":
        angle = cal["zero_angle"] + direction * (raw - cal["raw_zero"]) * cal["deg_per_count"]
    elif mode == "stops":
        stop_ext, stop_flex = cal["stops"]
        angle = stop_ext + frac * (stop_flex - stop_ext)
    else:
        angle = lo + frac * (hi - lo)
    return round(min(max(angle, lo), hi), 2)


def resolve_nose(cal, nose_reading):
    """A "nose" joint is a "zero" joint whose zero is the file's nose_reading. Without one
    it falls back to the encoder mapping."""
    if cal.get("mode") != "nose":
        return cal
    if nose_reading is None:
        return dict(cal, mode="encoder")
    return dict(cal, mode="zero", raw_zero=nose_reading)


def force_value(cal, raw):
    return round(max(0.0, raw - cal["offset"]), 1)


class Converter:
    def __init__(self, calibration):
        nose = calibration.get("nose_reading")
        available = {name: c for name, c in calibration["joints"].items() if c.get("available")}
        # joints that would use the nose reading but have none yet
        self.missing_nose = [name for name, c in available.items() if c.get("mode") == "nose" and nose is None]
        self.joints = {name: resolve_nose(c, nose) for name, c in available.items()}
        self.forces = {name: c for name, c in calibration["forces"].items() if c.get("available")}

    def convert(self, rot, frc):
        joints = {name: joint_angle(c, rot.get(c["channel"])) for name, c in self.joints.items()
                  if c.get("mode") == "fixed" or c["channel"] in rot}
        forces = {name: force_value(c, frc[c["index"]]) for name, c in self.forces.items()
                  if c["index"] < len(frc)}
        return joints, forces


def check_channels(calibration, path):
    """Refuses a calibration made for a different mux order (files from before the thumb moved to C0-C3)."""
    wrong = [j for j, c in calibration.get("joints", {}).items()
             if c.get("available") and JOINT_CHANNELS.get(c.get("channel")) != j]
    if wrong:
        raise GloveError(f"{path} was made for a different mux order ({', '.join(wrong)} on other channels). "
                         "Run calibrate_glove.py again for all fingers.")


def load_calibration(path=DEFAULT_CALIBRATION):
    if not os.path.exists(path):
        raise GloveError(f"No calibration file at {path}. Run calibrate_glove.py first.")
    with open(path) as f:
        calibration = json.load(f)
    check_channels(calibration, path)
    calibration.setdefault("joints", {})
    calibration.setdefault("forces", {})
    return calibration


class Glove:
    """Hub + calibration in one: read() returns (joints, forces) for the newest sample."""

    def __init__(self, calibration_path=DEFAULT_CALIBRATION, port=None):
        calibration = load_calibration(calibration_path)
        self.converter = Converter(calibration)
        self.hub = GloveHub(port)
        if calibration.get("board"):  # the XIAO forgets its settings when unplugged
            self.hub.apply_settings(calibration["board"])

    def read(self):
        _, _, rot, frc = self.hub.latest()
        return self.converter.convert(rot, frc)

    def close(self):
        self.hub.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


def main():
    parser = argparse.ArgumentParser(description="Stream glove readings as ORCA v2 joint angles (JSON lines).")
    parser.add_argument("--port", help="serial port of the XIAO (default: find it automatically)")
    parser.add_argument("--calibration", default=DEFAULT_CALIBRATION, help="calibration file from calibrate_glove.py")
    parser.add_argument("--hz", type=float, default=30.0, help="lines printed per second (default 30)")
    args = parser.parse_args()

    try:
        with Glove(args.calibration, args.port) as glove:
            if glove.converter.missing_nose:
                print(f"Note: no nose_reading in {args.calibration} yet, so "
                      f"{', '.join(glove.converter.missing_nose)} use the encoder mapping (centered in "
                      "ORCA's range). Run calibrate_glove.py again to give the thumb its zeros.",
                      file=sys.stderr)
            period = 1.0 / args.hz
            while True:
                start = time.time()
                joints, forces = glove.read()
                print(json.dumps({"t": round(start, 3), "joints": joints, "forces": forces}), flush=True)
                time.sleep(max(0.0, period - (time.time() - start)))
    except GloveError as e:
        print(e, file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 0


if __name__ == "__main__":
    sys.exit(main())

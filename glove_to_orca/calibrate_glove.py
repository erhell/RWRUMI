"""Glove calibration for ORCA v2 teleoperation (glove v9b, Bourns 3382H sensors).

At the start you pick a routine (or pass --routine):

default  Only what the CAD can't know is measured:
  1. Finger spread, one finger at a time: point it along its spread encoder (its rod is pressed in at
     any angle, so this zero has to be measured). The force sensors are zeroed at the same time.
  2. Middle and ring MCP (geared): both glove stops, -5 and +68 degrees.
  Every other joint's zero comes from the CAD: with its key's flat facing the encoder's pointed end
  the joint sits at a known ORCA angle (NOSE_ANGLE), and the encoder is assumed to read half its
  range there (NOSE_RAW, 2047.5). Directions as in the quick routine. If a 3382H doesn't read half
  range with its key that way round, those joints are offset by the difference: then use quick.

quick  Three short steps, about a minute:
  1. Hold the hand flat and straight, each finger pointing along its spread encoder. That one
     reading is every finger joint's zero: a straight finger is ORCA 0 at the MCP and PIP, and a
     finger pointing along its spread encoder has a known spread angle (ABD_ALONG_ENCODER). The
     force sensors are zeroed at the same time.
  2. Middle and ring MCP (geared): push both back against the glove's stops, then curl both
     against the other stops. Those map onto -5 and +68 degrees.
  3. Thumb: turn each thumb joint until the flat of its key faces the top of its encoder (the
     pointed end, away from its three pins). There each joint sits at a known ORCA angle
     (THUMB_AT_NOSE: CMC -3.1, abduction 0, MCP +19.4, IP 0).
  From each zero on, the encoder's own scale is used. Which way each encoder turns when its joint
  bends comes from the glove CAD (ENCODER_TURNS). Whether a 3382H's reading rises or falls for that
  turn is taken from the geared MCP stops in step 2 (their direction is known); without middle and
  ring it is kept from the previous file or found with one extra bend. This assumes every encoder
  is wired the same way round. A joint that still moves the wrong way: --flip that_joint.

full   Every joint to both of its ends (fully extended, then fully curled):
  - Most joints trust the encoder's own scale (330 degrees over 0..4095) over the glove's stops:
    the joint keeps the degrees it really turned, and the middle of its travel is placed on the
    middle of the ORCA joint's range. The script asks before accepting a big difference between
    the two. --mapping stretch instead maps the two ends onto the ORCA limits.
  - Middle and ring MCP: the two glove stops map onto -5 and +68 degrees, checked against the
    4 x 73 = 292 degrees the encoder should turn.
  - Finger spread: first point the finger along its spread encoder; that reading is its zero.
  - Thumb: first the flat of the key at the top of the encoder; that reading is its zero.
    For spread and thumb the two ends only give the direction.
  - Force sensors: keep off each one for 3 s.

Board settings: first it shows the XIAO's settings (HZ, AVG, PRESC, SAMP, SETTLE) and the rate it
really reaches, and asks whether to change them. The XIAO forgets them when unplugged, so they are
saved in the calibration file, and this script and glove_to_orca.py send them again on connect.
The number of force sensors (FRC) always stays 5: unused ones are left out by the calibration.

Deactivating joints: before either routine you can name joints or whole fingers to deactivate.
They aren't calibrated, and glove_to_orca.py sends a fixed ORCA angle for them, which you choose.
In the full routine, answering "n" at a joint deactivates it too.

Force sensors: the resting signal plus a small margin becomes the zero offset, so no pressure
reads as 0. Everything is saved to glove_calibration.json, which glove_to_orca.py reads. The XIAO
is never reprogrammed: it always reads every sensor, and this file decides which are used.

Direction conventions follow orca_core: flexion is the top of each joint's range. For the finger
abduction joints flexion is away from the thumb; for the thumb it is toward the fingers.

Usage:
  python calibrate_glove.py                          # asks default, quick or full, and what to deactivate
  python calibrate_glove.py --routine quick
  python calibrate_glove.py --fingers index,thumb    # redo only these, keep the rest from the file
  python calibrate_glove.py --flip thumb_mcp         # default/quick: a joint that moves the wrong way
  python calibrate_glove.py --port COM5
  python calibrate_glove.py --orca-model orcahand-right   # ranges from installed orca_core
  python calibrate_glove.py --encoder-angle 333.3         # Alps RDC506018A sensors instead of Bourns 3382H

Needs: pip install pyserial   (orca_core only for --orca-model / --orca-config)
"""

import argparse
import datetime
import json
import os
import statistics
import sys
import time

from glove_to_orca import (ABD_ALONG_ENCODER, ADC_MAX, BOARD_SETTINGS, CALIBRATION_FORMAT, DEFAULT_CALIBRATION,
                           ENCODER_ANGLE, FORCE_SENSORS, GEARED_MCP, JOINT_CHANNELS, ORCA_V2_ROMS, THUMB_AT_NOSE, Converter,
                           GloveError, GloveHub, load_calibration)

FINGERS = ["thumb", "index", "middle", "ring", "pinky"]
FINGER_LABELS = {"index": "Index finger", "middle": "Middle finger", "ring": "Ring finger",
                 "pinky": "Little finger", "thumb": "Thumb"}
CHANNEL = {joint: ch for ch, joint in JOINT_CHANNELS.items()}
MIN_SPAN = 150      # raw counts (about 12 degrees of sensor rotation) a joint must move
MAX_MISMATCH = 20   # degrees a measured travel may differ from what's expected before asking
FORCE_MARGIN = 10   # raw counts added on top of the resting signal, at least
EDGE = 5            # raw counts from 0 or 4095 that count as the end of the sensor's range
ALONG_ENCODER = "so it points straight along its spread encoder (the encoder's pointed end, away from its three pins)"
FLAT_AT_TOP = "so the flat of its key faces the top of the encoder (the pointed end, away from its three pins)"

# Quick routine: how far the key turns relative to the encoder body, per degree the joint bends
# toward the top of its ORCA range, about the encoder's front axis (the side away from its pins).
# From the CAD: the glove's joint axes matched to orca_core's, the part each encoder sits in and the
# part holding its key. Index and pinky are your v3 fingers (MCP encoder in the proximal phalanx, key
# on the abduction piece), middle and ring are his v9b (geared MCP, meshed from outside, so the pinion
# turns backwards, 4x), the thumb is the v9b thumb. On the K1 thumb the MCP encoder sits the other
# way round: use --flip thumb_mcp with it.
ENCODER_TURNS = {
    "thumb_cmc": +1, "thumb_abd": +1, "thumb_mcp": -1, "thumb_dip": -1,
    "index_abd": +1, "index_mcp": +1, "index_pip": -1,
    "middle_abd": +1, "middle_mcp": -4, "middle_pip": +1,
    "ring_abd": +1, "ring_mcp": -4, "ring_pip": +1,
    "pinky_abd": +1, "pinky_mcp": -1, "pinky_pip": +1,
}
# Quick routine, step 1: ORCA angle of each finger joint with the hand flat and straight.
STRAIGHT_ANGLE = dict(ABD_ALONG_ENCODER, index_mcp=0.0, pinky_mcp=0.0,
                      index_pip=0.0, middle_pip=0.0, ring_pip=0.0, pinky_pip=0.0)
# Default routine: the ORCA angle of each joint (but the spread ones) when its key's flat faces the
# encoder's pointed end, from the CAD (README, "Glove v9b geometry"), and the reading assumed there:
# half the range. Middle and ring PIP: his v9b draws the key's flat 2.7 deg past the point with the
# finger straight, so facing the point the PIP is at -2.7. PIP zeros assume ORCA's straight finger
# is the CAD's (nothing past the PIP axis lines up with an ORCA part).
NOSE_RAW = ADC_MAX / 2
NOSE_ANGLE = dict(THUMB_AT_NOSE, index_mcp=0.3, pinky_mcp=-0.5,
                  index_pip=0.0, middle_pip=-2.7, ring_pip=-2.7, pinky_pip=0.0)
THUMB_WORDS = {"thumb_cmc": "thumb joint 1 (base, CMC)", "thumb_abd": "thumb joint 2 (abduction)",
               "thumb_mcp": "thumb joint 3 (MCP)", "thumb_dip": "thumb joint 4 (tip, IP)"}


# ---- shared helpers ----

def ask(prompt, choices):
    """Asks until the answer is one of `choices` ("" = just Enter). Returns the answer."""
    while True:
        answer = input(prompt).strip().lower()
        if answer in choices:
            return answer
        shown = ", ".join("Enter" if c == "" else c for c in sorted(choices))
        print(f"    Please answer with: {shown}")


def measure(hub, seconds, pick):
    values = [pick(pkt) for pkt in hub.collect(seconds)]
    return statistics.fmean(values), (statistics.pstdev(values) if len(values) > 1 else 0.0)


def load_roms(args):
    if not (args.orca_model or args.orca_config):
        return dict(ORCA_V2_ROMS), "built-in table from orca_core 0.14.0 (v2 shared.yaml)"
    try:
        from orca_core import load_config
    except ImportError:
        raise GloveError("--orca-model and --orca-config need orca_core installed (pip install orca_core).")
    if args.orca_config:
        cfg, source = load_config(config_path=args.orca_config), args.orca_config
    else:
        cfg, source = load_config(model_name=args.orca_model), f"orca_core model {args.orca_model}"
    roms = cfg.get("joint_roms", {})
    missing = [j for j in JOINT_CHANNELS.values() if j not in roms]
    if missing:
        raise GloveError(f"{source} has no range for: {', '.join(missing)}")
    return {j: [float(roms[j][0]), float(roms[j][1])] for j in JOINT_CHANNELS.values()}, source


def finger_of(joint):
    return joint.split("_")[0]


def parse_fingers(text):
    if not text:
        return list(FINGERS)
    names = [n.strip().lower().replace("little", "pinky") for n in text.split(",") if n.strip()]
    bad = [n for n in names if n not in FINGERS]
    if bad:
        raise GloveError(f"Unknown finger: {', '.join(bad)} (use {', '.join(FINGERS)})")
    return names


# ---- deactivated joints ----

def fixed_joint(joint, angle, rom):
    return {"channel": CHANNEL[joint], "available": True, "mode": "fixed", "angle": angle, "rom": rom}


def ask_angle(joint, rom):
    """Asks for the ORCA angle a deactivated joint is held at."""
    while True:
        text = input(f"    {joint}: ORCA angle to hold ({rom[0]:g} to {rom[1]:g} deg, Enter = 0): ").strip()
        try:
            angle = float(text) if text else 0.0
        except ValueError:
            print("    Please type a number of degrees.")
            continue
        if rom[0] <= angle <= rom[1]:
            return angle
        print(f"    That's outside the ORCA's range for {joint}.")


def ask_deactivated(fingers, roms):
    """Asks which joints (of the fingers being calibrated) to deactivate, and the angle for each."""
    allowed = [j for j in JOINT_CHANNELS.values() if finger_of(j) in fingers]
    print("\nDeactivate any joints? They aren't calibrated, and the ORCA holds them at an angle you pick.")
    while True:
        text = input("  Enter = none, or list joints and/or whole fingers (e.g. thumb_dip,pinky): ").strip().lower()
        names = [n.strip().replace("little", "pinky") for n in text.split(",") if n.strip()]
        chosen, bad = [], []
        for name in names:
            group = [j for j in allowed if finger_of(j) == name] if name in FINGERS else [name]
            for j in group:
                if j not in allowed:
                    bad.append(j)
                elif j not in chosen:
                    chosen.append(j)
        if not bad:
            break
        print(f"    Not a joint being calibrated: {', '.join(bad)}. Joints: {', '.join(allowed)}")
    return {j: ask_angle(j, roms[j]) for j in sorted(chosen, key=CHANNEL.get)}


# ---- full routine ----

def joint_mode(joint, mapping):
    """How a joint's readings become ORCA angles in the full routine (see the module docstring)."""
    if joint in GEARED_MCP:
        return "stops"
    if joint in ABD_ALONG_ENCODER or (joint in THUMB_AT_NOSE and mapping == "encoder"):
        return "zero"
    return mapping


def directions(joint, mode):
    """Words for the extended and flexed end of a joint, in ORCA's convention."""
    finger, kind = joint.split("_")
    if finger == "thumb" and kind in ("cmc", "abd"):
        return "fully AWAY from the fingers (thumb opened out)", "fully TOWARD the fingers (across the palm)"
    if kind == "abd":
        return "fully TOWARD the thumb", "fully AWAY from the thumb (spread)"
    if mode == "stops":
        return "fully EXTENDED (bend it back until the glove stops)", "fully CURLED (until the glove stops)"
    return "fully EXTENDED (straight)", "fully CURLED (bent)"


def record(hub, words, hold, pick):
    """Asks for a position and returns its averaged raw reading, or None to deactivate the joint."""
    if ask(f"    Move it {words} and hold. Enter = record, n = deactivate: ", {"", "n"}) == "n":
        return None
    value, sd = measure(hub, hold, pick)
    print(f"      recorded raw {value:.0f} (noise ±{sd:.1f})")
    return value


def calibrate_joint(hub, joint, rom, hold, mapping, deg_per_count):
    """Full routine for one joint. Returns its calibration, or None if it should be deactivated."""
    channel = CHANNEL[joint]
    mode = joint_mode(joint, mapping)
    ext_words, flex_words = directions(joint, mode)
    zero_angle = ABD_ALONG_ENCODER.get(joint, THUMB_AT_NOSE.get(joint))
    pick = lambda pkt: pkt[2][channel]
    print(f"\n  {joint}  (mux C{channel}, ORCA range {rom[0]:g} to {rom[1]:g} deg)")
    while True:
        zero = None
        if mode == "zero":
            zero = record(hub, ALONG_ENCODER if joint in ABD_ALONG_ENCODER else FLAT_AT_TOP, hold, pick)
            if zero is None:
                return None
        ext = record(hub, ext_words, hold, pick)
        if ext is None:
            return None
        flex = record(hub, flex_words, hold, pick)
        if flex is None:
            return None

        span = abs(flex - ext)
        travel, rom_span = span * deg_per_count, rom[1] - rom[0]
        if mode == "stops":
            gear = GEARED_MCP[joint]
            expected = (gear["stops"][1] - gear["stops"][0]) * gear["gear_ratio"]
        problem = None
        if span < MIN_SPAN:
            problem = f"The reading only changed by {span:.0f} of {ADC_MAX}. Is this sensor connected, and did the joint move?"
        elif mode == "encoder" and abs(travel - rom_span) > MAX_MISMATCH:
            problem = (f"The joint turned {travel:.0f} deg, but the ORCA's range is {rom_span:.0f} deg. "
                       "Is the encoder slipping on its shaft, or is this the wrong joint?")
        elif mode == "stops" and abs(travel - expected) > MAX_MISMATCH:
            problem = (f"The encoder turned {travel:.0f} deg, but the geared MCP should turn it {expected:.0f} deg "
                       "between its stops. Did the finger reach both stops? If it did, the gear may be skipping, or "
                       "the encoder's dead zone lies inside the travel (then one end reads 0 or 4095, or the "
                       "reading jumps): mesh the gear a tooth or two further round.")
        elif mode == "zero" and not min(ext, flex) - 20 <= zero <= max(ext, flex) + 20:
            what = "pointing-along-the-encoder" if joint in ABD_ALONG_ENCODER else "key-at-the-top"
            problem = (f"The {what} reading isn't between the two ends. Was it held that way, and did the "
                       "joint move the right way at each end?")
        if problem:
            print("    " + problem)
            answer = ask("    r = redo, a = accept anyway, n = deactivate: ", {"r", "a", "n"})
            if answer == "r":
                continue
            if answer == "n":
                return None
        if min(ext, flex) <= EDGE or max(ext, flex) >= ADC_MAX - EDGE:
            print("    Note: one end sits at the limit of the sensor's range (0 or 4095), so movement "
                  "past it won't register.")

        result = {"channel": channel, "available": True, "mode": mode, "raw_extend": round(ext, 1),
                  "raw_flex": round(flex, 1), "deg_per_count": round(deg_per_count, 6),
                  "travel_deg": round(travel, 1), "rom": rom}
        if mode == "encoder":
            mid = (rom[0] + rom[1]) / 2
            reach_lo, reach_hi = max(rom[0], mid - travel / 2), min(rom[1], mid + travel / 2)
            line = f"    -> turned {travel:.1f} deg (ORCA range {rom_span:.1f}), centered: ORCA {reach_lo:.1f}..{reach_hi:.1f} deg"
            if travel > rom_span:
                line += f", the last {(travel - rom_span) / 2:.1f} deg at each end are clamped"
            print(line)
        elif mode == "zero":
            direction = 1 if flex >= ext else -1
            reach = [zero_angle + direction * (r - zero) * deg_per_count for r in (ext, flex)]
            print(f"    -> zero pose = ORCA {zero_angle:g} deg; the two ends reach {reach[0]:.1f} and {reach[1]:.1f} "
                  f"(ORCA range {rom[0]:g}..{rom[1]:g}, clamped)")
            result.update(raw_zero=round(zero, 1), zero_angle=zero_angle)
        elif mode == "stops":
            print(f"    -> glove stops mapped onto {gear['stops'][0]:g}..{gear['stops'][1]:g} deg "
                  f"(encoder turned {travel:.0f} deg, {expected:.0f} expected from the {gear['gear_ratio']:g}:1 gear)")
            result.update(stops=list(gear["stops"]), gear_ratio=gear["gear_ratio"])
        else:
            print(f"    -> raw {ext:.0f}..{flex:.0f} stretched onto {rom[0]:g}..{rom[1]:g} deg")
        return result


def calibrate_force(hub, finger, pin, index, rest):
    not_available = {"pin": pin, "index": index, "available": False}
    print(f"\n  {FINGER_LABELS[finger]} force sensor ({pin})")
    if ask("    Connected? [Y/n] ", {"", "y", "n"}) == "n":
        return not_available
    ask(f"    Don't touch it. Press Enter, then keep off it for {rest:g} s: ", {""})
    print("    measuring...", flush=True)
    mean, sd = measure(hub, rest, lambda pkt: pkt[3][index])
    offset = mean + max(3 * sd, FORCE_MARGIN)
    print(f"    resting at raw {mean:.0f} (noise ±{sd:.1f}) -> offset {offset:.0f}")
    if mean > ADC_MAX / 2:
        print("    Note: that's high for an untouched sensor. Is something pressing on it, "
              "or is its 10 kOhm pull-down missing?")
    return {"pin": pin, "index": index, "available": True, "rest_mean": round(mean, 1),
            "rest_noise": round(sd, 2), "offset": round(offset, 1)}


def full_routine(hub, todo, fingers, roms, args, deg_per_count):
    """Returns (joints, forces) for the joints in `todo` and the force sensors of `fingers`."""
    joints = {}
    for finger in FINGERS:
        finger_joints = [j for j in todo if finger_of(j) == finger]
        if finger_joints:
            print(f"\n== {FINGER_LABELS[finger]} ==")
        for joint in finger_joints:
            cal = calibrate_joint(hub, joint, roms[joint], args.hold, args.mapping, deg_per_count)
            joints[joint] = cal if cal else fixed_joint(joint, ask_angle(joint, roms[joint]), roms[joint])
    print("\n== Force sensors ==")
    forces = {finger: calibrate_force(hub, finger, pin, index, args.rest)
              for index, (finger, pin) in enumerate(FORCE_SENSORS) if finger in fingers}
    return joints, forces


def counting_direction(joints):
    """Which way the encoders count (for a later quick run), from joints measured at both ends.
    Joints that disagree with the rest are wired the other way round or sit differently from the CAD."""
    votes = {j: (1 if c["raw_flex"] >= c["raw_extend"] else -1) * (1 if ENCODER_TURNS[j] > 0 else -1)
             for j, c in joints.items() if c.get("mode") in ("encoder", "zero", "stops", "stretch")}
    if not votes:
        return None
    sign = 1 if sum(votes.values()) >= 0 else -1
    odd = [j for j, v in votes.items() if v != sign]
    if odd:
        verb = "turns" if len(odd) == 1 else "turn"
        print(f"\n  Note: {', '.join(odd)} {verb} the other way from what the CAD says. That's fine for this routine, "
              f"but the default and quick routines would need --flip {','.join(odd)} (or check the wiring).")
    return sign


# ---- quick routine ----

def hold(hub, seconds, text):
    """Asks for a pose, then returns ({channel: mean}, {channel: noise}, [force means], [force noise])."""
    ask(f"\n{text}\n  Hold it still. Enter = record: ", {""})
    packets = hub.collect(seconds)
    rot = {ch: [p[2][ch] for p in packets] for ch in packets[0][2]}
    frc = list(zip(*[p[3] for p in packets]))
    sd = lambda v: statistics.pstdev(v) if len(v) > 1 else 0.0
    return ({ch: statistics.fmean(v) for ch, v in rot.items()}, {ch: sd(v) for ch, v in rot.items()},
            [statistics.fmean(v) for v in frc], [sd(v) for v in frc])


def zero_joint(joint, raw_zero, zero_angle, direction, deg_per_count, rom, mark=" "):
    lo, hi = rom
    cal = {"channel": CHANNEL[joint], "available": True, "mode": "zero", "raw_zero": round(raw_zero, 1),
           "zero_angle": zero_angle, "direction": direction, "deg_per_count": round(deg_per_count, 6), "rom": rom}
    # where the ORCA limits would sit on the sensor; outside 0..4095 the joint runs into its dead zone
    ends = [raw_zero + direction * (a - zero_angle) / deg_per_count for a in (lo, hi)]
    line = f"  {joint:11s} raw {raw_zero:6.0f}{mark}= ORCA {zero_angle:5.1f} deg"
    if raw_zero <= EDGE or raw_zero >= ADC_MAX - EDGE:
        line += "  <- at the end of the sensor's range: is it connected?"
    elif min(ends) < 0 or max(ends) > ADC_MAX:
        reach = [zero_angle + direction * (r - raw_zero) * deg_per_count for r in (0, ADC_MAX)]
        line += f"  (the sensor's range ends at {min(reach):.0f} and {max(reach):.0f} deg; past that the reading jumps)"
    print(line)
    return cal


def parse_flips(args):
    flips = {j.strip() for j in args.flip.split(",") if j.strip()}
    bad = flips - set(ENCODER_TURNS)
    if bad:
        raise GloveError(f"--flip: unknown joint {', '.join(sorted(bad))} (use names like thumb_mcp)")
    return flips


def geared_step(hub, todo, args, deg_per_count, step):
    """Both stops of the geared MCPs being calibrated.
    Returns ({joint: (raw_extend, raw_flex, travel_deg)}, [joints to deactivate])."""
    geared = [j for j in GEARED_MCP if j in todo]
    stops, dropped = {}, []
    while geared:
        words = " and ".join(finger_of(j) for j in geared) + (" fingers" if len(geared) > 1 else " finger")
        them = "them" if len(geared) > 1 else "it"
        if not stops:
            print(f"\nStep {next(step)}. Geared knuckles.")
        ext = hold(hub, args.hold, f"  Push the {words} back at the knuckle until the glove stops {them}.")[0]
        flex = hold(hub, args.hold, f"  Now curl the {words} at the knuckle until the glove stops {them}.")[0]
        problems = []
        for joint in geared:
            ch, gear = CHANNEL[joint], GEARED_MCP[joint]
            travel = abs(flex[ch] - ext[ch]) * deg_per_count
            expected = (gear["stops"][1] - gear["stops"][0]) * gear["gear_ratio"]
            stops[joint] = (ext[ch], flex[ch], travel)
            print(f"  {joint}: the encoder turned {travel:.0f} deg ({expected:.0f} expected from the "
                  f"{gear['gear_ratio']:g}:1 gear)")
            if abs(travel - expected) > MAX_MISMATCH:
                problems.append(joint)
        if not problems:
            break
        print("  That's off. Did the finger reach both stops? If it did, the gear may skip, or the encoder's dead\n"
              "  zone lies inside the travel (one end reads 0 or 4095): mesh the gear a tooth or two further round.")
        answer = ask("  r = redo, a = accept anyway, n = deactivate those: ", {"r", "a", "n"})
        if answer == "a":
            break
        if answer == "n":
            for joint in problems:
                del stops[joint]
                dropped.append(joint)
            break
    return stops, dropped


def counting_sign(stops, old_sign, hub, todo, args, deg_per_count, reference):
    """Which way the 3382H counts: from the geared MCP stops (flexing turns their pinion backwards),
    else kept from the previous file, else from one extra bend compared with `reference` (joint -> raw)."""
    votes = {j: (1 if f >= e else -1) * (1 if ENCODER_TURNS[j] > 0 else -1) for j, (e, f, _) in stops.items()}
    if len(set(votes.values())) > 1:
        print("  Note: middle and ring disagree on which way the encoders count, so one of them is wired the\n"
              "  other way round. Using the middle finger's; check the ring MCP's cable.")
    sign = votes.get("middle_mcp", votes.get("ring_mcp"))
    if sign is None and old_sign in (1, -1):
        print("\n  Counting direction of the encoders: kept from the previous calibration.")
        return old_sign
    if sign is None:  # no geared MCP: one more bend tells the counting direction
        for joint, words in [("index_mcp", "index finger"), ("pinky_mcp", "little finger"),
                             ("thumb_mcp", "thumb at joint 3 (MCP)")]:
            if joint not in todo or joint not in reference:
                continue
            ref = reference[joint]
            bent = hold(hub, args.hold, f"One more: curl the {words} a good way (bend it at the knuckle).")[0]
            if abs(bent[CHANNEL[joint]] - ref) * deg_per_count < 10:
                raise GloveError(f"{joint} barely moved, so the counting direction is still unknown. Run again.")
            sign = (1 if bent[CHANNEL[joint]] > ref else -1) * (1 if ENCODER_TURNS[joint] > 0 else -1)
            break
    if sign is None:
        raise GloveError("No MCP is being calibrated, so the encoders' counting direction can't be told. "
                         "Include a finger, or use --routine full.")
    return sign


def turn_direction(joint, sign, flips):
    """+1 if the joint's reading rises as it bends toward the top of its ORCA range."""
    return sign * (1 if ENCODER_TURNS[joint] > 0 else -1) * (-1 if joint in flips else 1)


def geared_entry(joint, stops, flips, deg_per_count, rom):
    ext, flex, travel = stops[joint]
    if joint in flips:
        ext, flex = flex, ext
    gear = GEARED_MCP[joint]
    print(f"  {joint:11s} stops raw {ext:.0f} / {flex:.0f} = ORCA {gear['stops'][0]:g} / {gear['stops'][1]:g} deg")
    return {"channel": CHANNEL[joint], "available": True, "mode": "stops", "raw_extend": round(ext, 1),
            "raw_flex": round(flex, 1), "stops": list(gear["stops"]), "gear_ratio": gear["gear_ratio"],
            "deg_per_count": round(deg_per_count, 6), "travel_deg": round(travel, 1), "rom": rom}


def force_offsets(fingers, frc, frc_noise):
    """Zero offsets of the force sensors of `fingers`, from readings taken with the fingertips free."""
    forces = {}
    for index, (finger, pin) in enumerate(FORCE_SENSORS):
        if finger not in fingers:
            continue
        offset = frc[index] + max(3 * frc_noise[index], FORCE_MARGIN)
        forces[finger] = {"pin": pin, "index": index, "available": True, "rest_mean": round(frc[index], 1),
                          "rest_noise": round(frc_noise[index], 2), "offset": round(offset, 1)}
        if frc[index] > ADC_MAX / 2:
            print(f"  Note: the {finger} force sensor rests high (raw {frc[index]:.0f}). Was something pressing on it?")
    return forces


def quick_routine(hub, todo, fingers, roms, args, deg_per_count, old_sign):
    """Returns (joints, forces, encoder_sign) for the joints in `todo` and the force sensors of `fingers`."""
    flips = parse_flips(args)
    step = iter(range(1, 6))
    straight, noise, frc, frc_noise = hold(
        hub, args.rest,
        f"Step {next(step)}. Hold the hand flat and straight: fingers straight and side by side, each pointing\n"
        "  straight along its spread encoder (the encoder's pointed end, away from its three pins).\n"
        "  Keep the fingertips and the thumb tip off anything (this zeroes the force sensors too).")
    stops, dropped = geared_step(hub, todo, args, deg_per_count, step)

    thumb = {}
    thumb_joints = [j for j in THUMB_WORDS if j in todo]
    if thumb_joints:
        print(f"\nStep {next(step)}. Thumb, one joint at a time: turn it so the flat of its key faces the top of\n"
              "  its encoder (the pointed end, away from its three pins). The other thumb joints don't matter.")
        for joint in thumb_joints:
            words = THUMB_WORDS[joint]
            thumb[joint] = hold(hub, args.hold, f"  {words[0].upper() + words[1:]}: flat of the key at the top.")[0][CHANNEL[joint]]

    reference = dict(thumb, index_mcp=straight[CHANNEL["index_mcp"]], pinky_mcp=straight[CHANNEL["pinky_mcp"]])
    sign = counting_sign(stops, old_sign, hub, todo, args, deg_per_count, reference)

    print("\nResult (raw reading of each zero pose and its ORCA angle):")
    joints = {}
    for joint in sorted(todo, key=CHANNEL.get):
        ch, rom = CHANNEL[joint], roms[joint]
        direction = turn_direction(joint, sign, flips)
        if joint in dropped:
            print(f"  {joint:11s} deactivated:")
            joints[joint] = fixed_joint(joint, ask_angle(joint, rom), rom)
        elif joint in GEARED_MCP:
            joints[joint] = cal = geared_entry(joint, stops, flips, deg_per_count, rom)
            (s0, s1), ext, flex = cal["stops"], cal["raw_extend"], cal["raw_flex"]
            if flex != ext:
                at_straight = s0 + (straight[ch] - ext) / (flex - ext) * (s1 - s0)
                print(f"              the straight hand reads {at_straight:.1f} deg (about 0 expected)".replace("-0.0", "0.0"))
        elif joint in thumb:
            joints[joint] = zero_joint(joint, thumb[joint], THUMB_AT_NOSE[joint], direction, deg_per_count, rom)
        else:
            joints[joint] = zero_joint(joint, straight[ch], STRAIGHT_ANGLE[joint], direction, deg_per_count, rom)
            if noise[ch] > 15:
                print(f"    Note: {joint} was noisy in step 1 (±{noise[ch]:.0f}). Was the hand still?")
    return joints, force_offsets(fingers, frc, frc_noise), sign


# ---- default routine ----

def default_routine(hub, todo, fingers, roms, args, deg_per_count, old_sign):
    """Only the spread joints and the geared MCP stops are measured; every other joint's zero comes
    from the CAD (NOSE_ANGLE at NOSE_RAW). Returns (joints, forces, encoder_sign)."""
    flips = parse_flips(args)
    step = iter(range(1, 6))
    spread = [j for j in ABD_ALONG_ENCODER if j in todo]
    along = {}
    if spread:
        print(f"\nStep {next(step)}. Finger spread, one finger at a time: point that finger straight along its\n"
              "  spread encoder (the encoder's pointed end, away from its three pins); the other fingers don't matter.\n"
              "  Keep all fingertips and the thumb tip off anything: the first one also zeroes the force sensors.")
        for k, joint in enumerate(spread):
            raw, _, frc_k, noise_k = hold(hub, args.rest if k == 0 else args.hold,
                                          f"  {FINGER_LABELS[finger_of(joint)]}: along its spread encoder.")
            along[joint] = raw[CHANNEL[joint]]
            if k == 0:
                frc, frc_noise = frc_k, noise_k
    else:
        _, _, frc, frc_noise = hold(hub, args.rest, f"Step {next(step)}. Keep the fingertips and the thumb tip off anything "
                                                    "(this zeroes the force sensors).")
    stops, dropped = geared_step(hub, todo, args, deg_per_count, step)
    reference = {j: NOSE_RAW for j in ("index_mcp", "pinky_mcp", "thumb_mcp")}
    sign = counting_sign(stops, old_sign, hub, todo, args, deg_per_count, reference)

    print(f"\nResult (raw reading of each zero pose and its ORCA angle; * = from the CAD, assuming the key's flat\n"
          f"facing the encoder's point reads half the range, {NOSE_RAW:g}):")
    joints = {}
    for joint in sorted(todo, key=CHANNEL.get):
        rom = roms[joint]
        direction = turn_direction(joint, sign, flips)
        if joint in dropped:
            print(f"  {joint:11s} deactivated:")
            joints[joint] = fixed_joint(joint, ask_angle(joint, rom), rom)
        elif joint in GEARED_MCP:
            joints[joint] = geared_entry(joint, stops, flips, deg_per_count, rom)
        elif joint in along:
            joints[joint] = zero_joint(joint, along[joint], ABD_ALONG_ENCODER[joint], direction, deg_per_count, rom)
        else:
            joints[joint] = zero_joint(joint, NOSE_RAW, NOSE_ANGLE[joint], direction, deg_per_count, rom, mark="*")
    return joints, force_offsets(fingers, frc, frc_noise), sign


# ---- board settings ----

def describe_board(settings, rate, lost=0):
    text = "  ".join(f"{name} {settings[name]}" for name, *_ in BOARD_SETTINGS)
    return f"{text}  ->  {rate:.0f} lines/s" + (f" ({lost} lost on the way)" if lost else "")


def ask_setting(name, lo, hi, words, current):
    while True:
        text = input(f"  {name}: {words}\n    {lo}..{hi}, Enter = {current}: ").strip()
        if not text:
            return current
        try:
            value = int(text)
        except ValueError:
            print("    Please type a whole number.")
            continue
        if lo <= value <= hi:
            return value
        print(f"    {name} must be {lo}..{hi}.")


def board_step(hub, saved):
    """Sets the XIAO to the settings saved in the calibration file (it forgets them when unplugged)
    and offers to change them. Returns the settings in use, which go into the new file."""
    current = hub.apply_settings(saved) if saved else hub.settings()
    source = "from the calibration file" if saved else "on the XIAO now"
    print(f"\nBoard settings ({source}):\n  {describe_board(current, *hub.rate())}")
    if ask("Change the board's settings? Enter = no, y = yes: ", {"", "y", "n"}) != "y":
        return current
    while True:
        new = {name: ask_setting(name, lo, hi, words, current[name]) for name, _, lo, hi, words in BOARD_SETTINGS}
        current = hub.apply_settings(new)
        rate, lost = hub.rate()
        print(f"\n  Now: {describe_board(current, rate, lost)}")
        if current["HZ"] and rate < 0.9 * current["HZ"]:
            print(f"  The XIAO can't sweep {current['HZ']} times a second with these settings, so it runs as fast as\n"
                  "  it can. Lower AVG, SAMP, SETTLE or PRESC make a sweep quicker.")
        if lost:
            print("  Lines were lost between the XIAO and this computer: the computer can't keep up. Lower HZ.")
        if ask("  Enter = keep these, c = change again: ", {"", "c"}) == "":
            return current


# ---- main ----

def live_preview(hub, calibration):
    converter = Converter(calibration)
    print("\nLive ORCA angles in degrees (Ctrl+C to stop):")
    try:
        while True:
            _, _, rot, frc = hub.latest()
            joints, forces = converter.convert(rot, frc)
            parts = [f"{name} {angle:6.1f}" for name, angle in joints.items()]
            parts += [f"F_{name} {value:5.0f}" for name, value in forces.items()]
            print("  " + " | ".join(parts), flush=True)
            time.sleep(0.2)
    except KeyboardInterrupt:
        print()


def main():
    parser = argparse.ArgumentParser(description="Calibrate the glove's joint and force sensors for the ORCA v2 hand.")
    parser.add_argument("--routine", choices=["default", "quick", "full"],
                        help="skip the question: default (spread + geared stops, rest from the CAD), quick (3 steps) "
                             "or full (every joint to both ends)")
    parser.add_argument("--port", help="serial port of the XIAO (default: find it automatically)")
    parser.add_argument("--output", default=DEFAULT_CALIBRATION, help="calibration file to write")
    parser.add_argument("--fingers", help="only calibrate these, e.g. index,thumb (others are kept from the file)")
    parser.add_argument("--flip", default="", help="default and quick routines: joints that move the wrong way, e.g. thumb_mcp,index_pip")
    parser.add_argument("--hold", type=float, default=1.0, help="seconds to average each pose")
    parser.add_argument("--rest", type=float, default=3.0, help="seconds to average untouched force sensors (default: the first spread pose, quick: the straight hand)")
    parser.add_argument("--orca-model", help="take joint ranges from this orca_core model, e.g. orcahand-right")
    parser.add_argument("--orca-config", help="take joint ranges from this ORCA config.yaml")
    parser.add_argument("--mapping", choices=["encoder", "stretch"], default="encoder",
                        help="full routine. encoder (default): keep the degrees each joint really turns, centered in "
                             "the ORCA range; stretch: map the glove's ends onto the ORCA limits. Geared MCPs and "
                             "finger spread always use their own mapping, the thumb its zeros unless stretch.")
    parser.add_argument("--encoder-angle", type=float, default=ENCODER_ANGLE,
                        help=f"sensor electrical angle over 0..{ADC_MAX} in degrees (default {ENCODER_ANGLE:g}, Bourns 3382H)")
    args = parser.parse_args()
    deg_per_count = args.encoder_angle / ADC_MAX

    saved = False
    try:
        fingers = parse_fingers(args.fingers)
        roms, rom_source = load_roms(args)
        old = {"joints": {}, "forces": {}}
        if args.fingers and os.path.exists(args.output):
            old = load_calibration(args.output)

        saved_board = None
        if os.path.exists(args.output):
            try:
                saved_board = load_calibration(args.output).get("board")
            except (GloveError, ValueError):
                pass

        hub = GloveHub(args.port)
        print(f"Connected to the XIAO on {hub.port} (firmware {hub.firmware}), reading all 16 joints and 5 force sensors.")
        print(f"ORCA ranges of motion: {rom_source}")
        if args.fingers:
            print(f"Calibrating {', '.join(fingers)}; the other fingers are kept from {args.output}.")
        board = board_step(hub, saved_board)

        routine = args.routine
        if routine is None:
            print("\nWhich calibration?\n"
                  "  1 = default: point each finger along its spread encoder and push middle and ring to their\n"
                  "      stops; every other joint's zero comes from the CAD (fastest)\n"
                  "  2 = quick: hold the hand straight, push middle and ring to their stops, and set each thumb\n"
                  "      joint with its key's flat at the top (about a minute)\n"
                  "  3 = full: move every joint to both of its ends, then zero each force sensor")
            routine = {"": "default", "1": "default", "2": "quick", "3": "full"}[ask("Enter = 1, or 2, 3: ", {"", "1", "2", "3"})]
        print(f"Routine: {routine}")

        deactivated = ask_deactivated(fingers, roms)
        todo = [j for j in JOINT_CHANNELS.values() if finger_of(j) in fingers and j not in deactivated]
        if routine == "full":
            for joint, gear in GEARED_MCP.items():
                if joint in todo:
                    print(f"  {joint} (geared): the glove's stops are {gear['stops'][0]:g} and {gear['stops'][1]:g} deg.")
            print("  Finger spread: point the finger along its spread encoder first; thumb: its key's flat at the top first.")
            print("For each joint, move it to the position asked for, keep it still, and press Enter.")
            new_joints, new_forces = full_routine(hub, todo, fingers, roms, args, deg_per_count)
            sign = counting_direction(new_joints) or old.get("encoder_sign")
        else:
            run = quick_routine if routine == "quick" else default_routine
            new_joints, new_forces, sign = run(hub, todo, fingers, roms, args, deg_per_count, old.get("encoder_sign"))
        new_joints.update({j: fixed_joint(j, a, roms[j]) for j, a in deactivated.items()})

        joints, forces = {}, {}
        for ch, joint in JOINT_CHANNELS.items():
            joints[joint] = new_joints.get(joint) or old["joints"].get(joint, {"channel": ch, "available": False})
        for index, (finger, pin) in enumerate(FORCE_SENSORS):
            forces[finger] = new_forces.get(finger) or old["forces"].get(finger, {"pin": pin, "index": index, "available": False})

        calibration = {
            "format": CALIBRATION_FORMAT,
            "created": datetime.datetime.now().isoformat(timespec="seconds"),
            "routine": routine,
            "orca_rom_source": rom_source,
            "xiao_firmware": hub.firmware,
            "board": board,
            "joints": joints,
            "forces": forces,
        }
        if sign in (1, -1):
            calibration["encoder_sign"] = sign
        if os.path.exists(args.output):
            os.replace(args.output, args.output + ".bak")
        with open(args.output, "w") as f:
            json.dump(calibration, f, indent=2)
        saved = True

        live = [j for j, c in joints.items() if c["available"] and c.get("mode") != "fixed"]
        fixed = [f"{j} {c['angle']:g}" for j, c in joints.items() if c["available"] and c.get("mode") == "fixed"]
        off = [j for j, c in joints.items() if not c["available"]]
        used_forces = [n for n, c in forces.items() if c["available"]]
        print(f"\nSaved {args.output}")
        print(f"  joints following the glove ({len(live)}): {', '.join(live) or 'none'}")
        print(f"  deactivated, held at a fixed ORCA angle ({len(fixed)}): {', '.join(fixed) or 'none'}")
        if off:
            print(f"  not sent to the ORCA ({len(off)}): {', '.join(off)}")
        print(f"  force sensors in use ({len(used_forces)}): {', '.join(used_forces) or 'none'}")

        if ask("\nShow live ORCA angles now? [y/N] ", {"", "y", "n"}) == "y":
            live_preview(hub, calibration)
        hub.close()
    except GloveError as e:
        print(e, file=sys.stderr)
        return 1
    except (KeyboardInterrupt, EOFError):
        print("\nStopped." if saved else "\nStopped. Nothing was saved.")
        return 0 if saved else 1
    return 0


if __name__ == "__main__":
    sys.exit(main())

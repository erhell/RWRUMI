# Live 3D view of the glove (Glove_v9e)

Your glove's CAD (`Glove_v9e.stp`) in a browser, moving live with the encoders, with the ORCA v2 hand
next to it, driven by the same angles.

## Run it

Put this folder next to `orca_glove` (it is already there in `rotary-sensors/`), so it can reuse
`orca_glove/glove_to_orca.py` and your `orca_glove/glove_calibration.json`.

```
pip install pyserial                 # already installed if you ran calibrate_glove.py
cd rotary-sensors/hand_viewer
python hand_live.py --demo           # no glove: a made-up motion, to check the viewer works
python hand_live.py                  # glove on USB (XIAO found automatically)
python hand_live.py --port COM5      # or name the port yourself
```

The browser opens at http://localhost:8765. No internet needed: three.js is included in `web/lib`.
Ctrl+C stops it. Close the HTML test page or anything else that has the XIAO's port open first,
because only one program can hold the port.

Options: `--calibration path.json`, `--hz 60` (samples sent to the page), `--http 8765` (page port),
`--no-browser`.

## What you see

- **Status line**: live port and rate, demo, or the error (no calibration file, port busy, unplugged; it retries every 2 s).
- **Joints**: orca_core degrees from `glove_to_orca.py`, each on a bar spanning ORCA's range (tick = 0°).
  Joints marked not available in the calibration are greyed out and stay in the CAD pose.
- **Force sensors**: counts above the rest offset (full bar = 1000).
- **Show**: glove, camera arm (off by default), and the ORCA v2 hand: next to the glove (default, 175 mm
  toward the pinky side), on top of the glove as a see-through ghost, or hidden.
- **Pose by hand with the sliders**: ignore the glove and set each joint yourself. "CAD pose" resets the sliders.
- Mouse: drag to orbit, right-drag to pan, wheel to zoom. Buttons for 3/4, back, side and palm views.

## How the model is driven

- The stream is exactly what `glove_to_orca.py` gives: the same serial protocol (`$DAT` lines,
  firmware 1.1/1.2), the same calibration file and modes (encoder, stops, zero, nose). Nothing new
  to calibrate. If the hand moves wrong on screen, it would move wrong on the ORCA too.
- The STEP is split into 19 rigid links: palm, and for each finger the spread link, proximal link and
  distal link, the middle/ring pinions, and the thumb's TP, AP, PP and DP (101 parts, every one assigned).
- Each joint turns about the axis of its own 3382H encoder, read from the CAD. The geared middle and ring
  MCPs turn about ORCA's MCP axis (the centre of the arc slots, which the rollers sit on at 46.9 mm),
  and their pinions turn −4× the finger.
- Glove_v9e sits on ORCA v2's kinematics: fitted on the four spread axes and the thumb CMC axis, all
  16 joint axes then match ORCA's within 0.3 mm and 0.14° in the CAD pose. That fit also checks the zeros
  in `orca_glove/README.md`: the CAD is drawn at spread index +4.7, middle +0.2, ring −8.3, pinky −15.9,
  MCP +0.3 (pinky −0.5), PIP 0, thumb CMC −3.1, abduction 0, MCP +19.4, IP 0 (orca_core degrees and
  sign conventions, including orca_core's flipped abduction sign).
- A joint at angle q turns its link by (q − CAD angle) from the CAD pose.

## Files

| Path | What |
|---|---|
| `hand_live.py` | Reads the glove (or `--demo`) and serves the page and a live stream (server-sent events). |
| `web/index.html`, `web/app.js` | The viewer (three.js r170, in `web/lib`). |
| `web/model/glove.glb` | Glove_v9e links, in the CAD frame (mm). |
| `web/model/orca.glb` | ORCA v2 right hand from `orcahand_description`, moved into the glove frame. |
| `web/model/model.json` | Links, joint axes, CAD-pose angles, ORCA ranges. |
| `scripts/` | Build scripts (CadQuery + trimesh) to regenerate the model from a new STEP. |

## New STEP version

If the part names stay the same (`Index_Proximal`, `Middle_MCP_Gear`, `Thumb_3382H_T3`, …), rerun
`scripts/load_v9b.py <step> v9e`, `scripts/tess.py` and `scripts/build_model.py`, then copy
`out/*` into `web/model/`. `build_model.py` stops if a part is not assigned to a link.

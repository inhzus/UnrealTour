"""Blender 5.3 headless script: build Track 3.2A second static sculpted stances for
the 4 FIA operational trackside human figures (0 WPO, 0 skeletal animation, NoCollision).

Reuses the exact Track 3.1 operational-figure coordinate contract:
  - Track-facing front is -Y in Blender (= +Y in UE after FBX import)
  - Seated cleanly at Z = 0.0 (meters -> cm via FBX scale)
  - Baked vertex-color crevice AO in "Col" color layer

Outputs under Saved/Track32AAssets/:
  1. SM_ArchKit_FIA_FlagMarshal_B.fbx   (upright radio-check stance holding furled flag)
  2. SM_ArchKit_FIA_Photographer_B.fbx  (standing telephoto panning stance)
  3. SM_ArchKit_FIA_PitEngineer_B.fbx   (leaning/pointing strategy stance with headset)
  4. SM_ArchKit_FIA_PitCrew_B.fbx       (kneeling wheel-gun ready pit-stop crouch stance)

Run via:
    & 'C:\\Program Files\\Blender Foundation\\Blender 5.3\\blender.exe' -b --factory-startup --python-exit-code 1 -P Tools/Track/BuildTrack32ABlenderAssets.py
"""

from __future__ import annotations

import math
from pathlib import Path
import sys
import bpy
import bmesh
from mathutils import Euler, Matrix, Vector

_TRACK_DIR = str(Path(__file__).resolve().parent)
if _TRACK_DIR not in sys.path:
    sys.path.insert(0, _TRACK_DIR)

# Reuse exact sculpting primitives from Track 3.1 Wave 2 for cohesive silhouettes & AO.
import BuildTrack31Wave2Assets as BaseFig

OUT_DIR = Path(__file__).resolve().parents[2] / "Saved" / "Track32AAssets"
OUT_DIR.mkdir(parents=True, exist_ok=True)
BaseFig.OUT_DIR = OUT_DIR


# ---------------------------------------------------------------------------
# 1. SM_ArchKit_FIA_FlagMarshal_B — Upright Radio-Check Alert Stance
# ---------------------------------------------------------------------------
def build_flag_marshal_b() -> None:
    mesh, bm, ao, uv = BaseFig._new_scene(
        "SM_ArchKit_FIA_FlagMarshal_B",
        ["CrowdPants", "CrowdSkin", "MarshalVest", "DarkSteel", "GalvSteel", "FlagYellow"],
    )
    I = Matrix.Identity(3)
    # Braced split stance facing -Y
    for sx, y_off in ((-1.0, -0.06), (1.0, 0.05)):
        BaseFig._add_ellipsoid(bm, 3, Vector((sx * 0.14, y_off - 0.04, 0.048)), Vector((0.055, 0.11, 0.045)), I, 8, 4, ao, uv, 0.45, 0.72)
        BaseFig._add_capsule(bm, 0, Vector((sx * 0.14, y_off + 0.02, 0.09)), Vector((sx * 0.13, y_off - 0.01, 0.50)), 0.055, 0.068, 8, ao, uv, 0.58, 0.78)
        BaseFig._add_capsule(bm, 0, Vector((sx * 0.13, y_off - 0.01, 0.50)), Vector((sx * 0.10, 0.01, 0.90)), 0.070, 0.085, 8, ao, uv, 0.72, 0.84)

    # Torso + high-vis vest + reflective stripes + shoulder radio mic
    BaseFig._add_ellipsoid(bm, 0, Vector((0.0, 0.01, 0.92)), Vector((0.17, 0.12, 0.10)), I, 10, 5, ao, uv, 0.65, 0.82)
    BaseFig._add_ellipsoid(bm, 2, Vector((0.0, 0.0, 1.22)), Vector((0.20, 0.135, 0.25)), I, 10, 6, ao, uv, 0.70, 0.98)
    BaseFig._add_ellipsoid(bm, 4, Vector((0.0, 0.0, 1.12)), Vector((0.205, 0.140, 0.032)), I, 10, 4, ao, uv, 0.85, 1.0)
    BaseFig._add_ellipsoid(bm, 4, Vector((0.0, 0.0, 1.26)), Vector((0.205, 0.140, 0.030)), I, 10, 4, ao, uv, 0.85, 1.0)
    # Shoulder radio handset
    BaseFig._add_box(bm, 3, Vector((-0.15, -0.13, 1.36)), Vector((0.055, 0.035, 0.095)), I, ao, uv, 0.82, bevel=0.008)

    # Left arm raised to shoulder radio handset
    BaseFig._add_capsule(bm, 2, Vector((-0.21, 0.0, 1.38)), Vector((-0.30, -0.10, 1.20)), 0.054, 0.046, 8, ao, uv)
    BaseFig._add_capsule(bm, 1, Vector((-0.30, -0.10, 1.20)), Vector((-0.18, -0.17, 1.36)), 0.042, 0.036, 8, ao, uv)

    # Right arm lowered holding furled FIA yellow flag resting at side
    BaseFig._add_capsule(bm, 2, Vector((0.21, 0.0, 1.38)), Vector((0.25, -0.05, 1.10)), 0.054, 0.046, 8, ao, uv)
    BaseFig._add_capsule(bm, 1, Vector((0.25, -0.05, 1.10)), Vector((0.22, -0.16, 0.90)), 0.042, 0.036, 8, ao, uv)

    # Furled flag pole angled downward along right side
    BaseFig._add_capsule(bm, 4, Vector((0.20, -0.06, 0.56)), Vector((0.26, -0.34, 1.48)), 0.013, 0.012, 6, ao, uv, 0.80, 0.96)
    BaseFig._add_capsule(bm, 5, Vector((0.23, -0.20, 1.02)), Vector((0.26, -0.34, 1.46)), 0.042, 0.028, 8, ao, uv, 0.78, 0.96)

    # Neck, slightly turned head + FIA marshal cap
    head_rot = Euler((0.0, 0.0, math.radians(-14.0)), "XYZ").to_matrix()
    BaseFig._add_capsule(bm, 1, Vector((0.0, 0.0, 1.46)), Vector((0.0, -0.01, 1.54)), 0.050, 0.048, 8, ao, uv)
    BaseFig._add_ellipsoid(bm, 1, Vector((0.0, -0.01, 1.63)), Vector((0.092, 0.105, 0.112)), head_rot, 10, 6, ao, uv, 0.72, 1.0)
    BaseFig._add_ellipsoid(bm, 3, Vector((0.0, -0.02, 1.69)), Vector((0.102, 0.118, 0.068)), head_rot, 10, 4, ao, uv, 0.76, 1.0)
    BaseFig._add_box(bm, 3, Vector((0.03, -0.13, 1.66)), Vector((0.14, 0.09, 0.014)), head_rot, ao, uv, 0.85)

    BaseFig._finalize_and_export("SM_ArchKit_FIA_FlagMarshal_B", mesh, bm)


# ---------------------------------------------------------------------------
# 2. SM_ArchKit_FIA_Photographer_B — Standing Telephoto Panning Stance
# ---------------------------------------------------------------------------
def build_photographer_b() -> None:
    mesh, bm, ao, uv = BaseFig._new_scene(
        "SM_ArchKit_FIA_Photographer_B",
        ["CrowdPants", "CrowdSkin", "MediaVest", "DarkSteel", "TelephotoWhite"],
    )
    I = Matrix.Identity(3)
    twist = Euler((math.radians(-6.0), 0.0, math.radians(16.0)), "XYZ").to_matrix()

    # Wide stable standing stance for high-speed panning
    for sx, y_off in ((-1.0, -0.08), (1.0, 0.07)):
        BaseFig._add_ellipsoid(bm, 3, Vector((sx * 0.17, y_off - 0.04, 0.046)), Vector((0.055, 0.11, 0.045)), I, 8, 4, ao, uv, 0.46, 0.72)
        BaseFig._add_capsule(bm, 0, Vector((sx * 0.17, y_off + 0.02, 0.09)), Vector((sx * 0.16, y_off - 0.01, 0.50)), 0.056, 0.068, 8, ao, uv, 0.56, 0.76)
        BaseFig._add_capsule(bm, 0, Vector((sx * 0.16, y_off - 0.01, 0.50)), Vector((sx * 0.11, 0.01, 0.90)), 0.070, 0.084, 8, ao, uv, 0.68, 0.82)

    # Torso in FIA green media bib + backpack
    BaseFig._add_ellipsoid(bm, 0, Vector((0.0, 0.01, 0.91)), Vector((0.17, 0.12, 0.10)), I, 10, 5, ao, uv, 0.64, 0.80)
    BaseFig._add_ellipsoid(bm, 2, Vector((0.0, -0.01, 1.21)), Vector((0.195, 0.135, 0.25)), twist, 10, 6, ao, uv, 0.68, 0.96)
    BaseFig._add_box(bm, 3, Vector((-0.04, 0.17, 1.22)), Vector((0.28, 0.16, 0.38)), twist, ao, uv, 0.74, bevel=0.025)

    # Arms raised holding panning 600mm telephoto lens at eye level (angled +16 deg left)
    BaseFig._add_capsule(bm, 2, Vector((-0.20, -0.02, 1.36)), Vector((-0.22, -0.22, 1.32)), 0.052, 0.044, 8, ao, uv)
    BaseFig._add_capsule(bm, 1, Vector((-0.22, -0.22, 1.32)), Vector((-0.12, -0.44, 1.48)), 0.042, 0.036, 8, ao, uv)
    BaseFig._add_capsule(bm, 2, Vector((0.20, 0.0, 1.36)), Vector((0.22, -0.18, 1.34)), 0.052, 0.044, 8, ao, uv)
    BaseFig._add_capsule(bm, 1, Vector((0.22, -0.18, 1.34)), Vector((0.06, -0.28, 1.49)), 0.042, 0.036, 8, ao, uv)

    # Head pressed against camera viewfinder
    BaseFig._add_ellipsoid(bm, 1, Vector((0.0, -0.04, 1.59)), Vector((0.090, 0.104, 0.110)), twist, 10, 6, ao, uv, 0.70, 0.98)
    BaseFig._add_ellipsoid(bm, 3, Vector((0.0, -0.03, 1.65)), Vector((0.100, 0.112, 0.064)), twist, 10, 4, ao, uv, 0.75, 1.0)

    # Pro DSLR + white 600mm lens + matte black hood + monopod
    pan_dir = Vector((-math.sin(math.radians(16.0)), -math.cos(math.radians(16.0)), 0.0))
    cam_pos = Vector((-0.02, -0.24, 1.54))
    BaseFig._add_box(bm, 3, cam_pos, Vector((0.15, 0.10, 0.14)), twist, ao, uv, 0.80, bevel=0.012)
    BaseFig._add_capsule(bm, 4, cam_pos + pan_dir * 0.05, cam_pos + pan_dir * 0.44, 0.048, 0.072, 10, ao, uv, 0.84, 0.98)
    BaseFig._add_capsule(bm, 3, cam_pos + pan_dir * 0.44, cam_pos + pan_dir * 0.58, 0.074, 0.076, 10, ao, uv, 0.78, 0.90)
    mono_xy = cam_pos + pan_dir * 0.24
    BaseFig._add_capsule(bm, 3, Vector((mono_xy.x, mono_xy.y, 0.02)), Vector((mono_xy.x, mono_xy.y, 1.48)), 0.014, 0.016, 6, ao, uv, 0.65, 0.88)

    BaseFig._finalize_and_export("SM_ArchKit_FIA_Photographer_B", mesh, bm)


# ---------------------------------------------------------------------------
# 3. SM_ArchKit_FIA_PitEngineer_B — Pointing Trackside Strategy Stance
# ---------------------------------------------------------------------------
def build_pit_engineer_b() -> None:
    mesh, bm, ao, uv = BaseFig._new_scene(
        "SM_ArchKit_FIA_PitEngineer_B",
        ["CrowdPants", "CrowdSkin", "EngineerJacket", "DarkSteel", "RedAccent", "PitMonitor"],
    )
    I = Matrix.Identity(3)
    lean = Euler((math.radians(-8.0), 0.0, math.radians(-10.0)), "XYZ").to_matrix()

    for sx, y_off in ((-1.0, 0.04), (1.0, -0.05)):
        BaseFig._add_ellipsoid(bm, 3, Vector((sx * 0.13, y_off - 0.04, 0.045)), Vector((0.052, 0.105, 0.044)), I, 8, 4, ao, uv, 0.46, 0.72)
        BaseFig._add_capsule(bm, 0, Vector((sx * 0.13, y_off + 0.02, 0.09)), Vector((sx * 0.12, y_off, 0.49)), 0.052, 0.066, 8, ao, uv, 0.58, 0.78)
        BaseFig._add_capsule(bm, 0, Vector((sx * 0.12, y_off, 0.49)), Vector((sx * 0.10, 0.01, 0.89)), 0.068, 0.082, 8, ao, uv, 0.70, 0.84)

    BaseFig._add_ellipsoid(bm, 0, Vector((0.0, 0.01, 0.91)), Vector((0.165, 0.118, 0.095)), I, 10, 5, ao, uv, 0.66, 0.82)
    BaseFig._add_ellipsoid(bm, 2, Vector((0.0, -0.02, 1.21)), Vector((0.195, 0.132, 0.25)), lean, 10, 6, ao, uv, 0.70, 0.98)
    BaseFig._add_ellipsoid(bm, 4, Vector((0.0, -0.02, 1.38)), Vector((0.202, 0.122, 0.045)), lean, 10, 4, ao, uv, 0.82, 1.0)

    # Left arm cradling telemetry tablet at waist
    BaseFig._add_capsule(bm, 2, Vector((-0.20, -0.02, 1.36)), Vector((-0.24, -0.10, 1.12)), 0.052, 0.044, 8, ao, uv)
    BaseFig._add_capsule(bm, 1, Vector((-0.24, -0.10, 1.12)), Vector((-0.14, -0.26, 1.16)), 0.040, 0.034, 8, ao, uv)
    tab_rot = Euler((math.radians(24.0), 0.0, math.radians(-18.0)), "XYZ").to_matrix()
    BaseFig._add_box(bm, 3, Vector((-0.16, -0.30, 1.17)), Vector((0.25, 0.018, 0.18)), tab_rot, ao, uv, 0.82)
    BaseFig._add_box(bm, 5, Vector((-0.16, -0.29, 1.175)), Vector((0.22, 0.008, 0.15)), tab_rot, ao, uv, 0.98)

    # Right arm extended forward-outward pointing trackside/down pit lane
    BaseFig._add_capsule(bm, 2, Vector((0.20, -0.02, 1.36)), Vector((0.30, -0.22, 1.38)), 0.052, 0.044, 8, ao, uv)
    BaseFig._add_capsule(bm, 1, Vector((0.30, -0.22, 1.38)), Vector((0.38, -0.46, 1.44)), 0.040, 0.032, 8, ao, uv)

    # Head + over-ear pit-wall comms headset + boom mic
    BaseFig._add_capsule(bm, 1, Vector((0.0, -0.02, 1.45)), Vector((0.0, -0.03, 1.53)), 0.048, 0.046, 8, ao, uv)
    BaseFig._add_ellipsoid(bm, 1, Vector((0.0, -0.04, 1.62)), Vector((0.090, 0.102, 0.110)), lean, 10, 6, ao, uv, 0.72, 1.0)
    for sx in (-1.0, 1.0):
        BaseFig._add_ellipsoid(bm, 3, Vector((sx * 0.102, -0.04, 1.62)), Vector((0.028, 0.046, 0.054)), lean, 8, 4, ao, uv, 0.78, 0.95)
    BaseFig._add_capsule(bm, 3, Vector((-0.095, -0.04, 1.66)), Vector((0.0, -0.04, 1.75)), 0.014, 0.014, 6, ao, uv)
    BaseFig._add_capsule(bm, 3, Vector((0.095, -0.04, 1.66)), Vector((0.0, -0.04, 1.75)), 0.014, 0.014, 6, ao, uv)
    BaseFig._add_capsule(bm, 4, Vector((-0.095, -0.07, 1.60)), Vector((-0.01, -0.16, 1.57)), 0.008, 0.008, 6, ao, uv)

    BaseFig._finalize_and_export("SM_ArchKit_FIA_PitEngineer_B", mesh, bm)


# ---------------------------------------------------------------------------
# 4. SM_ArchKit_FIA_PitCrew_B — Kneeling Wheel-Gun Ready Pit-Stop Stance
# ---------------------------------------------------------------------------
def build_pit_crew_b() -> None:
    mesh, bm, ao, uv = BaseFig._new_scene(
        "SM_ArchKit_FIA_PitCrew_B",
        ["PitSuitRed", "WhiteHelmet", "DarkSteel", "GalvSteel"],
    )
    I = Matrix.Identity(3)
    lean = Euler((math.radians(-22.0), 0.0, 0.0), "XYZ").to_matrix()

    # Low one-knee pit-stop mechanic stance (left foot planted forward, right knee down)
    BaseFig._add_ellipsoid(bm, 2, Vector((-0.16, -0.26, 0.048)), Vector((0.056, 0.11, 0.046)), I, 8, 4, ao, uv, 0.45, 0.70)
    BaseFig._add_capsule(bm, 0, Vector((-0.16, -0.22, 0.09)), Vector((-0.17, -0.26, 0.46)), 0.058, 0.072, 8, ao, uv, 0.56, 0.76)
    BaseFig._add_capsule(bm, 0, Vector((-0.17, -0.26, 0.46)), Vector((-0.12, 0.06, 0.58)), 0.074, 0.088, 8, ao, uv, 0.66, 0.80)

    BaseFig._add_ellipsoid(bm, 2, Vector((0.16, 0.28, 0.06)), Vector((0.056, 0.11, 0.05)), I, 8, 4, ao, uv, 0.45, 0.70)
    BaseFig._add_capsule(bm, 0, Vector((0.16, 0.24, 0.08)), Vector((0.15, -0.06, 0.10)), 0.058, 0.070, 8, ao, uv, 0.50, 0.70)
    BaseFig._add_capsule(bm, 0, Vector((0.15, -0.06, 0.10)), Vector((0.12, 0.06, 0.56)), 0.072, 0.086, 8, ao, uv, 0.60, 0.78)

    # Crouched racing-suit torso + waist belt
    BaseFig._add_ellipsoid(bm, 0, Vector((0.0, 0.06, 0.58)), Vector((0.18, 0.13, 0.105)), I, 10, 5, ao, uv, 0.62, 0.80)
    BaseFig._add_ellipsoid(bm, 0, Vector((0.0, -0.04, 0.86)), Vector((0.21, 0.145, 0.25)), lean, 10, 6, ao, uv, 0.68, 0.96)
    BaseFig._add_ellipsoid(bm, 2, Vector((0.0, 0.02, 0.66)), Vector((0.19, 0.14, 0.036)), lean, 10, 4, ao, uv, 0.72, 0.90)

    # Arms braced forward holding pneumatic wheelgun at GT3 wheel-hub height (~0.42 m)
    BaseFig._add_capsule(bm, 0, Vector((-0.22, -0.10, 0.98)), Vector((-0.24, -0.26, 0.72)), 0.056, 0.048, 8, ao, uv)
    BaseFig._add_capsule(bm, 2, Vector((-0.24, -0.26, 0.72)), Vector((-0.06, -0.44, 0.56)), 0.044, 0.038, 8, ao, uv)
    BaseFig._add_capsule(bm, 0, Vector((0.22, -0.10, 0.98)), Vector((0.24, -0.26, 0.74)), 0.056, 0.048, 8, ao, uv)
    BaseFig._add_capsule(bm, 2, Vector((0.24, -0.26, 0.74)), Vector((0.06, -0.42, 0.58)), 0.044, 0.038, 8, ao, uv)

    # Pneumatic wheelgun poised forward + rear air hose stub
    BaseFig._add_capsule(bm, 3, Vector((0.0, -0.36, 0.58)), Vector((0.0, -0.64, 0.55)), 0.038, 0.024, 8, ao, uv, 0.80, 0.96)
    BaseFig._add_capsule(bm, 2, Vector((0.0, -0.42, 0.45)), Vector((0.0, -0.44, 0.58)), 0.020, 0.022, 6, ao, uv)

    # Full-face FIA pit helmet + dark visor
    BaseFig._add_ellipsoid(bm, 1, Vector((0.0, -0.14, 1.20)), Vector((0.128, 0.148, 0.142)), lean, 12, 6, ao, uv, 0.72, 1.0)
    BaseFig._add_ellipsoid(bm, 2, Vector((0.0, -0.235, 1.20)), Vector((0.108, 0.068, 0.052)), lean, 10, 4, ao, uv, 0.76, 0.95)

    BaseFig._finalize_and_export("SM_ArchKit_FIA_PitCrew_B", mesh, bm)


def main() -> None:
    build_flag_marshal_b()
    build_photographer_b()
    build_pit_engineer_b()
    build_pit_crew_b()
    print(f"Track 3.2A second-stance operational figure FBX assets complete in {OUT_DIR}")


if __name__ == "__main__":
    main()

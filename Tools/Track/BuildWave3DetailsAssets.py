"""Build Track 1.0 Wave 3 FIA Safety, Broadcast, Drainage, Timing-Loop & Gravel-Lip Assets.

Uses Tools/Track/Kit/ArchMeshBuilder.py (true beveled watertight solids, H-beams, tubes,
extrusions) and PIL to generate the FIA Corner Number Atlas texture (T1..T19 + PIT).

Coordinate Convention (UE OBJ import maps OBJ (x, y, z) -> UE (x, -y, z)):
  - Front / Track-facing side of EVERY trackside module faces -Y in OBJ (= +Y in UE!).
    * Left side of track (Side = -1): Yaw = TrackYaw       -> +Y faces toward track
    * Right side of track (Side = +1): Yaw = TrackYaw + 180 -> +Y faces toward track
  - Along-track length runs along X; height is Z-up (cm).

Outputs to Saved/Wave3DetailsAssets/*.obj + T_ArchKit_CornerNumbers.png
for Tools/Track/ImportWave3DetailsAssets.py.

Run via:
    python Tools/Track/BuildWave3DetailsAssets.py
"""

from __future__ import annotations

import math
import random
import sys
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT / "Tools" / "Track") not in sys.path:
    sys.path.insert(0, str(ROOT / "Tools" / "Track"))

from Kit.ArchMeshBuilder import (
    BEVEL_CONCRETE_CM,
    BEVEL_STEEL_CM,
    BEVEL_TRIM_CM,
    TECPRO_BLOCK_DEPTH_CM,
    TECPRO_BLOCK_H_CM,
    TECPRO_BLOCK_LEN_CM,
    ArchMeshBuilder,
)

OUT = ROOT / "Saved" / "Wave3DetailsAssets"
OUT.mkdir(parents=True, exist_ok=True)


# ==============================================================================
# 1. Red/White Segmented Molded Tecpro High-Energy Barrier Pair (2.40 m span)
#    Track-facing ribbed side faces -Y in OBJ (= +Y in UE!).
# ==============================================================================
def build_tecpro_barrier() -> ArchMeshBuilder:
    b = ArchMeshBuilder("SM_ArchKit_FIA_TecproBarrier")
    block_l = TECPRO_BLOCK_LEN_CM  # 120 cm
    block_d = TECPRO_BLOCK_DEPTH_CM  # 76 cm
    block_h = TECPRO_BLOCK_H_CM  # 106 cm

    for idx, tmat in enumerate(("TecproRed", "TecproWhite")):
        tx = (idx - 0.5) * block_l
        # Main blow-molded beveled HDPE barrier block
        b.add_beveled_box(tmat, tx, 0.0, block_h * 0.5, block_l - 3.5, block_d, block_h, 4.4)
        # 3 front horizontal energy-absorption compression ribs facing track (-Y in OBJ)
        # Strictly within block_d/2 + 1.8 cm outer envelope -> MaxTecproIntrusionCm == 0.00 cm!
        for rz in (24.0, 52.0, 80.0):
            b.add_beveled_box(tmat, tx, -(block_d * 0.5 + 1.8), rz, block_l - 12.0, 4.8, 10.5, 1.4)
        # Track 3.1 Wave 3: Twin horizontal nylon tie-down cinch straps + galvanized tension buckles
        # recessed flush along front/rear faces (strictly <= block_d/2 + 1.6 cm -> 0.00 cm intrusion!).
        for bz in (36.0, 72.0):
            b.add_beveled_box("DarkSteel", tx, -(block_d * 0.5 + 0.9), bz, block_l - 2.0, 1.8, 4.6, 0.4)
            b.add_beveled_box("DarkSteel", tx, +(block_d * 0.5 + 0.9), bz, block_l - 2.0, 1.8, 4.6, 0.4)
            b.add_beveled_box("GalvSteel", tx, -(block_d * 0.5 + 1.2), bz, 11.0, 2.2, 6.8, 0.5)
        # Top recessed lifting pocket & twin black high-tensile nylon linking straps
        for sx in (tx - 32.0, tx + 32.0):
            b.add_beveled_box("DarkSteel", sx, 0.0, block_h + 0.8, 9.0, block_d + 2.4, 2.6, 0.6)
            b.add_beveled_box("DarkSteel", sx, -(block_d * 0.5 + 1.2), block_h * 0.5, 7.5, 2.6, block_h - 6.0, 0.5)
        # Vertical interlocking knuckle hinge pin & recessed joint collar between blocks
        b.add_tube("GalvSteel", (tx + block_l * 0.5 - 1.5, -18.0, 12.0), (tx + block_l * 0.5 - 1.5, -18.0, block_h - 10.0), 3.4, segs=8)
        b.add_tube("GalvSteel", (tx + block_l * 0.5 - 1.5, +18.0, 12.0), (tx + block_l * 0.5 - 1.5, +18.0, block_h - 10.0), 3.4, segs=8)
        for kz in (26.0, 56.0, 86.0):
            b.add_beveled_box("DarkSteel", tx + block_l * 0.5 - 1.5, 0.0, kz, 4.6, 44.0, 9.0, 0.8)
        # Rear base anchor skid pad
        b.add_beveled_box("RubberPad", tx, 0.0, 3.0, block_l - 8.0, block_d + 6.0, 6.0, 1.0)
    return b


# ==============================================================================
# 2. Upgraded Fully-Equipped FIA Marshal Post (Track-facing front = -Y in OBJ)
# ==============================================================================
def build_fia_marshal_post() -> ArchMeshBuilder:
    b = ArchMeshBuilder("SM_ArchKit_FIA_MarshalPost")
    # Chamfered reinforced concrete station pad (2.90 m x 2.15 m x 16 cm)
    b.add_beveled_box("Concrete", 0.0, 0.0, 8.0, 290.0, 215.0, 16.0, 2.6)
    # Yellow safety perimeter step edge on track-facing side
    b.add_beveled_box("HazardYellow", 0.0, -104.0, 16.2, 286.0, 8.0, 2.2, 0.5)

    # 4 corner galvanized canopy columns + cross-ties
    for px in (-126.0, +126.0):
        for py in (-86.0, +86.0):
            b.add_tube("GalvSteel", (px, py, 16.0), (px, py, 252.0 if py < 0 else 234.0), 4.2, segs=8)
    # Roof perimeter frame + sloped rain/sun canopy + FIA red header fascia
    b.add_beveled_box("RoofMetal", 0.0, 0.0, 248.0, 310.0, 232.0, 12.0, 2.2, pitch_x_deg=-5.8)
    b.add_beveled_box("TecproRed", 0.0, -114.0, 254.0, 314.0, 10.0, 26.0, 1.5)
    # Rear & side translucent wind-break half-walls + waist safety rail
    b.add_beveled_box("Cladding", 0.0, +86.0, 118.0, 252.0, 8.0, 200.0, 1.2)
    for sx in (-126.0, +126.0):
        b.add_beveled_box("Cladding", sx, +18.0, 74.0, 8.0, 134.0, 112.0, 1.2)
        b.add_tube("GalvSteel", (sx, -86.0, 108.0), (sx, +86.0, 108.0), 2.8, segs=6)
    # Front waist-height protective guardrail with central marshal opening
    b.add_tube("GalvSteel", (-126.0, -86.0, 108.0), (-38.0, -86.0, 108.0), 2.8, segs=6)
    b.add_tube("GalvSteel", (+38.0, -86.0, 108.0), (+126.0, -86.0, 108.0), 2.8, segs=6)
    b.add_tube("GalvSteel", (-38.0, -86.0, 16.0), (-38.0, -86.0, 108.0), 2.6, segs=6)
    b.add_tube("GalvSteel", (+38.0, -86.0, 16.0), (+38.0, -86.0, 108.0), 2.6, segs=6)

    # Twin red FIA 6 kg fire extinguishers on steel cradle (left interior)
    b.add_beveled_box("DarkSteel", -82.0, +48.0, 22.0, 62.0, 32.0, 12.0, 1.2)
    for ex in (-96.0, -68.0):
        b.add_tube("TecproRed", (ex, +48.0, 26.0), (ex, +48.0, 88.0), 9.2, segs=10)
        b.add_tube("DarkSteel", (ex, +48.0, 88.0), (ex, +48.0, 100.0), 3.4, segs=6)
        b.add_tube("RubberPad", (ex + 7.0, +44.0, 88.0), (ex + 10.0, +38.0, 48.0), 1.8, segs=6)

    # High-vis yellow FIA flag tube bucket + protruding rolled signal flags (red, yellow, green)
    b.add_tube("HazardYellow", (+76.0, +46.0, 16.0), (+76.0, +46.0, 74.0), 16.5, segs=12)
    b.add_tube("TecproRed", (+70.0, +44.0, 72.0), (+66.0, +40.0, 138.0), 2.4, segs=6)
    b.add_tube("HazardYellow", (+78.0, +50.0, 72.0), (+82.0, +54.0, 142.0), 2.4, segs=6)
    b.add_tube("FlagGreen", (+83.0, +42.0, 72.0), (+89.0, +36.0, 134.0), 2.4, segs=6)

    # Oil-dry absorbent grit drum + track-sweeping broom & shovel leaning against rear cladding
    b.add_tube("GalvSteel", (+24.0, +54.0, 16.0), (+24.0, +54.0, 82.0), 18.0, segs=12)
    b.add_beveled_box("DarkSteel", +24.0, +54.0, 83.0, 34.0, 34.0, 3.5, 0.8)
    # Broom handle + wide brush head
    b.add_tube("HazardYellow", (-22.0, +68.0, 22.0), (-14.0, +78.0, 166.0), 1.8, segs=6)
    b.add_beveled_box("DarkSteel", -23.0, +66.0, 22.0, 42.0, 10.0, 12.0, 1.0)
    # Shovel handle + metal blade
    b.add_tube("GalvSteel", (-40.0, +68.0, 34.0), (-36.0, +78.0, 152.0), 1.8, segs=6)
    b.add_beveled_box("GalvSteel", -40.0, +66.0, 28.0, 22.0, 4.0, 26.0, 0.6)

    # Trackside FIA radio / marshalling junction cabinet + orange flashing-housing beacon dome
    b.add_beveled_box("Cladding", +112.0, -28.0, 132.0, 30.0, 26.0, 52.0, 1.6)
    b.add_beveled_box("DarkSteel", +112.0, -42.0, 134.0, 22.0, 4.0, 38.0, 0.8)
    b.add_tube("SafetyOrange", (+112.0, -28.0, 158.0), (+112.0, -28.0, 174.0), 6.2, segs=8)
    return b


# ==============================================================================
# 3. High-Altitude Cantilever Broadcast TV Camera Tower (Front lens = -Y in OBJ)
# ==============================================================================
def build_tv_camera_tower() -> ArchMeshBuilder:
    b = ArchMeshBuilder("SM_ArchKit_FIA_TVCameraTower")
    # Reinforced concrete ballast plinth
    b.add_beveled_box("Concrete", 0.0, 0.0, 26.0, 188.0, 188.0, 52.0, BEVEL_CONCRETE_CM)

    # 4 tapered galvanized steel lattice corner legs rising 50 -> 630 cm
    z0, z1 = 50.0, 630.0
    s0, s1 = 58.0, 42.0
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            b.add_tube("GalvSteel", (sx * s0, sy * s0, z0), (sx * s1, sy * s1, z1), 5.2, segs=8)

    # 4 horizontal brace rings + diagonal X-bracing on all 4 faces
    levels = [50.0, 195.0, 340.0, 485.0, 630.0]
    for li in range(len(levels) - 1):
        za, zb = levels[li], levels[li + 1]
        sa = s0 + (s1 - s0) * (za - z0) / (z1 - z0)
        sb = s0 + (s1 - s0) * (zb - z0) / (z1 - z0)
        # Top ring of bay
        b.add_tube("GalvSteel", (-sb, -sb, zb), (+sb, -sb, zb), 3.0, segs=6)
        b.add_tube("GalvSteel", (+sb, -sb, zb), (+sb, +sb, zb), 3.0, segs=6)
        b.add_tube("GalvSteel", (+sb, +sb, zb), (-sb, +sb, zb), 3.0, segs=6)
        b.add_tube("GalvSteel", (-sb, +sb, zb), (-sb, -sb, zb), 3.0, segs=6)
        # Cross diagonals on each face
        b.add_tube("GalvSteel", (-sa, -sa, za), (+sb, -sb, zb), 2.4, segs=6)
        b.add_tube("GalvSteel", (+sa, -sa, za), (-sb, -sb, zb), 2.4, segs=6)
        b.add_tube("GalvSteel", (+sa, -sa, za), (+sb, +sb, zb), 2.4, segs=6)
        b.add_tube("GalvSteel", (-sa, +sa, za), (+sb, +sb, zb), 2.4, segs=6)
        b.add_tube("GalvSteel", (-sa, -sa, za), (-sb, +sb, zb), 2.4, segs=6)

    # Rear access ladder rails (+Y side) + rungs
    for lx in (-18.0, +18.0):
        b.add_tube("DarkSteel", (lx, +68.0, 52.0), (lx, +54.0, 650.0), 2.2, segs=6)
    for ri in range(16):
        t = (ri + 0.5) / 16.0
        rz = 68.0 + t * 565.0
        ry = 68.0 - t * 14.0
        b.add_tube("DarkSteel", (-18.0, ry, rz), (+18.0, ry, rz), 1.5, segs=6)

    # Grated operator deck + safety handrail cage + sun-umbrella/weather canopy frame
    b.add_beveled_box("DarkSteel", 0.0, -8.0, 638.0, 194.0, 210.0, 16.0, BEVEL_STEEL_CM)
    b.add_beveled_box("HazardYellow", 0.0, -110.0, 648.0, 194.0, 8.0, 12.0, 1.0)
    for px in (-92.0, 0.0, +92.0):
        for py in (-106.0, +90.0):
            if px == 0.0 and py > 0.0:
                continue
            b.add_tube("GalvSteel", (px, py, 644.0), (px, py, 752.0), 2.8, segs=6)
    for rz in (700.0, 752.0):
        b.add_tube("GalvSteel", (-92.0, -106.0, rz), (+92.0, -106.0, rz), 2.6, segs=6)
        b.add_tube("GalvSteel", (+92.0, -106.0, rz), (+92.0, +90.0, rz), 2.6, segs=6)
        b.add_tube("GalvSteel", (-92.0, -106.0, rz), (-92.0, +90.0, rz), 2.6, segs=6)
        b.add_tube("GalvSteel", (-92.0, +90.0, rz), (-28.0, +90.0, rz), 2.6, segs=6)
        b.add_tube("GalvSteel", (+28.0, +90.0, rz), (+92.0, +90.0, rz), 2.6, segs=6)

    # Cantilevered broadcast jib arm projecting trackward (-Y in OBJ = +Y in UE!)
    b.add_tube("DarkSteel", (0.0, -40.0, 648.0), (0.0, -155.0, 742.0), 6.2, segs=8)
    b.add_tube("DarkSteel", (0.0, -98.0, 644.0), (0.0, -152.0, 738.0), 4.0, segs=6)
    # Fluid pan-tilt tripod head + broadcast telephoto box-lens TV camera facing -Y (track!)
    b.add_beveled_box("DarkSteel", 0.0, -156.0, 746.0, 26.0, 26.0, 20.0, 1.5)
    b.add_beveled_box("Cladding", 0.0, -162.0, 772.0, 34.0, 68.0, 34.0, 2.2)
    b.add_beveled_box("DarkSteel", 0.0, -214.0, 772.0, 24.0, 44.0, 24.0, 1.8)
    # Matte box sun hood + dark glass front element
    b.add_beveled_box("DarkSteel", 0.0, -242.0, 772.0, 32.0, 18.0, 28.0, 1.2)
    b.add_beveled_box("GlassLens", 0.0, -249.0, 772.0, 22.0, 4.0, 20.0, 0.5)
    # Rear viewfinder monitor + red broadcast tally strip
    b.add_beveled_box("DarkSteel", 0.0, -118.0, 792.0, 26.0, 14.0, 20.0, 1.2)
    b.add_beveled_box("TecproRed", 0.0, -236.0, 790.0, 10.0, 6.0, 6.0, 0.6)
    # Operator weather canopy above deck
    for px in (-88.0, +88.0):
        b.add_tube("GalvSteel", (px, +86.0, 750.0), (px, +86.0, 865.0), 2.8, segs=6)
        b.add_tube("GalvSteel", (px, -98.0, 750.0), (px, -98.0, 882.0), 2.8, segs=6)
    b.add_beveled_box("RoofMetal", 0.0, -6.0, 878.0, 206.0, 214.0, 10.0, 1.8, pitch_x_deg=-5.2)
    return b


# ==============================================================================
# 4. Low-Angle Apex Kerbside Armored Broadcast Camera Box (Front lens = -Y in OBJ)
# ==============================================================================
def build_apex_cam_box() -> ArchMeshBuilder:
    b = ArchMeshBuilder("SM_ArchKit_FIA_ApexCamBox")
    # Heavy rubber shock-isolation anchor plinth
    b.add_beveled_box("RubberPad", 0.0, 0.0, 3.0, 68.0, 48.0, 6.0, 1.0)
    # Sloped impact-resistant dark-steel armored shell + high-vis FIA safety-orange top cover
    b.add_beveled_box("DarkSteel", 0.0, +2.0, 18.0, 58.0, 42.0, 26.0, 2.8)
    b.add_beveled_box("SafetyOrange", 0.0, +2.0, 32.0, 54.0, 38.0, 6.5, 1.6)
    # Recessed front visor hood + dark telephoto glass aperture facing -Y (track!)
    b.add_beveled_box("DarkSteel", 0.0, -21.0, 20.0, 36.0, 10.0, 20.0, 1.2)
    b.add_tube("DarkSteel", (0.0, -18.0, 19.0), (0.0, -25.0, 19.0), 8.2, segs=12)
    b.add_tube("GlassLens", (0.0, -24.5, 19.0), (0.0, -26.0, 19.0), 6.8, segs=12)
    # Rear fiber-optic cable gland & status stub antenna
    b.add_tube("GalvSteel", (+20.0, +16.0, 34.0), (+20.0, +16.0, 58.0), 1.0, segs=6)
    b.add_beveled_box("RubberPad", -18.0, +24.0, 10.0, 10.0, 8.0, 10.0, 1.0)
    return b


# ==============================================================================
# 5. Static / Zero-Ghosting FIA Windsock Mast (Strictly static Nanite, zero WPO!)
# ==============================================================================
def build_windsock() -> ArchMeshBuilder:
    b = ArchMeshBuilder("SM_ArchKit_FIA_Windsock")
    # Concrete ground footing + base flange
    b.add_beveled_box("Concrete", 0.0, 0.0, 10.0, 58.0, 58.0, 20.0, 2.2)
    b.add_beveled_box("GalvSteel", 0.0, 0.0, 22.0, 32.0, 32.0, 4.0, 0.8)
    # 5.4 m tapered galvanized steel mast (thick lower section -> slender upper section)
    b.add_tube("GalvSteel", (0.0, 0.0, 24.0), (0.0, 0.0, 320.0), 5.6, segs=10)
    b.add_tube("GalvSteel", (0.0, 0.0, 315.0), (0.0, 0.0, 548.0), 3.8, segs=10)
    # Swivel mast cap & 3 wire throat-ring harness struts extending toward +X (downwind breeze)
    b.add_tube("DarkSteel", (0.0, 0.0, 546.0), (0.0, 0.0, 560.0), 4.8, segs=8)
    ring_x = 34.0
    ring_z = 544.0
    for ang_deg in (0.0, 120.0, 240.0):
        ar = math.radians(ang_deg)
        ry = math.cos(ar) * 26.0
        rz = ring_z + math.sin(ar) * 26.0
        b.add_tube("GalvSteel", (0.0, 0.0, 554.0), (ring_x, ry, rz), 1.2, segs=6)

    # Sculpted static 5-band orange-white-orange-white-orange windsock fabric cone (1.95 m long)
    # Gently drooping along +X at ~18 deg for natural moderate breeze with ZERO WPO / ZERO ghosting!
    segs = 14
    band_mats = ("WindsockOrange", "WindsockWhite", "WindsockOrange", "WindsockWhite", "WindsockOrange")
    band_len = 38.0
    for bi, bmat in enumerate(band_mats):
        t0 = bi / 5.0
        t1 = (bi + 1) / 5.0
        x0 = ring_x + bi * band_len
        x1 = ring_x + (bi + 1) * band_len
        # Slight catenary droop + smooth taper from R=26 cm throat to R=11.5 cm tail
        z0 = ring_z - 52.0 * (t0 ** 1.35)
        z1 = ring_z - 52.0 * (t1 ** 1.35)
        r0 = 26.0 * (1.0 - 0.56 * t0)
        r1 = 26.0 * (1.0 - 0.56 * t1)
        # Subtle organic fabric wrinkle modulation
        for si in range(segs):
            a0 = 2.0 * math.pi * si / segs
            a1 = 2.0 * math.pi * ((si + 1) % segs) / segs
            w0 = 1.0 + 0.04 * math.sin(a0 * 3.0 + bi * 1.4)
            w1 = 1.0 + 0.04 * math.sin(a1 * 3.0 + bi * 1.4)
            p00 = (x0, math.cos(a0) * r0 * w0, z0 + math.sin(a0) * r0 * w0)
            p01 = (x0, math.cos(a1) * r0 * w1, z0 + math.sin(a1) * r0 * w1)
            p10 = (x1, math.cos(a0) * r1 * w0, z1 + math.sin(a0) * r1 * w0)
            p11 = (x1, math.cos(a1) * r1 * w1, z1 + math.sin(a1) * r1 * w1)
            # Outer & inner faces so open windsock mouth & tail read solidly from any camera angle
            b.add_quad(bmat, p00, p10, p11, p01)
            b.add_quad(bmat, p01, p11, p10, p00)
    return b


# ==============================================================================
# 5b. Live Circuit Wave 1A Split FIA Windsock Mast & Cone (Zero WPO!)
#     - SM_ArchKit_FIA_WindsockMast: static concrete footing + 5.4 m pole + swivel cap (bCastShadow=true)
#     - SM_ArchKit_FIA_WindsockCone: swivel pivot at local (0,0,0) -> mounts at mast (0,0,554 cm),
#       extends horizontally along local +X (downwind) so runtime FRotator(DroopPitchDeg, WindYawDeg, 0)
#       applies exact discrete 4-tier droop (-32/-18/-6/0 deg) with bCastShadow=false & zero WPO!
# ==============================================================================
def build_windsock_mast() -> ArchMeshBuilder:
    b = ArchMeshBuilder("SM_ArchKit_FIA_WindsockMast")
    # Concrete ground footing + base flange
    b.add_beveled_box("Concrete", 0.0, 0.0, 10.0, 58.0, 58.0, 20.0, 2.2)
    b.add_beveled_box("GalvSteel", 0.0, 0.0, 22.0, 32.0, 32.0, 4.0, 0.8)
    # 5.4 m tapered galvanized steel mast (thick lower section -> slender upper section)
    b.add_tube("GalvSteel", (0.0, 0.0, 24.0), (0.0, 0.0, 320.0), 5.6, segs=10)
    b.add_tube("GalvSteel", (0.0, 0.0, 315.0), (0.0, 0.0, 548.0), 3.8, segs=10)
    # Top swivel mast cap (cone swivel pivot sits at Z = 554 cm)
    b.add_tube("DarkSteel", (0.0, 0.0, 546.0), (0.0, 0.0, 560.0), 4.8, segs=8)
    return b


def build_windsock_cone() -> ArchMeshBuilder:
    b = ArchMeshBuilder("SM_ArchKit_FIA_WindsockCone")
    # Pivot (0, 0, 0) corresponds to mast swivel pin at (0, 0, 554 cm).
    # Swivel sleeve collar around mast top + 3 wire throat-ring harness struts extending toward +X (downwind).
    b.add_tube("DarkSteel", (0.0, 0.0, -4.0), (0.0, 0.0, +4.0), 5.4, segs=8)
    ring_x = 34.0
    segs = 14
    for ang_deg in (0.0, 120.0, 240.0):
        ar = math.radians(ang_deg)
        ry = math.cos(ar) * 26.0
        rz = math.sin(ar) * 26.0
        b.add_tube("GalvSteel", (0.0, 0.0, 0.0), (ring_x, ry, rz), 1.2, segs=6)
    # Rigid circular galvanized throat hoop ring at x = 34 cm
    for si in range(segs):
        a0 = 2.0 * math.pi * si / segs
        a1 = 2.0 * math.pi * ((si + 1) % segs) / segs
        b.add_tube(
            "GalvSteel",
            (ring_x, math.cos(a0) * 26.2, math.sin(a0) * 26.2),
            (ring_x, math.cos(a1) * 26.2, math.sin(a1) * 26.2),
            1.1,
            segs=5,
        )

    # 5-band orange-white-orange-white-orange fabric cone (1.90 m long) extending horizontally along +X.
    # Built horizontal (tiny 4 cm organic tail sag only) so runtime FRotator(DroopPitchDeg, WindYawDeg, 0)
    # maps Calm=-32 deg, Moderate=-18 deg, Strong=-6 deg, Gale=0 deg accurately with ZERO WPO!
    band_mats = ("WindsockOrange", "WindsockWhite", "WindsockOrange", "WindsockWhite", "WindsockOrange")
    band_len = 38.0
    for bi, bmat in enumerate(band_mats):
        t0 = bi / 5.0
        t1 = (bi + 1) / 5.0
        x0 = ring_x + bi * band_len
        x1 = ring_x + (bi + 1) * band_len
        z0 = -4.0 * (t0 ** 1.5)
        z1 = -4.0 * (t1 ** 1.5)
        r0 = 26.0 * (1.0 - 0.56 * t0)
        r1 = 26.0 * (1.0 - 0.56 * t1)
        for si in range(segs):
            a0 = 2.0 * math.pi * si / segs
            a1 = 2.0 * math.pi * ((si + 1) % segs) / segs
            w0 = 1.0 + 0.04 * math.sin(a0 * 3.0 + bi * 1.4)
            w1 = 1.0 + 0.04 * math.sin(a1 * 3.0 + bi * 1.4)
            p00 = (x0, math.cos(a0) * r0 * w0, z0 + math.sin(a0) * r0 * w0)
            p01 = (x0, math.cos(a1) * r0 * w1, z0 + math.sin(a1) * r0 * w1)
            p10 = (x1, math.cos(a0) * r1 * w0, z1 + math.sin(a0) * r1 * w0)
            p11 = (x1, math.cos(a1) * r1 * w1, z1 + math.sin(a1) * r1 * w1)
            b.add_quad(bmat, p00, p10, p11, p01)
            b.add_quad(bmat, p01, p11, p10, p00)
    return b


# ==============================================================================
# 6. FIA Corner Number Sign Board (T1..T19 via PerInstanceCustomData atlas!)
#    Faces oncoming traffic (-X in OBJ? Wait: track forward is +X, so sign face
#    facing oncoming cars looks toward -X, OR facing track -Y angled toward oncoming!
#    Let's make front face look along -Y in OBJ (= +Y in UE) so C++ Yaw cleanly
#    angles it toward oncoming drivers!)
# ==============================================================================
def build_corner_sign() -> ArchMeshBuilder:
    b = ArchMeshBuilder("SM_ArchKit_FIA_CornerSign")
    # Two galvanized support posts + ground base sleeves
    for px in (-40.0, +40.0):
        b.add_tube("GalvSteel", (px, +4.0, -15.0), (px, +4.0, 206.0), 3.4, segs=8)
        b.add_beveled_box("Concrete", px, +4.0, 4.0, 18.0, 18.0, 12.0, 1.2)
    # Beveled dark aluminum backing sign cabinet (124 cm wide x 96 cm tall)
    b.add_beveled_box("DarkSteel", 0.0, 0.0, 162.0, 124.0, 9.0, 96.0, 1.6)
    # Front sign face quad facing -Y in OBJ (= +Y in UE!) with exact [0..1] UVs for atlas!
    # In OBJ -> UE (x, -y, z), a quad at y = -5.2 with outward normal (0, -1, 0):
    # Viewed from -Y looking toward +Y: left is -X, right is +X, bottom is z_bot, top is z_top.
    # NOTE: UE mirrors Y (left-handed!), so looking from +Y_ue toward -Y_ue (facing the sign):
    # +X_ue is to the LEFT and -X_ue is to the RIGHT!
    # Let's verify: in UE right-handed? No, UE is left-handed: +X forward, +Y right, +Z up.
    # Standing at +Y looking toward origin (-Y direction): your forward is -Y, your up is +Z,
    # so your RIGHT is forward x up? In left-handed: right = up x forward = (+Z) x (-Y) = (+X)!
    # Let's verify with standard UE: forward=(1,0,0), up=(0,0,1), right=(0,1,0).
    # Rotate +90 deg around Z: forward=(0,-1,0), up=(0,0,1) -> right = (-1,0,0)!!
    # YES! When camera looks along -Y in UE, -X is to the viewer's RIGHT and +X is to the viewer's LEFT!
    # Let's map UV u=0 at +X (viewer left) and u=1 at -X (viewer right) so text reads LEFT-TO-RIGHT!
    hw, hh = 57.5, 43.5
    cz = 162.0
    fy = -5.0
    # Vertices in counter-clockwise order for outward normal (0, -1, 0) in OBJ:
    # v0=(+hw, fy, cz-hh) [bottom-left for UE viewer] -> UV(0, 1) (PIL/UE V=0 is top, V=1 is bottom!)
    # Wait: OBJ V=0 is bottom, UE flips V on import (V_ue = 1 - V_obj)!
    # So in OBJ: bottom has V_obj = 0 -> V_ue = 1 (bottom of image); top has V_obj = 1 -> V_ue = 0 (top of image).
    v_bl = (+hw, fy, cz - hh)  # viewer bottom-left -> u=0, v_obj=0
    v_br = (-hw, fy, cz - hh)  # viewer bottom-right -> u=1, v_obj=0
    v_tr = (-hw, fy, cz + hh)  # viewer top-right -> u=1, v_obj=1
    v_tl = (+hw, fy, cz + hh)  # viewer top-left -> u=0, v_obj=1
    # Check normal of (v_bl, v_br, v_tr) in OBJ:
    # e1 = v_br - v_bl = (-2*hw, 0, 0)
    # e2 = v_tr - v_bl = (-2*hw, 0, +2*hh)
    # e1 x e2 = (0, +4*hw*hh, 0) -> points +Y! We want normal -Y, so reverse order: (v_bl, v_tl, v_tr, v_br)!
    # Wait: e1 = v_tl - v_bl = (0, 0, +2*hh), e2 = v_tr - v_bl = (-2*hw, 0, +2*hh)
    # e1 x e2 = (0, -4*hw*hh, 0) -> points -Y in OBJ = +Y in UE! PERFECT!
    b.add_quad(
        "CornerSignFace",
        v_bl, v_tl, v_tr, v_br,
        (0.0, 0.0), (0.0, 1.0), (1.0, 1.0), (1.0, 0.0),
        (0.0, -1.0, 0.0), (0.0, -1.0, 0.0), (0.0, -1.0, 0.0), (0.0, -1.0, 0.0),
    )
    return b


def build_corner_number_atlas(out_png: Path) -> None:
    """Generate crisp 1024x1024 4x5 FIA Corner Number Atlas (T1..T19 + PIT)."""
    w, h = 1024, 1024
    cols, rows = 4, 5
    cw, ch = w // cols, h // rows
    img = Image.new("RGB", (w, h), (225, 192, 24))
    draw = ImageDraw.Draw(img)

    # Load clean bold sans-serif Windows font
    font_big = None
    font_sub = None
    for fpath in (
        "C:/Windows/Fonts/arialbd.ttf",
        "C:/Windows/Fonts/segoeuib.ttf",
        "C:/Windows/Fonts/calibrib.ttf",
    ):
        if Path(fpath).exists():
            font_big = ImageFont.truetype(fpath, 108)
            font_sub = ImageFont.truetype(fpath, 28)
            break
    if font_big is None:
        font_big = ImageFont.load_default()
        font_sub = ImageFont.load_default()

    labels = [f"T{i}" for i in range(1, 20)] + ["PIT"]
    for idx, text in enumerate(labels):
        col = idx % cols
        row = idx // cols
        x0, y0 = col * cw, row * ch
        x1, y1 = x0 + cw, y0 + ch
        is_pit = (text == "PIT")
        bg = (232, 232, 226) if not is_pit else (28, 36, 48)
        border = (24, 24, 26) if not is_pit else (216, 42, 32)
        header = (205, 28, 22) if not is_pit else (228, 178, 18)
        fg = (18, 20, 24) if not is_pit else (240, 240, 236)

        draw.rectangle([x0, y0, x1 - 1, y1 - 1], fill=bg)
        # Outer dark frame + FIA red/yellow top header bar
        draw.rectangle([x0 + 8, y0 + 8, x1 - 9, y1 - 9], outline=border, width=8)
        draw.rectangle([x0 + 12, y0 + 12, x1 - 13, y0 + 50], fill=header)
        hdr_txt = "TURN" if not is_pit else "PIT LANE"
        hb = draw.textbbox((0, 0), hdr_txt, font=font_sub)
        hw_t = hb[2] - hb[0]
        hh_t = hb[3] - hb[1]
        draw.text(
            (x0 + (cw - hw_t) * 0.5, y0 + 12 + (38 - hh_t) * 0.5 - hb[1]),
            hdr_txt,
            fill=(248, 248, 244) if not is_pit else (18, 20, 24),
            font=font_sub,
        )
        # Main large corner number centered cleanly
        bb = draw.textbbox((0, 0), text, font=font_big)
        tw = bb[2] - bb[0]
        th = bb[3] - bb[1]
        draw.text(
            (x0 + (cw - tw) * 0.5 - bb[0], y0 + 52 + (ch - 64 - th) * 0.5 - bb[1]),
            text,
            fill=fg,
            font=font_big,
        )
        # Subtle corner rivets
        for rx in (x0 + 22, x1 - 22):
            for ry in (y0 + 22, y1 - 22):
                draw.ellipse([rx - 3, ry - 3, rx + 3, ry + 3], fill=(92, 96, 102))

    img.save(out_png)
    print(f"Generated FIA corner number atlas: {out_png} ({w}x{h})")


# ==============================================================================
# 7. Flexible FIA Pit-Entry / Pit-Exit Delineator Bollard (NoCollision visual)
# ==============================================================================
def build_pit_bollard() -> ArchMeshBuilder:
    b = ArchMeshBuilder("SM_ArchKit_FIA_PitBollard")
    # Weighted octagonal black rubber anchor base (24 cm dia x 5.5 cm high)
    b.add_tube("RubberPad", (0.0, 0.0, 0.0), (0.0, 0.0, 5.5), 12.5, segs=8)
    b.add_tube("RubberPad", (0.0, 0.0, 5.5), (0.0, 0.0, 10.5), 7.2, segs=10)
    # Fluorescent orange flexible polyurethane post with twin crisp white retro-reflective collars
    b.add_tube("SafetyOrange", (0.0, 0.0, 10.0), (0.0, 0.0, 48.0), 4.8, segs=12)
    b.add_tube("TecproWhite", (0.0, 0.0, 48.0), (0.0, 0.0, 58.0), 5.0, segs=12)
    b.add_tube("SafetyOrange", (0.0, 0.0, 58.0), (0.0, 0.0, 68.0), 4.8, segs=12)
    b.add_tube("TecproWhite", (0.0, 0.0, 68.0), (0.0, 0.0, 78.0), 5.0, segs=12)
    b.add_tube("SafetyOrange", (0.0, 0.0, 78.0), (0.0, 0.0, 88.0), 4.7, segs=12)
    # Domed top cap
    b.add_tube("SafetyOrange", (0.0, 0.0, 88.0), (0.0, 0.0, 91.0), 3.6, segs=12)
    return b


# ==============================================================================
# 8. Upgraded 3D Recessed Slotted Cast-Iron Channel Drainage Grate (2.00 m long)
#    Strictly NoCollision pure visual sitting in outer non-driving kerb gutter!
# ==============================================================================
def build_recessed_drainage_grate() -> ArchMeshBuilder:
    b = ArchMeshBuilder("SM_ArchKit_FIA_DrainageGrate")
    length = 200.0
    # Precast concrete side surround curbs framing the cast-iron slot channel (total width 34 cm)
    b.add_beveled_box("Concrete", 0.0, -14.2, 0.6, length, 5.6, 3.2, 0.5)
    b.add_beveled_box("Concrete", 0.0, +14.2, 0.6, length, 5.6, 3.2, 0.5)
    # Recessed dark wet-shadow sump trough floor (sits 3.4 cm below grate bars for true 3D depth!)
    b.add_beveled_box("DrainTrough", 0.0, 0.0, -2.6, length - 1.0, 23.0, 1.4, 0.3)
    # Recessed dark inner trough side walls
    b.add_beveled_box("DrainTrough", 0.0, -11.2, -1.0, length - 1.0, 1.2, 2.8, 0.2)
    b.add_beveled_box("DrainTrough", 0.0, +11.2, -1.0, length - 1.0, 1.2, 2.8, 0.2)
    # Cast-iron side frame rails + central longitudinal spine bar
    b.add_beveled_box("CastIron", 0.0, -10.5, 0.85, length - 0.6, 2.4, 2.4, 0.35)
    b.add_beveled_box("CastIron", 0.0, +10.5, 0.85, length - 0.6, 2.4, 2.4, 0.35)
    b.add_beveled_box("CastIron", 0.0, 0.0, 0.70, length - 0.6, 2.2, 2.0, 0.30)
    # End lock-bolt plates (every 1.0 m standard FIA grate section)
    for ex in (-99.0, 0.0, +99.0):
        b.add_beveled_box("CastIron", ex, 0.0, 0.88, 3.8, 22.0, 2.4, 0.35)
    # 26 transverse beveled ductile-iron slotted bars with crisp open drainage slots between!
    n_bars = 26
    for i in range(n_bars):
        bx = -94.0 + (188.0 * i) / float(n_bars - 1)
        if abs(bx) < 3.2:
            continue
        b.add_beveled_box("CastIron", bx, 0.0, 0.82, 2.8, 21.0, 2.2, 0.35)
    return b


# ==============================================================================
# 9. Flush FIA Timing-Loop Black Bitumen Tar Cut Strip (2.0 m lateral module)
#    Conforms to road camber when tiled across carriageway (NoCollision, bCastShadow=false)
# ==============================================================================
def build_timing_loop_cut() -> ArchMeshBuilder:
    b = ArchMeshBuilder("SM_ArchKit_FIA_TimingLoopCut")
    # 2.00 m across-track (Y) x 0.90 m along-track (X), ultra-thin 0.32 cm tar-sealed saw-cut lines
    # Two parallel transverse inductive wire saw-cuts spaced 78 cm apart + diagonal cross-cut
    span_y = 202.0
    b.add_beveled_box("TimingLoopTar", -39.0, 0.0, 0.16, 4.2, span_y, 0.32, 0.08)
    b.add_beveled_box("TimingLoopTar", +39.0, 0.0, 0.16, 4.2, span_y, 0.32, 0.08)
    # Secondary parallel timing backup wire cut (classic twin-loop FIA decoder geometry)
    b.add_beveled_box("TimingLoopTar", -32.0, 0.0, 0.14, 2.4, span_y, 0.28, 0.06)
    b.add_beveled_box("TimingLoopTar", +32.0, 0.0, 0.14, 2.4, span_y, 0.28, 0.06)
    # Longitudinal sealing groove joints at 1.0 m pitch
    for gy in (-98.0, +98.0):
        b.add_beveled_box("TimingLoopTar", 0.0, gy, 0.15, 82.0, 3.4, 0.30, 0.07)
    return b


# ==============================================================================
# 10. Verge-Side FIA Timing-Loop Decoder Junction Box
# ==============================================================================
def build_timing_junction_box() -> ArchMeshBuilder:
    b = ArchMeshBuilder("SM_ArchKit_FIA_TimingJunctionBox")
    b.add_beveled_box("Concrete", 0.0, 0.0, 6.0, 52.0, 42.0, 12.0, 1.5)
    b.add_beveled_box("Cladding", 0.0, 0.0, 48.0, 40.0, 28.0, 74.0, 1.8)
    b.add_beveled_box("HazardYellow", 0.0, -14.2, 68.0, 36.0, 2.4, 12.0, 0.5)
    b.add_beveled_box("DarkSteel", 0.0, 0.0, 86.5, 44.0, 32.0, 4.0, 0.8)
    b.add_tube("GalvSteel", (-12.0, -12.0, 10.0), (-12.0, -24.0, 4.0), 2.4, segs=6)
    return b


# ==============================================================================
# 11. Beveled 3D Precast Concrete Gravel Retaining Lip (4.00 m modular kerb)
#     Placed cleanly along paved-runoff-to-gravel-trap transition (NoCollision)
# ==============================================================================
def build_gravel_retaining_lip() -> ArchMeshBuilder:
    b = ArchMeshBuilder("SM_ArchKit_FIA_GravelRetainingLip")
    # 4 precast 1.0 m beveled weathered concrete retaining blocks with 1.5 cm expansion joints
    # Low-profile 9 cm chamfered concrete lip (embeds 4 cm into ground -> 5 cm crisp visible lip)
    for i in range(4):
        bx = -150.0 + i * 100.0
        b.add_beveled_box("Concrete", bx, 0.0, 2.5, 98.4, 28.0, 9.0, 1.8)
        # Subtle dark expansion joint filler between blocks
        if i < 3:
            b.add_beveled_box("TimingLoopTar", bx + 50.0, 0.0, 2.0, 1.4, 26.0, 7.5, 0.3)
    return b


# ==============================================================================
# 12. Track 1.1 Wave 1: 1.20 m Single-Block Tecpro Modules (Red & White)
#     Used on tight corners (R < 60 m) for chord-free outer-arc wrapping with 0.0 cm intrusion!
# ==============================================================================
def build_tecpro_single(name: str, tmat: str) -> ArchMeshBuilder:
    b = ArchMeshBuilder(name)
    block_l = TECPRO_BLOCK_LEN_CM  # 120 cm
    block_d = TECPRO_BLOCK_DEPTH_CM  # 76 cm
    block_h = TECPRO_BLOCK_H_CM  # 106 cm
    b.add_beveled_box(tmat, 0.0, 0.0, block_h * 0.5, block_l - 3.5, block_d, block_h, 4.4)
    for rz in (24.0, 52.0, 80.0):
        b.add_beveled_box(tmat, 0.0, -(block_d * 0.5 + 1.8), rz, block_l - 12.0, 4.8, 10.5, 1.4)
    for sx in (-32.0, +32.0):
        b.add_beveled_box("DarkSteel", sx, 0.0, block_h + 0.8, 9.0, block_d + 2.4, 2.6, 0.6)
        b.add_beveled_box("DarkSteel", sx, -(block_d * 0.5 + 1.2), block_h * 0.5, 7.5, 2.6, block_h - 6.0, 0.5)
    b.add_tube("GalvSteel", (block_l * 0.5 - 1.5, -18.0, 12.0), (block_l * 0.5 - 1.5, -18.0, block_h - 10.0), 3.4, segs=8)
    b.add_tube("GalvSteel", (block_l * 0.5 - 1.5, +18.0, 12.0), (block_l * 0.5 - 1.5, +18.0, block_h - 10.0), 3.4, segs=8)
    b.add_beveled_box("RubberPad", 0.0, 0.0, 3.0, block_l - 8.0, block_d + 6.0, 6.0, 1.0)
    return b


# ==============================================================================
# 13. Track 1.1 Wave 1: 2 Shared Modular 2-Story Paddock Team Hospitality & Logistics Units
#     Brings Monza, Suzuka, Spa & Silverstone paddock depth to parity (NoCollision Nanite ISM!)
# ==============================================================================
def build_paddock_hospitality_a() -> ArchMeshBuilder:
    """Modern 2-story FIA Team Hospitality Motorhome Chalet (14.4 m x 7.6 m x 7.8 m)
    with glazed ground/upper lounges, cantilevered rooftop viewing deck & front shade canopy."""
    b = ArchMeshBuilder("SM_ArchKit_Paddock_HospitalityA")
    w, d = 1440.0, 760.0
    # Ground plinth & dark charcoal steel chassis frame (extends -25 cm below ground for slope seating)
    b.add_beveled_box("Concrete", 0.0, 0.0, -5.0, w + 40.0, d + 40.0, 50.0, 2.5)
    b.add_beveled_box("DarkSteel", 0.0, 0.0, 34.0, w, d, 28.0, 2.0)
    # Ground floor main core + recessed front parallax curtain glazing (-Y in OBJ = +Y in UE)
    b.add_beveled_box("Cladding", 0.0, +40.0, 200.0, w - 12.0, d - 90.0, 310.0, 2.8)
    b.add_beveled_box("GlassLens", 0.0, -d * 0.5 + 14.0, 196.0, w - 160.0, 14.0, 255.0, 1.2)
    for mx in (-600.0, -300.0, 0.0, +300.0, +600.0):
        b.add_beveled_box("DarkSteel", mx, -d * 0.5 + 4.0, 196.0, 18.0, 24.0, 305.0, 1.0)
    # Front cantilevered entrance canopy awning + side steps
    b.add_beveled_box("DarkSteel", 0.0, -d * 0.5 - 88.0, 336.0, w - 60.0, 190.0, 18.0, 2.0)
    b.add_beveled_box("TecproRed", 0.0, -d * 0.5 - 182.0, 336.0, w - 56.0, 12.0, 24.0, 1.2)
    # Second story VIP hospitality suite (wider architectural overhang + smoked glass + horizontal brise-soleil)
    b.add_beveled_box("DarkSteel", 0.0, -18.0, 368.0, w + 48.0, d + 64.0, 36.0, 2.4)
    b.add_beveled_box("Cladding", 0.0, +30.0, 535.0, w + 24.0, d - 50.0, 298.0, 2.8)
    b.add_beveled_box("GlassLens", 0.0, -d * 0.5 - 22.0, 535.0, w - 110.0, 14.0, 245.0, 1.2)
    for mx in (-620.0, -310.0, 0.0, +310.0, +620.0):
        b.add_beveled_box("DarkSteel", mx, -d * 0.5 - 30.0, 535.0, 18.0, 22.0, 295.0, 1.0)
    # Rooftop terrace parapet, stainless safety railing & HVAC equipment modules
    b.add_beveled_box("RoofMetal", 0.0, -10.0, 696.0, w + 56.0, d + 76.0, 28.0, 2.4)
    b.add_beveled_box("TecproRed", 0.0, -d * 0.5 - 50.0, 696.0, w + 60.0, 10.0, 28.0, 1.2)
    b.add_tube("GalvSteel", (-w * 0.48, -d * 0.5 - 34.0, 796.0), (+w * 0.48, -d * 0.5 - 34.0, 796.0), 3.0, segs=6)
    for px in (-680.0, -340.0, 0.0, +340.0, +680.0):
        b.add_tube("GalvSteel", (px, -d * 0.5 - 34.0, 708.0), (px, -d * 0.5 - 34.0, 796.0), 2.5, segs=6)
    for hx in (-320.0, +320.0):
        b.add_beveled_box("Cladding", hx, +190.0, 748.0, 210.0, 140.0, 78.0, 2.0)
    return b


def build_paddock_hospitality_b() -> ArchMeshBuilder:
    """2-Story Modular Team Engineering & Logistics Paddock Unit (12.0 m x 6.8 m x 6.7 m)
    with twin corrugated container modules, upper telemetry deck, exterior steel stair & awning."""
    b = ArchMeshBuilder("SM_ArchKit_Paddock_HospitalityB")
    w, d = 1200.0, 680.0
    b.add_beveled_box("Concrete", 0.0, 0.0, -5.0, w + 36.0, d + 36.0, 48.0, 2.4)
    # Ground floor twin engineering containers + front service roller bay
    b.add_beveled_box("DarkSteel", 0.0, 0.0, 165.0, w, d, 290.0, 2.6)
    b.add_beveled_box("Cladding", -300.0, -d * 0.5 - 4.0, 162.0, 460.0, 14.0, 235.0, 1.5)
    b.add_beveled_box("GlassLens", +300.0, -d * 0.5 - 4.0, 175.0, 450.0, 14.0, 210.0, 1.2)
    # Second floor office & hospitality lounge with dark structural cornice + light cladding
    b.add_beveled_box("GalvSteel", 0.0, -14.0, 326.0, w + 34.0, d + 54.0, 30.0, 2.0)
    b.add_beveled_box("Cladding", 0.0, +16.0, 478.0, w - 20.0, d - 36.0, 276.0, 2.6)
    b.add_beveled_box("GlassLens", 0.0, -d * 0.5 - 6.0, 486.0, w - 180.0, 14.0, 188.0, 1.2)
    for mx in (-440.0, -150.0, +150.0, +440.0):
        b.add_beveled_box("DarkSteel", mx, -d * 0.5 - 12.0, 486.0, 16.0, 20.0, 220.0, 1.0)
    b.add_beveled_box("RoofMetal", 0.0, 0.0, 628.0, w + 40.0, d + 48.0, 26.0, 2.2)
    b.add_beveled_box("HazardYellow", 0.0, -d * 0.5 - 26.0, 628.0, w + 44.0, 8.0, 18.0, 1.0)
    # Side galvanized steel access staircase (+X end)
    for si in range(10):
        t = si / 9.0
        b.add_beveled_box("GalvSteel", w * 0.5 + 48.0, -240.0 + t * 420.0, 32.0 + t * 292.0, 86.0, 42.0, 12.0, 1.0)
    b.add_tube("GalvSteel", (w * 0.5 + 88.0, -240.0, 128.0), (w * 0.5 + 88.0, +180.0, 420.0), 2.8, segs=6)
    return b


# ==============================================================================
# 14. Track 1.1 Wave 1: Low-Poly Opaque Skyline Horizon Silhouettes
#     Strictly NoCollision, bCastShadow=false, bVisibleInRayTracing=false, bAffectDF=false!
# ==============================================================================
def build_skyline_far_tree_wall() -> ArchMeshBuilder:
    """56 m wide x 20 m tall irregular ragged multi-tier woodland silhouette
    (replaces smooth ellipsoids with jagged conifer/broadleaf crown clusters; ~420 tris!)."""
    b = ArchMeshBuilder("SM_ArchKit_Skyline_FarTreeWall")
    rng = random.Random(91043)
    # 16 staggered irregular woodland tree crowns across X = -2700..+2700 cm (organic ragged horizon!)
    for i in range(16):
        u = -1.0 + 2.0 * (i / 15.0)
        cx = u * 2680.0 + rng.uniform(-110.0, 110.0)
        cy = rng.uniform(-340.0, 340.0)
        h_total = rng.uniform(1180.0, 2060.0)
        r_base = rng.uniform(290.0, 480.0)
        is_conifer = (i % 3 == 0)
        # Grounded dark bark trunk extending well below Z=0
        b.add_tube("SkylineBark", (cx, cy, -220.0), (cx, cy, h_total * 0.42), r_base * 0.14, segs=5)
        if is_conifer:
            # 2-tier ragged jagged conifer crown (matches Ardennes / Suzuka pine silhouettes!)
            tiers = [
                (h_total * 0.24, h_total * 0.68, r_base * 0.96, r_base * 0.32),
                (h_total * 0.56, h_total * 1.04, r_base * 0.66, 18.0),
            ]
            segs = 6
            for z0, z1, r0, r1 in tiers:
                ph = rng.uniform(0.0, 6.283)
                bot_pts, top_pts = [], []
                for si in range(segs):
                    a = 2.0 * math.pi * si / segs + ph
                    j0 = rng.uniform(0.76, 1.24)
                    j1 = rng.uniform(0.80, 1.20)
                    bot_pts.append((cx + math.cos(a) * r0 * j0, cy + math.sin(a) * r0 * j0, z0 + rng.uniform(-45.0, 45.0)))
                    top_pts.append((cx + math.cos(a + 0.22) * r1 * j1, cy + math.sin(a + 0.22) * r1 * j1, z1 + rng.uniform(-30.0, 30.0)))
                apex = (cx + rng.uniform(-25.0, 25.0), cy + rng.uniform(-25.0, 25.0), z1 + 35.0)
                for si in range(segs):
                    sn = (si + 1) % segs
                    if r1 > 25.0:
                        b.add_quad("SkylineCanopy", bot_pts[si], bot_pts[sn], top_pts[sn], top_pts[si])
                    else:
                        b.add_tri("SkylineCanopy", bot_pts[si], bot_pts[sn], apex)
        else:
            # Irregular faceted broadleaf crown (2 stacked offset ruffled polygons, NOT smooth spheres!)
            z_lo = h_total * 0.32
            z_mid = h_total * 0.72
            z_hi = h_total * (0.94 + rng.uniform(-0.06, 0.08))
            segs = 6
            ph = rng.uniform(0.0, 6.283)
            ring_lo, ring_mid = [], []
            for si in range(segs):
                a = 2.0 * math.pi * si / segs + ph
                rl = r_base * rng.uniform(0.74, 1.22)
                rm = r_base * rng.uniform(0.68, 1.14)
                ring_lo.append((cx + math.cos(a) * rl, cy + math.sin(a) * rl, z_lo + rng.uniform(-65.0, 65.0)))
                ring_mid.append((cx + math.cos(a + 0.30) * rm, cy + math.sin(a + 0.30) * rm, z_mid + rng.uniform(-75.0, 85.0)))
            crown_top = (cx + rng.uniform(-85.0, 85.0), cy + rng.uniform(-85.0, 85.0), z_hi)
            for si in range(segs):
                sn = (si + 1) % segs
                b.add_quad("SkylineCanopy", ring_lo[si], ring_lo[sn], ring_mid[sn], ring_mid[si])
                b.add_tri("SkylineCanopy", ring_mid[si], ring_mid[sn], crown_top)
    return b


def _mie_hash2(ix: int, iy: int, seed: int) -> float:
    h = (ix * 374761393 + iy * 668265263 + seed * 1442695041) & 0xFFFFFFFF
    h = ((h ^ (h >> 13)) * 1274126177) & 0xFFFFFFFF
    h = (h ^ (h >> 16)) & 0xFFFFFFFF
    return (h & 0x00FFFFFF) / float(0x01000000)


def _mie_vnoise(x: float, y: float, seed: int) -> float:
    ix, iy = math.floor(x), math.floor(y)
    fx, fy = x - ix, y - iy
    fx = fx * fx * (3.0 - 2.0 * fx)
    fy = fy * fy * (3.0 - 2.0 * fy)
    a = _mie_hash2(ix, iy, seed) + (_mie_hash2(ix + 1, iy, seed) - _mie_hash2(ix, iy, seed)) * fx
    b = _mie_hash2(ix, iy + 1, seed) + (_mie_hash2(ix + 1, iy + 1, seed) - _mie_hash2(ix, iy + 1, seed)) * fx
    return a + (b - a) * fy


def _mie_ridged(x: float, y: float, seed: int, octaves: int = 4) -> float:
    val, amp, freq, weight, norm = 0.0, 0.55, 1.0, 1.0, 0.0
    for oi in range(octaves):
        rx = x * freq * 0.80 - y * freq * 0.60
        ry = x * freq * 0.60 + y * freq * 0.80
        n = _mie_vnoise(rx + oi * 15.7, ry + oi * 27.3, seed + oi * 179)
        sig = (1.0 - abs(n * 2.0 - 1.0)) ** 2 * weight
        weight = max(0.22, min(1.0, sig * 1.9))
        val += sig * amp
        norm += amp
        freq *= 2.05
        amp *= 0.48
    return val / max(norm, 1e-6)


def build_skyline_mie_hill() -> ArchMeshBuilder:
    """P0-2A: Nanite-enabled eroded multi-octave forested Mie Prefecture foothill range
    (~6,000 tris, asymmetric wooded spurs & gullies, sunk skirt eliminating horizon seams)."""
    b = ArchMeshBuilder("SM_ArchKit_Skyline_MieHill")
    nx, ny = 76, 40
    w, d, h = 54000.0, 22000.0, 5800.0
    skirt_z = -2400.0
    peaks = [(-0.58, 0.72, 0.30), (-0.10, 0.96, 0.34), (+0.42, 0.84, 0.32)]
    grid: list[list[tuple[float, float, float]]] = []
    for iy in range(ny):
        vy = (iy / float(ny - 1)) * 2.0 - 1.0
        row = []
        for ix in range(nx):
            ux = (ix / float(nx - 1)) * 2.0 - 1.0
            px = ux * (w * 0.5)
            py = vy * (d * 0.5)
            spine_y = 0.16 * math.sin(ux * 3.1 + 0.9) + 0.08 * math.cos(ux * 6.2 - 0.5)
            env_x = max(0.0, 1.0 - (ux * ux) ** 1.35) ** 0.75
            dy = (vy - spine_y) / max(0.45, 1.0 - abs(spine_y) * 0.45)
            env_y = max(0.0, 1.0 - min(1.0, dy * dy)) ** 0.92
            sky = 0.28
            for pcx, ph, pw in peaks:
                dd = (ux - pcx) / pw
                sky = max(sky, ph * math.exp(-dd * dd * 1.10))
            ridge_n = _mie_ridged(ux * 3.0, vy * 2.4, 41201, octaves=4)
            gully_n = _mie_ridged(ux * 6.8, abs(vy - spine_y) * 2.0, 41999, octaves=3)
            flank = max(0.0, min(1.0, abs(vy - spine_y) * 2.2)) * env_x * env_y
            relief = max(0.0, sky * (0.70 + 0.30 * ridge_n) + (ridge_n - 0.38) * 0.44 - (1.0 - gully_n) * 0.26 * flank)
            pz = skirt_z + (h - skirt_z) * env_x * env_y * relief
            if ix == 0 or ix == nx - 1 or iy == 0 or iy == ny - 1:
                pz = skirt_z
            row.append((px, py, pz))
        grid.append(row)
    acc = [[[0.0, 0.0, 0.0] for _ in range(nx)] for _ in range(ny)]
    for iy in range(ny - 1):
        for ix in range(nx - 1):
            p00, p10, p11, p01 = grid[iy][ix], grid[iy][ix + 1], grid[iy + 1][ix + 1], grid[iy + 1][ix]
            e1 = (p10[0] - p00[0], p10[1] - p00[1], p10[2] - p00[2])
            e2 = (p01[0] - p00[0], p01[1] - p00[1], p01[2] - p00[2])
            fnx = e1[1] * e2[2] - e1[2] * e2[1]
            fny = e1[2] * e2[0] - e1[0] * e2[2]
            fnz = e1[0] * e2[1] - e1[1] * e2[0]
            if fnz < 0:
                fnx, fny, fnz = -fnx, -fny, -fnz
            for jy, jx in ((iy, ix), (iy, ix + 1), (iy + 1, ix + 1), (iy + 1, ix)):
                acc[jy][jx][0] += fnx
                acc[jy][jx][1] += fny
                acc[jy][jx][2] += fnz
    nrm = []
    for iy in range(ny):
        nr = []
        for ix in range(nx):
            nxv, nyv, nzv = acc[iy][ix]
            ln = math.sqrt(nxv * nxv + nyv * nyv + nzv * nzv) + 1e-8
            nr.append((nxv / ln, nyv / ln, nzv / ln))
        nrm.append(nr)
    for iy in range(ny - 1):
        for ix in range(nx - 1):
            b.add_quad("SkylineMieHill", grid[iy][ix], grid[iy][ix + 1], grid[iy + 1][ix + 1], grid[iy + 1][ix],
                       n0=nrm[iy][ix], n1=nrm[iy][ix + 1], n2=nrm[iy + 1][ix + 1], n3=nrm[iy + 1][ix])
    return b


def build_skyline_park_pavilion() -> ArchMeshBuilder:
    """Low-poly Suzuka Motopia amusement park pavilion & observation-arch silhouette around Ferris Wheel."""
    b = ArchMeshBuilder("SM_ArchKit_Skyline_ParkPavilion")
    b.add_beveled_box("Concrete", 0.0, 0.0, 30.0, 2400.0, 1400.0, 120.0, 2.5)
    b.add_beveled_box("Cladding", 0.0, 0.0, 440.0, 2240.0, 1240.0, 720.0, 3.0)
    b.add_beveled_box("GlassLens", 0.0, -622.0, 460.0, 1840.0, 16.0, 380.0, 1.2)
    b.add_beveled_box("RoofMetal", 0.0, 0.0, 845.0, 2520.0, 1480.0, 88.0, 3.0)
    b.add_beveled_box("TecproRed", 0.0, -746.0, 845.0, 2524.0, 14.0, 48.0, 1.5)
    # Side attraction tower silhouette
    b.add_beveled_box("Cladding", +880.0, +320.0, 1080.0, 420.0, 420.0, 620.0, 2.5)
    b.add_tube("GalvSteel", (+880.0, +320.0, 1390.0), (+880.0, +320.0, 1780.0), 8.0, segs=6)
    return b


def build_skyline_airfield_hangar() -> ArchMeshBuilder:
    """Classic British RAF / Silverstone perimeter curved-arch airfield hangar silhouette (34 m x 22 m x 11.5 m)."""
    b = ArchMeshBuilder("SM_ArchKit_Skyline_AirfieldHangar")
    w, d = 3400.0, 2200.0
    # Vertical side walls (Z = -120..+640 cm) + recessed sliding hangar doors
    b.add_beveled_box("Cladding", 0.0, 0.0, 260.0, w, d, 760.0, 3.0)
    b.add_beveled_box("DarkSteel", 0.0, -d * 0.5 - 6.0, 280.0, w - 520.0, 16.0, 560.0, 1.8)
    for dx in (-1100.0, -550.0, 0.0, +550.0, +1100.0):
        b.add_beveled_box("GalvSteel", dx, -d * 0.5 - 16.0, 280.0, 16.0, 14.0, 560.0, 0.8)
    # Curved vaulted roof profile extruded along Y (-d/2..+d/2) -> wait: add_extruded_profile extrudes along X!
    # So build a 7-segment vaulted roof along X (width) with curved arch across Y (depth):
    arch_pts: list[tuple[float, float]] = []
    segs = 10
    for i in range(segs + 1):
        ang = math.pi * (1.0 - i / float(segs))  # pi -> 0
        ay = math.cos(ang) * (d * 0.52)
        az = 635.0 + math.sin(ang) * 490.0
        arch_pts.append((ay, az))
    arch_pts.append((+d * 0.52, 625.0))
    arch_pts.append((-d * 0.52, 625.0))
    b.add_extruded_profile("RoofMetal", arch_pts, -w * 0.51, +w * 0.51, closed=True, cap_ends=True, smooth_profile=True)
    # Rooftop airfield wind/radar mast silhouette
    b.add_tube("GalvSteel", (+1420.0, +680.0, 640.0), (+1420.0, +680.0, 1520.0), 10.0, segs=6)
    return b


def main() -> None:
    builders: list[tuple[str, ArchMeshBuilder]] = [
        ("SM_ArchKit_FIA_TecproBarrier", build_tecpro_barrier()),
        ("SM_ArchKit_FIA_TecproSingleRed", build_tecpro_single("SM_ArchKit_FIA_TecproSingleRed", "TecproRed")),
        ("SM_ArchKit_FIA_TecproSingleWhite", build_tecpro_single("SM_ArchKit_FIA_TecproSingleWhite", "TecproWhite")),
        ("SM_ArchKit_FIA_MarshalPost", build_fia_marshal_post()),
        ("SM_ArchKit_FIA_TVCameraTower", build_tv_camera_tower()),
        ("SM_ArchKit_FIA_ApexCamBox", build_apex_cam_box()),
        ("SM_ArchKit_FIA_Windsock", build_windsock()),
        ("SM_ArchKit_FIA_WindsockMast", build_windsock_mast()),
        ("SM_ArchKit_FIA_WindsockCone", build_windsock_cone()),
        ("SM_ArchKit_FIA_CornerSign", build_corner_sign()),
        ("SM_ArchKit_FIA_PitBollard", build_pit_bollard()),
        ("SM_ArchKit_FIA_DrainageGrate", build_recessed_drainage_grate()),
        ("SM_ArchKit_FIA_TimingLoopCut", build_timing_loop_cut()),
        ("SM_ArchKit_FIA_TimingJunctionBox", build_timing_junction_box()),
        ("SM_ArchKit_FIA_GravelRetainingLip", build_gravel_retaining_lip()),
        # Track 1.1 Wave 1: Shared Modular Paddock Hospitality + Low-Poly Skyline Silhouettes
        ("SM_ArchKit_Paddock_HospitalityA", build_paddock_hospitality_a()),
        ("SM_ArchKit_Paddock_HospitalityB", build_paddock_hospitality_b()),
        ("SM_ArchKit_Skyline_FarTreeWall", build_skyline_far_tree_wall()),
        ("SM_ArchKit_Skyline_MieHill", build_skyline_mie_hill()),
        ("SM_ArchKit_Skyline_ParkPavilion", build_skyline_park_pavilion()),
        ("SM_ArchKit_Skyline_AirfieldHangar", build_skyline_airfield_hangar()),
    ]

    total_tris = 0
    for name, builder in builders:
        out_path = OUT / f"{name}.obj"
        rep = builder.save_obj(out_path)
        n_tris = rep.triangle_count
        total_tris += n_tris
        print(f"  Built {name:36s}: {n_tris:6d} tris  mats={rep.material_slots}")

    build_corner_number_atlas(OUT / "T_ArchKit_CornerNumbers.png")
    print(f"Wave 3 / Track 1.1 Wave 1 details complete: {len(builders)} meshes ({total_tris:,} total tris) + corner atlas in {OUT}")


if __name__ == "__main__":
    main()

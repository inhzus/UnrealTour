"""Import Track 2.0-C Wave 2 Live Venue Materials & Static Meshes (Pit-Exit Light & FIA Timing Tower).

Strictly isolated under /Game/Track/ArchKit/Materials/ and /Game/Track/ArchKit/Meshes/.
NEVER modifies road/asphalt materials, TrackMaterialCore.py, or /Game/Rendering/MPC_TourWeather.

Creates / updates:
  Materials (Nanite + ISM fixed-function, strictly ZERO WPO, ZERO dynamic lights, ZERO RenderTarget):
    - /Game/Track/ArchKit/Materials/M_PitExitLight_Dynamic
        PerInstanceCustomData[0] = StateCode (0=Off, 1=Red, 2=Green)
        PerInstanceCustomData[1] = BlinkPhase (0.25..1.0)
    - /Game/Track/ArchKit/Materials/M_TimingTowerLED_Dynamic
        PerInstanceCustomData[0] = P1 Car Number (0..99)
        PerInstanceCustomData[1] = P2 Car Number (0..99)
        PerInstanceCustomData[2] = P3 Car Number (0..99)
        PerInstanceCustomData[3] = Current Lap (0..99)
        PerInstanceCustomData[4] = FlagCode (0..7, matching EFiaFlagState)
  Meshes (Nanite enabled, NoCollision baked):
    - /Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_PitExitLight
    - /Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_TimingTower

Run headless AFTER python Tools/Track/BuildWave2LiveVenues.py:
    UnrealEditor-Cmd.exe UnrealTour.uproject -RenderOffScreen -nullrhi -nosound -unattended \
        -nop4 -nosplash -stdout -run=pythonscript -script=<abs>/Tools/Track/ImportWave2LiveVenues.py
"""

from __future__ import annotations

from pathlib import Path
import unreal as u

ROOT = Path(__file__).resolve().parents[2]
SRC_DIR = ROOT / "Saved" / "Wave2LiveVenues"
MAT_DIR = "/Game/Track/ArchKit/Materials"
MESH_DIR = "/Game/Track/ArchKit/Meshes"

assets = u.EditorAssetLibrary
tools = u.AssetToolsHelpers.get_asset_tools()
edit = u.MaterialEditingLibrary


def load_mat(name: str):
    path = f"{MAT_DIR}/{name}"
    m = assets.load_asset(path)
    assert m, f"Missing required material {path}"
    return m


def open_mat(name: str):
    path = f"{MAT_DIR}/{name}"
    mat = (
        assets.load_asset(path)
        if assets.does_asset_exist(path)
        else tools.create_asset(name, MAT_DIR, u.Material, u.MaterialFactoryNew())
    )
    edit.delete_all_material_expressions(mat)
    mat.set_editor_property("two_sided", False)
    return mat


def save_mat(mat):
    edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_NANITE)
    edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
    assert assets.save_loaded_asset(mat, False)
    u.log(f"ImportWave2LiveVenues: saved {mat.get_path_name()}")


def node(mat, cls_name: str, x: int, y: int, **props):
    expr = edit.create_material_expression(mat, getattr(u, "MaterialExpression" + cls_name), x, y)
    for k, v in props.items():
        expr.set_editor_property(k, v)
    return expr


def wire(a, b, pin: str, out_ch: str = ""):
    assert edit.connect_material_expressions(a, out_ch, b, pin)


def out(expr, prop: str, ch: str = ""):
    assert edit.connect_material_property(expr, ch, getattr(u.MaterialProperty, "MP_" + prop))


def custom(mat, x: int, y: int, desc: str, code: str, size: int, **sources):
    inputs = []
    for sname in sources:
        pin = u.CustomInput()
        pin.set_editor_property("input_name", sname)
        inputs.append(pin)
    expr = node(
        mat,
        "Custom",
        x,
        y,
        description=desc,
        code=code,
        inputs=inputs,
        output_type=getattr(u.CustomMaterialOutputType, f"CMOT_FLOAT{size}"),
    )
    for sname, src in sources.items():
        n_expr, ch = src if isinstance(src, tuple) else (src, "")
        wire(n_expr, expr, sname, ch)
    return expr


def build_pit_exit_light_material():
    """Build M_PitExitLight_Dynamic: Twin circular AA-filtered FIA Red/Green LED lenses (zero WPO)."""
    mat = open_mat("M_PitExitLight_Dynamic")
    uv0 = node(mat, "TextureCoordinate", -1220, -180, coordinate_index=0)
    cid_state = node(mat, "PerInstanceCustomData", -1220, 0, data_index=0)
    cid_blink = node(mat, "PerInstanceCustomData", -1220, 140, data_index=1)
    try:
        cid_state.set_editor_property("default_value", 2.0)  # Default Green for editor preview
        cid_blink.set_editor_property("default_value", 1.0)
    except Exception:
        pass

    base_col = custom(
        mat,
        -620,
        -240,
        "Pit-exit dark matte faceplate with subtle tinted unlit polycarbonate lens disks",
        """
// Face is 44 cm wide x 100 cm tall -> aspect-correct local coords in cm-like normalized units
float2 pTop = float2((UV.x - 0.5) * 0.44, (UV.y - 0.27) * 1.00);
float2 pBot = float2((UV.x - 0.5) * 0.44, (UV.y - 0.73) * 1.00);
float rTop = length(pTop);
float rBot = length(pBot);
float fw = max(length(fwidth(UV)), 0.004);
float mTop = 1.0 - smoothstep(0.175 - fw, 0.185 + fw, rTop);
float mBot = 1.0 - smoothstep(0.175 - fw, 0.185 + fw, rBot);
float3 housing = float3(0.014, 0.015, 0.017);
float3 redGlass = float3(0.055, 0.012, 0.012);
float3 greenGlass = float3(0.010, 0.048, 0.018);
float3 col = lerp(housing, redGlass, mTop);
col = lerp(col, greenGlass, mBot);
return col;
""",
        3,
        UV=uv0,
    )

    emissive = custom(
        mat,
        -620,
        -40,
        "Twin stacked FIA Pit-Exit LED lenses (State 0=Off, 1=Red, 2=Green; BlinkPhase)",
        """
float state = floor(StateCode + 0.5);
float blink = clamp(Blink, 0.0, 1.0);

// Aspect-correct lens centers on 44 cm x 100 cm signal face (V=0 top, V=1 bottom)
float2 pTop = float2((UV.x - 0.5) * 0.44, (UV.y - 0.27) * 1.00);
float2 pBot = float2((UV.x - 0.5) * 0.44, (UV.y - 0.73) * 1.00);
float rTop = length(pTop);
float rBot = length(pBot);

float fwUV = max(length(fwidth(UV)), 0.004);
float maskTop = 1.0 - smoothstep(0.168 - fwUV, 0.180 + fwUV, rTop);
float maskBot = 1.0 - smoothstep(0.168 - fwUV, 0.180 + fwUV, rBot);

// Discrete circular LED diode array inside each lens with AA far fade (zero shimmer)
float2 diodeGrid = UV * float2(16.0, 36.0);
float2 dLocal = frac(diodeGrid) - float2(0.5, 0.5);
float dFW = max(length(fwidth(diodeGrid)), 0.02);
float dDist = length(dLocal);
float dSharp = 1.0 - smoothstep(0.28 - dFW * 0.45, 0.38 + dFW * 0.45, dDist);
float farFade = smoothstep(0.55, 1.35, dFW);
float diodeMask = lerp(dSharp, 0.58, farFade);

// Radial Fresnel intensity falloff across circular lens
float radialTop = lerp(1.18, 0.78, saturate(rTop / 0.175));
float radialBot = lerp(1.18, 0.78, saturate(rBot / 0.175));

// ACES-safe FIA Red & Green emissive colors
float3 cRed   = float3(1.000, 0.012, 0.018);
float3 cGreen = float3(0.012, 0.940, 0.200);

float3 outCol = float3(0.0, 0.0, 0.0);
if (state > 0.5 && state < 1.5)
{
    // 1: Pit Exit CLOSED (Red)
    outCol = cRed * (7.2 * blink * maskTop * diodeMask * radialTop);
}
else if (state >= 1.5)
{
    // 2: Pit Exit OPEN (Green)
    outCol = cGreen * (6.2 * maskBot * diodeMask * radialBot);
}
return outCol;
""",
        3,
        UV=uv0,
        StateCode=cid_state,
        Blink=cid_blink,
    )

    metallic = node(mat, "Constant", -620, 140, r=0.06)
    specular = node(mat, "Constant", -620, 240, r=0.35)
    rough = node(mat, "Constant", -620, 340, r=0.32)

    out(base_col, "BASE_COLOR")
    out(metallic, "METALLIC")
    out(specular, "SPECULAR")
    out(rough, "ROUGHNESS")
    out(emissive, "EMISSIVE_COLOR")

    # Strictly ZERO WPO: MP_WORLD_POSITION_OFFSET is NOT connected.
    save_mat(mat)
    return mat


def build_timing_tower_led_material():
    """Build M_TimingTowerLED_Dynamic: 1 Hz FIA Ranking/Timing Tower LED matrix (zero WPO, zero RT)."""
    mat = open_mat("M_TimingTowerLED_Dynamic")
    uv0 = node(mat, "TextureCoordinate", -1320, -240, coordinate_index=0)
    cid_p1 = node(mat, "PerInstanceCustomData", -1320, -100, data_index=0)
    cid_p2 = node(mat, "PerInstanceCustomData", -1320, 20, data_index=1)
    cid_p3 = node(mat, "PerInstanceCustomData", -1320, 140, data_index=2)
    cid_lap = node(mat, "PerInstanceCustomData", -1320, 260, data_index=3)
    cid_flag = node(mat, "PerInstanceCustomData", -1320, 380, data_index=4)
    for cid, val in ((cid_p1, 1.0), (cid_p2, 2.0), (cid_p3, 3.0), (cid_lap, 1.0), (cid_flag, 1.0)):
        try:
            cid.set_editor_property("default_value", val)
        except Exception:
            pass

    emissive = custom(
        mat,
        -600,
        -40,
        "1 Hz FIA Timing Tower LED Display (CustomData[0..4]=P1,P2,P3,Lap,FlagCode)",
        """
struct Seg7
{
    float BoxMask(float2 p, float2 c, float2 he, float fw)
    {
        float2 d = abs(p - c) - he;
        float sd = max(d.x, d.y);
        return 1.0 - smoothstep(-fw, fw, sd);
    }

    // Seven-segment digit in local [0..1]x[0..1] cell (y=0 top, y=1 bottom).
    // digit 0..9 -> normal digit; digit < 0 -> center horizontal dash '-'.
    float DrawDigit(float2 q, int d, float fw)
    {
        if (q.x < -0.05 || q.x > 1.05 || q.y < -0.05 || q.y > 1.05) return 0.0;
        float t = 0.115;
        float m = 0.0;
        if (d < 0)
        {
            return BoxMask(q, float2(0.50, 0.50), float2(0.28, t * 0.72), fw);
        }
        // Segment bitmasks: bit0=top(a), bit1=topR(b), bit2=botR(c), bit3=bot(d),
        //                   bit4=botL(e), bit5=topL(f), bit6=mid(g)
        int mask = 0;
        if      (d == 0) mask = 63;
        else if (d == 1) mask = 6;
        else if (d == 2) mask = 91;
        else if (d == 3) mask = 79;
        else if (d == 4) mask = 102;
        else if (d == 5) mask = 109;
        else if (d == 6) mask = 125;
        else if (d == 7) mask = 7;
        else if (d == 8) mask = 127;
        else if (d == 9) mask = 111;

        if ((mask & 1)  != 0) m = max(m, BoxMask(q, float2(0.50, 0.11), float2(0.32, t * 0.65), fw));
        if ((mask & 2)  != 0) m = max(m, BoxMask(q, float2(0.84, 0.30), float2(t * 0.85, 0.18), fw));
        if ((mask & 4)  != 0) m = max(m, BoxMask(q, float2(0.84, 0.70), float2(t * 0.85, 0.18), fw));
        if ((mask & 8)  != 0) m = max(m, BoxMask(q, float2(0.50, 0.89), float2(0.32, t * 0.65), fw));
        if ((mask & 16) != 0) m = max(m, BoxMask(q, float2(0.16, 0.70), float2(t * 0.85, 0.18), fw));
        if ((mask & 32) != 0) m = max(m, BoxMask(q, float2(0.16, 0.30), float2(t * 0.85, 0.18), fw));
        if ((mask & 64) != 0) m = max(m, BoxMask(q, float2(0.50, 0.50), float2(0.30, t * 0.65), fw));
        return m;
    }

    // Capital 'L' glyph for LAP row
    float DrawLetterL(float2 q, float fw)
    {
        if (q.x < -0.05 || q.x > 1.05 || q.y < -0.05 || q.y > 1.05) return 0.0;
        float m = BoxMask(q, float2(0.24, 0.50), float2(0.11, 0.39), fw);
        m = max(m, BoxMask(q, float2(0.54, 0.84), float2(0.34, 0.085), fw));
        return m;
    }

    float DrawTwoDigits(float2 rowUV, int value, float fw)
    {
        // Right side of row: tens in x=[0.46..0.70], ones in x=[0.73..0.97], y=[0.16..0.84]
        float2 qTens = float2((rowUV.x - 0.45) / 0.24, (rowUV.y - 0.16) / 0.68);
        float2 qOnes = float2((rowUV.x - 0.72) / 0.24, (rowUV.y - 0.16) / 0.68);
        if (value <= 0)
        {
            return max(DrawDigit(qTens, -1, fw), DrawDigit(qOnes, -1, fw));
        }
        int clamped = min(value, 99);
        int tens = clamped / 10;
        int ones = clamped - tens * 10;
        float m = DrawDigit(qOnes, ones, fw);
        if (tens > 0)
        {
            m = max(m, DrawDigit(qTens, tens, fw));
        }
        return m;
    }
};

Seg7 seg;

// Subtle dark louver border around active LED panel (Track 3.0 Wave 0: 7% horizontal margin prevents oblique clipping)
float2 uv = (UV - float2(0.07, 0.02)) / float2(0.86, 0.96);
float inPanel = step(0.0, uv.x) * step(uv.x, 1.0) * step(0.0, uv.y) * step(uv.y, 1.0);
float2 p = saturate(uv);

// High-density LED dot pitch with footprint-aware AA fade (zero distant shimmer)
float2 ledGrid = p * float2(48.0, 216.0);
float2 lLocal = frac(ledGrid) - float2(0.5, 0.5);
float lFW = max(length(fwidth(ledGrid)), 0.03);
float lSharp = 1.0 - smoothstep(0.28 - lFW * 0.4, 0.40 + lFW * 0.4, length(lLocal));
float farFade = smoothstep(0.55, 1.35, lFW);
float diodeMask = lerp(lSharp, 0.66, farFade) * inPanel;

// Segment SDF AA width derived from UV footprint
float fw = clamp(length(fwidth(p)) * 1.4, 0.012, 0.08);

int iP1   = (int)floor(clamp(P1Num,   0.0, 99.0) + 0.5);
int iP2   = (int)floor(clamp(P2Num,   0.0, 99.0) + 0.5);
int iP3   = (int)floor(clamp(P3Num,   0.0, 99.0) + 0.5);
int iLap  = (int)floor(clamp(LapNum,  0.0, 99.0) + 0.5);
float fCode = floor(FlagCode + 0.5);

// Standby dark mode when FlagCode == 0 and Lap == 0
if (fCode < 0.5 && iLap <= 0)
{
    return float3(0.0, 0.0, 0.0);
}

// ACES-safe motorsport palette
float3 cGreen  = float3(0.015, 0.900, 0.220);
float3 cYellow = float3(1.000, 0.720, 0.010);
float3 cRed    = float3(0.960, 0.025, 0.028);
float3 cBlue   = float3(0.025, 0.300, 1.000);
float3 cWhite  = float3(0.960, 0.970, 1.000);
float3 cAmber  = float3(1.000, 0.620, 0.060);
float3 cGold   = float3(1.000, 0.780, 0.120);
float3 cSilver = float3(0.760, 0.800, 0.860);
float3 cBronze = float3(0.920, 0.420, 0.140);

float3 col = float3(0.0, 0.0, 0.0);
float inten = 0.0;

// 1. Top Track-Status Header Band (y in [0.01, 0.13])
if (p.y >= 0.01 && p.y <= 0.13)
{
    float2 hUV = float2(p.x, (p.y - 0.01) / 0.12);
    float inner = step(0.04, hUV.x) * step(hUV.x, 0.96) * step(0.10, hUV.y) * step(hUV.y, 0.90);
    if (fCode < 0.5)
    {
        col = float3(0.08, 0.08, 0.09);
        inten = 0.25 * inner;
    }
    else if (fCode < 1.5)
    {
        col = cGreen;
        inten = 4.2 * inner;
    }
    else if (fCode < 3.5)
    {
        col = cYellow;
        inten = 4.8 * inner;
    }
    else if (fCode < 4.5)
    {
        float stripe = fmod(floor(hUV.x * 5.0), 2.0);
        col = (stripe < 0.5) ? cRed : cYellow;
        inten = 4.6 * inner;
    }
    else if (fCode < 5.5)
    {
        col = cBlue;
        inten = 4.6 * inner;
    }
    else if (fCode < 6.5)
    {
        float chk = fmod(floor(hUV.x * 8.0) + floor(hUV.y * 3.0), 2.0);
        col = cWhite;
        inten = (chk < 0.5 ? 4.4 : 0.08) * inner;
    }
    else
    {
        col = cWhite;
        inten = 4.2 * inner;
    }
}
// 2. Row 0 — Current Lap (y in [0.16, 0.34])
else if (p.y >= 0.16 && p.y <= 0.34)
{
    float2 rUV = float2(p.x, (p.y - 0.16) / 0.18);
    float badgeBox = seg.BoxMask(rUV, float2(0.21, 0.50), float2(0.16, 0.36), fw);
    float letterL = seg.DrawLetterL(float2((rUV.x - 0.09) / 0.24, (rUV.y - 0.16) / 0.68), fw);
    float digits = seg.DrawTwoDigits(rUV, iLap, fw);
    float divider = seg.BoxMask(rUV, float2(0.50, 0.96), float2(0.46, 0.025), fw);

    col = lerp(cRed * 0.85, cWhite, saturate(letterL));
    float badgeInten = lerp(1.6, 4.4, saturate(letterL)) * badgeBox;
    float digInten = 4.8 * digits;
    if (digInten > badgeInten)
    {
        col = cAmber;
        inten = digInten;
    }
    else
    {
        inten = badgeInten;
    }
    if (divider > 0.5 && inten < 0.4)
    {
        col = cSilver;
        inten = 0.55;
    }
}
// 3. Row 1 — P1 Leader (y in [0.37, 0.56])
else if (p.y >= 0.37 && p.y <= 0.56)
{
    float2 rUV = float2(p.x, (p.y - 0.37) / 0.19);
    float badgeBox = seg.BoxMask(rUV, float2(0.21, 0.50), float2(0.16, 0.36), fw);
    float rankNum = seg.DrawDigit(float2((rUV.x - 0.09) / 0.24, (rUV.y - 0.16) / 0.68), 1, fw);
    float digits = seg.DrawTwoDigits(rUV, iP1, fw);
    float divider = seg.BoxMask(rUV, float2(0.50, 0.96), float2(0.46, 0.02), fw);

    float rankMask = saturate(rankNum);
    float badgeInten = lerp(1.25, 4.60, rankMask) * badgeBox;
    float digInten = (iP1 > 0 ? 5.0 : 1.4) * digits;
    if (digInten > badgeInten)
    {
        col = cWhite;
        inten = digInten;
    }
    else
    {
        col = lerp(cGold * 0.72, cWhite, rankMask);
        inten = badgeInten;
    }
    if (divider > 0.5 && inten < 0.4)
    {
        col = cSilver;
        inten = 0.45;
    }
}
// 4. Row 2 — P2 (y in [0.59, 0.78])
else if (p.y >= 0.59 && p.y <= 0.78)
{
    float2 rUV = float2(p.x, (p.y - 0.59) / 0.19);
    float badgeBox = seg.BoxMask(rUV, float2(0.21, 0.50), float2(0.16, 0.36), fw);
    float rankNum = seg.DrawDigit(float2((rUV.x - 0.09) / 0.24, (rUV.y - 0.16) / 0.68), 2, fw);
    float digits = seg.DrawTwoDigits(rUV, iP2, fw);
    float divider = seg.BoxMask(rUV, float2(0.50, 0.96), float2(0.46, 0.02), fw);

    float rankMask = saturate(rankNum);
    float badgeInten = lerp(1.05, 4.40, rankMask) * badgeBox;
    float digInten = (iP2 > 0 ? 4.6 : 1.2) * digits;
    if (digInten > badgeInten)
    {
        col = cWhite;
        inten = digInten;
    }
    else
    {
        col = lerp(float3(0.32, 0.38, 0.46), cWhite, rankMask);
        inten = badgeInten;
    }
    if (divider > 0.5 && inten < 0.4)
    {
        col = cSilver;
        inten = 0.45;
    }
}
// 5. Row 3 — P3 (y in [0.81, 0.99])
else if (p.y >= 0.81 && p.y <= 0.99)
{
    float2 rUV = float2(p.x, (p.y - 0.81) / 0.18);
    float badgeBox = seg.BoxMask(rUV, float2(0.21, 0.50), float2(0.16, 0.36), fw);
    float rankNum = seg.DrawDigit(float2((rUV.x - 0.09) / 0.24, (rUV.y - 0.16) / 0.68), 3, fw);
    float digits = seg.DrawTwoDigits(rUV, iP3, fw);

    float rankMask = saturate(rankNum);
    float badgeInten = lerp(1.15, 4.40, rankMask) * badgeBox;
    float digInten = (iP3 > 0 ? 4.6 : 1.2) * digits;
    if (digInten > badgeInten)
    {
        col = cWhite;
        inten = digInten;
    }
    else
    {
        col = lerp(cBronze * 0.68, cWhite, rankMask);
        inten = badgeInten;
    }
}

return col * (inten * diodeMask);
""",
        3,
        UV=uv0,
        P1Num=cid_p1,
        P2Num=cid_p2,
        P3Num=cid_p3,
        LapNum=cid_lap,
        FlagCode=cid_flag,
    )

    base_col = node(mat, "Constant3Vector", -600, -240, constant=u.LinearColor(0.012, 0.013, 0.015, 1.0))
    metallic = node(mat, "Constant", -600, 140, r=0.05)
    specular = node(mat, "Constant", -600, 240, r=0.28)
    rough = node(mat, "Constant", -600, 340, r=0.46)

    out(base_col, "BASE_COLOR")
    out(metallic, "METALLIC")
    out(specular, "SPECULAR")
    out(rough, "ROUGHNESS")
    out(emissive, "EMISSIVE_COLOR")

    # Strictly ZERO WPO: MP_WORLD_POSITION_OFFSET is NOT connected.
    save_mat(mat)
    return mat


def import_obj(mesh_name: str, mat_map: dict, *, gen_df: bool = False):
    obj_path = SRC_DIR / f"{mesh_name}.obj"
    assert obj_path.is_file(), f"Missing OBJ: {obj_path}; run python Tools/Track/BuildWave2LiveVenues.py first!"

    opts = u.FbxImportUI()
    opts.import_materials = False
    opts.import_textures = False
    opts.automated_import_should_detect_type = False
    opts.mesh_type_to_import = u.FBXImportType.FBXIT_STATIC_MESH
    data = opts.static_mesh_import_data
    data.auto_generate_collision = False
    data.generate_lightmap_u_vs = False
    data.build_nanite = True
    data.normal_import_method = u.FBXNormalImportMethod.FBXNIM_IMPORT_NORMALS
    data.import_rotation = u.Rotator(0.0, 0.0, 0.0)

    task = u.AssetImportTask()
    task.filename = str(obj_path.resolve())
    task.destination_path = MESH_DIR
    task.destination_name = mesh_name
    task.replace_existing = True
    task.automated = True
    task.save = True
    task.options = opts
    tools.import_asset_tasks([task])

    mesh = assets.load_asset(f"{MESH_DIR}/{mesh_name}")
    assert mesh, f"Failed importing {MESH_DIR}/{mesh_name}"
    slots = mesh.get_editor_property("static_materials")
    for idx, slot in enumerate(slots):
        sname = str(slot.get_editor_property("material_slot_name"))
        chosen = mat_map.get(sname)
        if not chosen:
            for k, v in mat_map.items():
                if k.lower() in sname.lower():
                    chosen = v
                    break
        assert chosen, f"Unmapped material slot '{sname}' on {mesh_name}"
        mesh.set_material(idx, chosen)

    ns = mesh.get_editor_property("nanite_settings")
    ns.enabled = True
    ns.fallback_relative_error = 1.0
    mesh.set_editor_property("nanite_settings", ns)
    try:
        mesh.set_editor_property("generate_mesh_distance_field", gen_df)
        mesh.set_editor_property("support_ray_tracing", False)
    except Exception:
        pass
    assert assets.save_loaded_asset(mesh, False)
    box = mesh.get_bounding_box()
    u.log(
        f"Imported {MESH_DIR}/{mesh_name} (Nanite=True) "
        f"bounds X=[{box.min.x:.0f}..{box.max.x:.0f}] Y=[{box.min.y:.0f}..{box.max.y:.0f}] Z=[{box.min.z:.0f}..{box.max.z:.0f}]"
    )
    return mesh


def main():
    m_pit = build_pit_exit_light_material()
    m_tower = build_timing_tower_led_material()

    mat_map = {
        "Concrete": load_mat("MI_Arch_Concrete"),
        "DarkSteel": load_mat("MI_Arch_DarkSteel"),
        "GalvSteel": load_mat("MI_Arch_GalvSteel"),
        "Cladding": load_mat("MI_Arch_Cladding"),
        "HazardYellow": load_mat("MI_Arch_HazardYellow"),
        "TecproRed": load_mat("MI_Arch_TecproRed"),
        "SafetyOrange": load_mat("MI_Arch_SafetyOrange"),
        "PitExitLightFace": m_pit,
        "TimingTowerLED": m_tower,
    }

    import_obj("SM_ArchKit_FIA_PitExitLight", mat_map, gen_df=False)
    import_obj("SM_ArchKit_FIA_TimingTower", mat_map, gen_df=False)
    u.log("ImportWave2LiveVenues: Successfully built materials & imported PitExitLight + TimingTower!")


if __name__ == "__main__":
    main()

"""Import SM_ShowroomGallery into /Game/Surface and build luminous GT7-style
architectural gallery materials (satin polished concrete floor, warm-grey
architectural concrete piers, brushed aluminum mullions, glowing linear softbox
light banks, and luminous frosted clerestory panels).

Run after BuildShowroomGallery.py:
  UnrealEditor-Cmd.exe UnrealTour.uproject -nullrhi -nosound -unattended -nosplash -nop4 \
      -run=pythonscript -script=Tools/ImportShowroomGallery.py
"""
import os
from pathlib import Path
import sys
import unreal as u

SHOWROOM_FLOOR_ONLY = os.environ.get("SHOWROOM_FLOOR_ONLY") == "1"

ROOT = Path(__file__).resolve().parents[1]
FBX = ROOT / "Saved" / "ShowroomGallery" / "SM_ShowroomGallery.fbx"
DEST = "/Game/Surface"

assets = u.EditorAssetLibrary
tools = u.AssetToolsHelpers.get_asset_tools()
edit = u.MaterialEditingLibrary
noise = assets.load_asset("/Engine/EngineMaterials/Good64x64TilingNoiseHighFreq")


def new_material(name):
    path = f"{DEST}/{name}"
    m = (
        assets.load_asset(path)
        if assets.does_asset_exist(path)
        else tools.create_asset(name, DEST, u.Material, u.MaterialFactoryNew())
    )
    edit.delete_all_material_expressions(m)
    m.set_editor_property("material_domain", u.MaterialDomain.MD_SURFACE)
    m.set_editor_property("blend_mode", u.BlendMode.BLEND_OPAQUE)
    m.set_editor_property("shading_model", u.MaterialShadingModel.MSM_DEFAULT_LIT)
    m.set_editor_property("two_sided", False)
    return m


def node(mat, kind, x, y, **props):
    n = edit.create_material_expression(mat, getattr(u, "MaterialExpression" + kind), x, y)
    for k, v in props.items():
        n.set_editor_property(k, v)
    return n


def wire(a, b, pin, out=""):
    assert edit.connect_material_expressions(a, out, b, pin)


def output(n, prop, out=""):
    assert edit.connect_material_property(n, out, getattr(u.MaterialProperty, "MP_" + prop))


def custom(mat, x, y, label, code, size, **sources):
    inputs = []
    for name in sources:
        pin = u.CustomInput()
        pin.set_editor_property("input_name", name)
        inputs.append(pin)
    n = node(
        mat, "Custom", x, y,
        description=label,
        code=code,
        inputs=inputs,
        output_type=getattr(u.CustomMaterialOutputType, "CMOT_FLOAT" + str(size)),
    )
    for name, src in sources.items():
        expr, ch = src if isinstance(src, tuple) else (src, "")
        wire(expr, n, name, ch)
    return n


def save(mat):
    edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_NANITE)
    assert assets.save_loaded_asset(mat, False)
    u.log("Saved " + mat.get_name())


# ------------------------------------------------------- 0. M_ShowroomFloor
# Satin polished architectural light-slate concrete (GT7 Brand Central / Porsche
# Museum aesthetic): large-format 2.4 m expansion joints, subtle hand-trowel clouding,
# crisp satin reflection (roughness 0.24..0.34), balanced mid-light luminance so
# black tires, carbon splitters, and contact AO ground cleanly with unmistakable contrast.
mat_floor = new_material("M_ShowroomFloor")
uv = node(mat_floor, "TextureCoordinate", -1450, -100)

fine_uv = node(mat_floor, "Multiply", -1150, 80)
wire(uv, fine_uv, "A")
wire(node(mat_floor, "Constant", -1380, 140, r=2.6), fine_uv, "B")
fine_t = node(mat_floor, "TextureSample", -900, 80, texture=noise,
              sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_GRAYSCALE)
wire(fine_uv, fine_t, "UVs")

macro_uv = node(mat_floor, "Multiply", -1150, 320)
wire(uv, macro_uv, "A")
wire(node(mat_floor, "Constant", -1380, 380, r=0.32), macro_uv, "B")
macro_t = node(mat_floor, "TextureSample", -900, 320, texture=noise,
               sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_GRAYSCALE)
wire(macro_uv, macro_t, "UVs")

output(custom(
    mat_floor, -440, -240, "Satin polished architectural concrete tiles",
    """
// Large-format 2.4 m architectural concrete slab seams (UV is already in 2.4 m tiles)
float2 f = abs(frac(UV + 0.5) - 0.5);
float2 fw = max(fwidth(UV), float2(0.002, 0.002));
float seamX = 1.0 - smoothstep(0.003, 0.009 + fw.x * 1.4, f.x);
float seamY = 1.0 - smoothstep(0.003, 0.009 + fw.y * 1.4, f.y);
float seam = max(seamX, seamY) * (1.0 - smoothstep(0.08, 0.35, max(fw.x, fw.y)));
// Subtle slab-to-slab tonal variation + organic trowel mottling
float2 cell = floor(UV + 0.5);
float tileRand = frac(sin(dot(cell, float2(127.1, 311.7))) * 43758.5453);
float trowel = 0.88 + 0.14 * (Macro - 0.5) + 0.08 * (Fine - 0.5) + 0.05 * (tileRand - 0.5);
// Deep honed architectural basalt-slate concrete (GT7 Brand Central / Porsche Studio
// aesthetic): anchors grounding shadows cleanly while making EVERY paint — from Pearl White
// and Alba Pearl to Lightning Yellow, Iron Dames #83, Space Silver & Obsidian Black — pop!
float3 concrete = float3(0.040, 0.043, 0.049) * trowel;
return concrete * (1.0 - 0.34 * seam);
""", 3, UV=uv, Fine=(fine_t, "R"), Macro=(macro_t, "R"),
), "BASE_COLOR")

output(custom(
    mat_floor, -440, 20, "Satin honed concrete roughness (Visuals 3.2A continuous HWRT band)",
    """
float2 f = abs(frac(UV + 0.5) - 0.5);
float seam = 1.0 - smoothstep(0.003, 0.011, min(f.x, f.y));
// Visuals 3.2A: Keep 100% of honed basalt slab faces cleanly inside the Showroom HWRT band
// (< ShowroomMaxRoughnessToTraceReflections = 0.28) so trowel variation never straddles the
// HWRT/RadianceCache cutoff, while preserving a restrained satin honed concrete finish (0.232..0.274).
float slabR = clamp(0.256 + (Macro - 0.5) * 0.032 + (Fine - 0.5) * 0.016, 0.232, 0.274);
return lerp(slabR, 0.58, seam);
""", 1, UV=uv, Fine=(fine_t, "R"), Macro=(macro_t, "R"),
), "ROUGHNESS")

output(node(mat_floor, "Constant", -440, 220, r=0.44), "SPECULAR")
output(node(mat_floor, "Constant", -440, 340, r=0.02), "METALLIC")

output(custom(
    mat_floor, -440, 480, "Subtle concrete micro-normal",
    """
float nx = (Fine - 0.5) * 0.045 + (Macro - 0.5) * 0.030;
float ny = (Macro - 0.5) * 0.045 - (Fine - 0.5) * 0.025;
return normalize(float3(nx, ny, 1.0));
""", 3, Fine=(fine_t, "R"), Macro=(macro_t, "R"),
), "NORMAL")
save(mat_floor)
if SHOWROOM_FLOOR_ONLY:
    u.log("[Visuals32A] SHOWROOM_FLOOR_ONLY=1 complete (M_ShowroomFloor updated cleanly).")
    sys.exit(0)

# ------------------------------------------------------- 1. M_GalleryConcrete
# Calm museum-grade architectural warm-grey limestone for piers, plinth, roof & backdrop wall.
mat_arch = new_material("M_GalleryConcrete")
uv_a = node(mat_arch, "TextureCoordinate", -1250, -100)
n_uv = node(mat_arch, "Multiply", -980, 120)
wire(uv_a, n_uv, "A")
wire(node(mat_arch, "Constant", -1200, 180, r=1.4), n_uv, "B")
n_t = node(mat_arch, "TextureSample", -740, 120, texture=noise,
           sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_GRAYSCALE)
wire(n_uv, n_t, "UVs")
output(custom(
    mat_arch, -380, -200, "Architectural warm-grey limestone",
    """
float2 seam = abs(frac(UV * 1.0 + 0.5) - 0.5);
float joint = 1.0 - smoothstep(0.002, 0.009, min(seam.x, seam.y));
float3 col = float3(0.245, 0.250, 0.260) * (0.94 + 0.12 * (Grain - 0.5));
return col * (1.0 - 0.16 * joint);
""", 3, UV=uv_a, Grain=(n_t, "R"),
), "BASE_COLOR")
output(custom(mat_arch, -380, 40, "Concrete roughness", "return clamp(0.76 + (Grain - 0.5) * 0.10, 0.66, 0.88);", 1, Grain=(n_t, "R")), "ROUGHNESS")
output(node(mat_arch, "Constant", -380, 200, r=0.32), "SPECULAR")
output(node(mat_arch, "Constant", -380, 320, r=0.0), "METALLIC")
save(mat_arch)

# ------------------------------------------------------- 2. M_GalleryMetal
# Sleek dark-anodized satin titanium-aluminum for mullions, rig bezel & turntable ring.
mat_metal = new_material("M_GalleryMetal")
output(node(mat_metal, "Constant3Vector", -380, -180, constant=u.LinearColor(0.24, 0.255, 0.28, 1.0)), "BASE_COLOR")
output(node(mat_metal, "Constant", -380, 0, r=0.28), "ROUGHNESS")
output(node(mat_metal, "Constant", -380, 120, r=0.86), "METALLIC")
output(node(mat_metal, "Constant", -380, 240, r=0.58), "SPECULAR")
save(mat_metal)

# ------------------------------------------------------- 3. M_ShowroomSoftbox
# Smoothly feathered continuous overhead automotive studio diffuser canopy (paints one silky,
# uninterrupted GT7 highlight ribbon along clearcoat paint & glazing with ZERO zebra stripes).
mat_soft = new_material("M_ShowroomSoftbox")
mat_soft.set_editor_property("shading_model", u.MaterialShadingModel.MSM_UNLIT)
s_uv = node(mat_soft, "TextureCoordinate", -960, 200)
s_col = node(mat_soft, "VectorParameter", -720, -140, parameter_name="SoftboxColor",
             default_value=u.LinearColor(1.0, 0.985, 0.965, 1.0))
s_int = node(mat_soft, "ScalarParameter", -720, 40, parameter_name="Intensity", default_value=4.2)
output(custom(
    mat_soft, -340, 0, "Feathered automotive studio softbox diffuser",
    """
float2 edge = smoothstep(0.0, 0.18, UV) * smoothstep(0.0, 0.18, 1.0 - UV);
float grad = 0.25 + 0.75 * (edge.x * edge.y);
return Col * Int * grad;
""", 3, UV=s_uv, Col=(s_col, ""), Int=s_int,
), "EMISSIVE_COLOR")
save(mat_soft)

# ------------------------------------------------------- 4. M_GalleryClerestory
# Subtle warm architectural cove reveal & upper gallery frosted diffuser.
mat_glass = new_material("M_GalleryClerestory")
output(node(mat_glass, "Constant3Vector", -380, -200, constant=u.LinearColor(0.50, 0.52, 0.55, 1.0)), "BASE_COLOR")
output(node(mat_glass, "Constant", -380, -40, r=0.24), "ROUGHNESS")
output(node(mat_glass, "Constant", -380, 80, r=0.02), "METALLIC")
output(node(mat_glass, "Constant", -380, 200, r=0.52), "SPECULAR")
output(node(mat_glass, "Constant3Vector", -380, 340, constant=u.LinearColor(0.56, 0.54, 0.50, 1.0)), "EMISSIVE_COLOR")
save(mat_glass)

# ------------------------------------------------------- Import Static Mesh
assert FBX.is_file(), f"Missing {FBX}; run BuildShowroomGallery.py first"
opts = u.FbxImportUI()
opts.import_materials = opts.import_textures = False
opts.automated_import_should_detect_type = False
opts.mesh_type_to_import = u.FBXImportType.FBXIT_STATIC_MESH
data = opts.static_mesh_import_data
data.auto_generate_collision = data.generate_lightmap_u_vs = False
data.build_nanite = True
data.normal_import_method = u.FBXNormalImportMethod.FBXNIM_IMPORT_NORMALS

task = u.AssetImportTask()
task.filename = str(FBX)
task.destination_path = DEST
task.destination_name = "SM_ShowroomGallery"
task.replace_existing = task.automated = task.save = True
task.options = opts
tools.import_asset_tasks([task])

mesh = assets.load_asset(f"{DEST}/SM_ShowroomGallery")
assert mesh, "Failed to import SM_ShowroomGallery"

slot_map = {
    "galleryfloor": mat_floor,
    "concretearch": mat_arch,
    "brushedmetal": mat_metal,
    "softboxlight": mat_soft,
    "frostedglass": mat_glass,
}
slots = mesh.get_editor_property("static_materials")
for idx, slot in enumerate(slots):
    sname = str(slot.get_editor_property("material_slot_name")).lower()
    matched = mat_arch
    for key, mat_obj in slot_map.items():
        if key in sname:
            matched = mat_obj
            break
    mesh.set_material(idx, matched)

ns = mesh.get_editor_property("nanite_settings")
ns.enabled = True
ns.fallback_relative_error = 1.0
mesh.set_editor_property("nanite_settings", ns)
assert assets.save_loaded_asset(mesh, False)
bounds = mesh.get_bounding_box()
u.log(f"Imported Nanite SM_ShowroomGallery size=({bounds.max.x-bounds.min.x:.0f}, {bounds.max.y-bounds.min.y:.0f}, {bounds.max.z-bounds.min.z:.0f})cm")

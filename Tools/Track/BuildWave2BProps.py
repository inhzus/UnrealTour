"""Build Wave 2B curated Sketchfab CC-BY 4.0 trackside operational & paddock hero props
into de-branded, real-world scaled, Nanite-ready FBX meshes + <=1024 px PBR textures.

Run under headless Blender 5.3 from the repository root:

    & 'C:\\Program Files\\Blender Foundation\\Blender 5.3\\blender.exe' `
        -b --factory-startup --python-exit-code 1 -P Tools/Track/BuildWave2BProps.py

Sources (all CC Attribution 4.0, downloaded via Tools/Sketchfab/sketchfab.ps1 into
Saved/Sketchfab/wave2b/<key>/; attribution copies in Docs/TrackUpgrade/sketchfab/
and full entries in CREDITS.md):
  - telehandler  bf47ad2e581d4850ba73b45aa0f88040  doty_aecom
  - towtruck     ca8895c45272400d96388278900d388a  tonielpro520
  - medicalvan   5788a290ddb5483fbbd5831aeef829a1  tonielpro520
  - marshalbooth 4f557163e6ad4a63ad12c9182ceba0be  AspectStudio
  - canopytent   ae30d77f5f9049b19a4dbbdc74497b84  xyzdisplayscloud
  - transporter  51797d86753e4192a66eb4dabf23ff40  vividvision0274
  - tirerack     4e0b5d0b53824096878a96a0be0bf74c  horrd
  - monitor      bb9d6552c2604ef19fa3d879ca6642e7  dub12

Outputs into Saved/Wave2BProps/ (git-ignored):
  SM_RecoveryTelehandler.fbx
  SM_RecoveryFlatbed.fbx
  SM_MedicalVan.fbx
  SM_MarshalHut.fbx
  SM_HospitalityTent.fbx
  SM_RaceTransporter.fbx
  SM_TyreRack.fbx
  SM_PitWallTelemetryStand.fbx
  T_*.png (<= 1024 px), manifest.json
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import bpy
import bmesh
from mathutils import Matrix, Vector

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "Saved" / "Sketchfab" / "wave2b"
OUT = ROOT / "Saved" / "Wave2BProps"
OUT.mkdir(parents=True, exist_ok=True)
MAX_TEX = 1024


def reset_scene():
    bpy.ops.wm.read_factory_settings(use_empty=True)


def save_resized_texture(src_path: Path, dest_path: Path, is_non_color: bool = False):
    if not src_path.is_file():
        raise SystemExit(f"Missing texture {src_path}")
    img = bpy.data.images.load(str(src_path))
    if is_non_color:
        img.colorspace_settings.name = "Non-Color"
    w, h = img.size
    _ = img.pixels[0]
    if max(w, h) > MAX_TEX:
        sc = MAX_TEX / float(max(w, h))
        img.scale(max(1, int(round(w * sc))), max(1, int(round(h * sc))))
        _ = img.pixels[0]
    img.filepath_raw = str(dest_path)
    img.file_format = "PNG"
    img.save()
    bpy.data.images.remove(img)
    return dest_path.name


def import_gltf_meshes(pkg_key: str) -> list:
    gltf = SRC / pkg_key / "scene.gltf"
    if not gltf.is_file():
        raise SystemExit(f"Missing {gltf}; download via Tools/Sketchfab/sketchfab.ps1 first.")
    bpy.ops.import_scene.gltf(filepath=str(gltf))
    bpy.context.view_layer.update()
    meshes = [o for o in bpy.data.objects if o.type == "MESH"]
    if not meshes:
        raise SystemExit(f"{pkg_key}: no mesh objects imported")
    # Bake world transforms into mesh data and unparent cleanly
    for o in meshes:
        mw = o.matrix_world.copy()
        o.parent = None
        o.matrix_world = Matrix.Identity(4)
        o.data = o.data.copy()
        o.data.transform(mw)
    bpy.context.view_layer.update()
    return meshes


def material_base_color(mat) -> tuple[float, float, float]:
    if mat and mat.node_tree:
        for n in mat.node_tree.nodes:
            if n.type == "BSDF_PRINCIPLED":
                c = n.inputs["Base Color"].default_value
                return (float(c[0]), float(c[1]), float(c[2]))
    return (0.5, 0.5, 0.5)


def join_and_remap_materials(meshes: list, name: str, slot_classifier):
    """Join all meshes into one object and remap arbitrary source materials into a compact,
    de-branded set of semantic Unreal material slot names via slot_classifier(mat_name, rgb)."""
    slot_mats: dict[str, bpy.types.Material] = {}

    def get_slot_mat(slot_name: str):
        m = slot_mats.get(slot_name)
        if m is None:
            m = bpy.data.materials.new(name=slot_name)
            slot_mats[slot_name] = m
        return m

    for o in meshes:
        me = o.data
        if not me.materials:
            me.materials.append(get_slot_mat("DarkSteel"))
        else:
            for idx, m in enumerate(list(me.materials)):
                mname = m.name if m else ""
                rgb = material_base_color(m)
                target = slot_classifier(mname, rgb)
                me.materials[idx] = get_slot_mat(target)

    bpy.ops.object.select_all(action="DESELECT")
    for o in meshes:
        o.select_set(True)
    bpy.context.view_layer.objects.active = meshes[0]
    if len(meshes) > 1:
        bpy.ops.object.join()
    obj = bpy.context.view_layer.objects.active
    obj.name = name
    obj.data.name = name

    # Remove duplicate material slots pointing to the same material
    bpy.ops.object.material_slot_remove_unused()
    return obj


def add_box_to_bmesh(bm, cx, cy, cz, sx, sy, sz, mat_idx, rot_x=0.0, rot_y=0.0, rot_z=0.0):
    m = (
        Matrix.Translation((cx, cy, cz))
        @ Matrix.Rotation(math.radians(rot_z), 4, "Z")
        @ Matrix.Rotation(math.radians(rot_y), 4, "Y")
        @ Matrix.Rotation(math.radians(rot_x), 4, "X")
        @ Matrix.Diagonal((sx, sy, sz, 1.0))
    )
    res = bmesh.ops.create_cube(bm, size=1.0, matrix=m)
    vset = set(res["verts"])
    for f in bm.faces:
        if all(v in vset for v in f.verts):
            f.material_index = mat_idx


def add_cyl_to_bmesh(bm, cx, cy, cz, r1, r2, depth, segs, mat_idx, rot_x=0.0, rot_y=0.0, rot_z=0.0):
    m = (
        Matrix.Translation((cx, cy, cz))
        @ Matrix.Rotation(math.radians(rot_z), 4, "Z")
        @ Matrix.Rotation(math.radians(rot_y), 4, "Y")
        @ Matrix.Rotation(math.radians(rot_x), 4, "X")
    )
    res = bmesh.ops.create_cone(
        bm, cap_ends=True, cap_tris=False, segments=segs, radius1=r1, radius2=r2, depth=depth, matrix=m
    )
    vset = set(res["verts"])
    for f in bm.faces:
        if all(v in vset for v in f.verts):
            f.material_index = mat_idx


def ensure_slot_index(obj, slot_name: str) -> int:
    for idx, m in enumerate(obj.data.materials):
        if m and m.name == slot_name:
            return idx
    mat = bpy.data.materials.get(slot_name) or bpy.data.materials.new(name=slot_name)
    obj.data.materials.append(mat)
    return len(obj.data.materials) - 1


def normalize_object(obj, target_scale: float = 1.0, rot_z_deg: float = 0.0, ground_z: float = 0.0, decimate_to_tris: int = 0):
    me = obj.data
    if abs(rot_z_deg) > 1e-4:
        me.transform(Matrix.Rotation(math.radians(rot_z_deg), 4, "Z"))
    pts = [v.co for v in me.vertices]
    min_x = min(p.x for p in pts)
    max_x = max(p.x for p in pts)
    min_y = min(p.y for p in pts)
    max_y = max(p.y for p in pts)
    min_z = min(p.z for p in pts)
    cx = 0.5 * (min_x + max_x)
    cy = 0.5 * (min_y + max_y)
    me.transform(
        Matrix.Translation((0.0, 0.0, ground_z))
        @ Matrix.Scale(target_scale, 4)
        @ Matrix.Translation((-cx, -cy, -min_z))
    )
    me.update()

    if decimate_to_tris > 0:
        me.calc_loop_triangles()
        cur = len(me.loop_triangles)
        if cur > decimate_to_tris:
            ratio = max(0.18, min(0.95, float(decimate_to_tris) / float(cur)))
            bpy.ops.object.select_all(action="DESELECT")
            obj.select_set(True)
            bpy.context.view_layer.objects.active = obj
            mod = obj.modifiers.new("Wave2BDecimate", "DECIMATE")
            mod.ratio = ratio
            mod.use_collapse_triangulate = True
            bpy.ops.object.modifier_apply(modifier=mod.name)
            me = obj.data

    # Ensure clean box UVs for any vertices lacking UV layer
    if not me.uv_layers:
        uv_layer = me.uv_layers.new(name="UVMap")
        for poly in me.polygons:
            n = poly.normal
            ax, ay, az = abs(n.x), abs(n.y), abs(n.z)
            for li in poly.loop_indices:
                co = me.vertices[me.loops[li].vertex_index].co
                if az >= ax and az >= ay:
                    u, v = co.x * 0.5, co.y * 0.5
                elif ax >= ay:
                    u, v = co.y * 0.5, co.z * 0.5
                else:
                    u, v = co.x * 0.5, co.z * 0.5
                uv_layer.data[li].uv = (u, v)
    me.update()


def export_fbx(obj, name: str, textures: dict | None = None) -> dict:
    me = obj.data
    me.calc_loop_triangles()
    tris = len(me.loop_triangles)
    pts = [v.co for v in me.vertices]
    bounds_cm = [
        round(min(p.x for p in pts) * 100.0, 1),
        round(max(p.x for p in pts) * 100.0, 1),
        round(min(p.y for p in pts) * 100.0, 1),
        round(max(p.y for p in pts) * 100.0, 1),
        round(min(p.z for p in pts) * 100.0, 1),
        round(max(p.z for p in pts) * 100.0, 1),
    ]
    slots = [m.name for m in me.materials if m]
    bpy.ops.object.select_all(action="DESELECT")
    obj.select_set(True)
    bpy.context.view_layer.objects.active = obj
    dest = OUT / f"{name}.fbx"
    bpy.ops.export_scene.fbx(
        filepath=str(dest),
        use_selection=True,
        object_types={"MESH"},
        mesh_smooth_type="FACE",
        bake_anim=False,
    )
    print(f"Exported {name}: tris={tris:,} bounds_cm={bounds_cm} slots={slots}")
    return {
        "name": name,
        "triangles": tris,
        "bounds_cm": bounds_cm,
        "slots": slots,
        "textures": textures or {},
    }


# ==============================================================================
# 1. SM_RecoveryTelehandler (CC-BY doty_aecom Telehandler bf47ad2e)
# ==============================================================================
def build_telehandler() -> dict:
    reset_scene()
    meshes = import_gltf_meshes("telehandler")

    def classify(mname: str, rgb: tuple[float, float, float]) -> str:
        ml = mname.lower()
        r, g, b = rgb
        if "banden" in ml or "tire" in ml or "tyre" in ml or "rubber" in ml:
            return "Rubber"
        if "glass" in ml or "window" in ml or (b > 0.45 and r < 0.15 and g < 0.25):
            return "Glass"
        if r > 0.65 and g < 0.20 and b < 0.15:
            return "RedAccent"
        # Yellow / orange safety recovery machinery body
        if r > 0.72 and g > 0.35 and b < 0.25:
            return "BodyYellow"
        lum = 0.299 * r + 0.587 * g + 0.114 * b
        if lum < 0.24:
            return "DarkSteel"
        if lum > 0.65:
            return "GalvSteel"
        return "DarkSteel"

    obj = join_and_remap_materials(meshes, "SM_RecoveryTelehandler", classify)
    # Native (8.81, 5.47, 7.36)m -> scale 0.80 -> realistic ~7.05 m long x 4.38 m wide x 5.89 m elevated boom!
    normalize_object(obj, target_scale=0.80, rot_z_deg=0.0, ground_z=0.0, decimate_to_tris=62000)

    # Add crisp FIA amber rooftop safety beacon atop cab
    amber_idx = ensure_slot_index(obj, "AmberLight")
    dark_idx = ensure_slot_index(obj, "DarkSteel")
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    add_cyl_to_bmesh(bm, -0.35, -0.55, 2.55, 0.12, 0.12, 0.08, 12, dark_idx)
    add_cyl_to_bmesh(bm, -0.35, -0.55, 2.66, 0.10, 0.09, 0.16, 12, amber_idx)
    bm.to_mesh(obj.data)
    bm.free()
    obj.data.update()
    return export_fbx(obj, "SM_RecoveryTelehandler")


# ==============================================================================
# 2. SM_RecoveryFlatbed (CC-BY tonielpro520 2012 Sprinter Tow ca8895c4)
# ==============================================================================
def build_recovery_flatbed() -> dict:
    reset_scene()
    meshes = import_gltf_meshes("towtruck")

    def classify(mname: str, rgb: tuple[float, float, float]) -> str:
        ml = mname.lower()
        r, g, b = rgb
        if "tire" in ml or "tyre" in ml or "rubber" in ml or "wheel" in ml:
            return "Rubber"
        if "glass" in ml or "wind" in ml or "window" in ml:
            return "Glass"
        if "amber" in ml or "orange" in ml or (r > 0.78 and 0.25 < g < 0.75 and b < 0.20):
            return "AmberLight"
        if "red" in ml or "tail" in ml or (r > 0.65 and g < 0.20 and b < 0.20):
            return "RedAccent"
        if "aluminum" in ml or "fencing" in ml or "diamond" in ml or "chrome" in ml:
            return "GalvSteel"
        if "white" in ml or "steel_textured_white" in ml or (r > 0.85 and g > 0.85 and b > 0.85):
            return "BodyYellow"  # FIA motorsport recovery yellow flatbed cab!
        lum = 0.299 * r + 0.587 * g + 0.114 * b
        if lum < 0.18:
            return "Rubber" if "blk" in ml else "DarkSteel"
        if lum > 0.62:
            return "GalvSteel"
        return "DarkSteel"

    obj = join_and_remap_materials(meshes, "SM_RecoveryFlatbed", classify)
    # Native (2.41, 6.91, 2.57)m with Y along length -> rotate +90 deg so cab faces +X forward!
    normalize_object(obj, target_scale=1.0, rot_z_deg=+90.0, ground_z=0.0, decimate_to_tris=68000)

    # Locate exact cab roof centroid dynamically (high vertices Z > 2.25 m) so FIA amber lightbar seats 100% flush!
    roof_pts = [v.co for v in obj.data.vertices if v.co.z > 2.25]
    cab_x = sum(p.x for p in roof_pts) / len(roof_pts) if roof_pts else 1.55
    roof_z = max(p.z for p in roof_pts) if roof_pts else 2.55
    amber_idx = ensure_slot_index(obj, "AmberLight")
    dark_idx = ensure_slot_index(obj, "DarkSteel")
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    add_box_to_bmesh(bm, cab_x, 0.0, roof_z + 0.03, 0.26, 1.32, 0.07, dark_idx)
    add_box_to_bmesh(bm, cab_x, -0.42, roof_z + 0.11, 0.24, 0.42, 0.11, amber_idx)
    add_box_to_bmesh(bm, cab_x, +0.42, roof_z + 0.11, 0.24, 0.42, 0.11, amber_idx)
    add_box_to_bmesh(bm, cab_x, 0.0, roof_z + 0.11, 0.22, 0.38, 0.09, dark_idx)
    bm.to_mesh(obj.data)
    bm.free()
    obj.data.update()
    return export_fbx(obj, "SM_RecoveryFlatbed")


# ==============================================================================
# 3. SM_MedicalVan (CC-BY tonielpro520 2019 Sprinter 5788a290, FIA Medical Trim)
# ==============================================================================
def build_medical_van() -> dict:
    reset_scene()
    meshes = import_gltf_meshes("medicalvan")

    def classify(mname: str, rgb: tuple[float, float, float]) -> str:
        ml = mname.lower()
        r, g, b = rgb
        if "tire" in ml or "rubber" in ml:
            return "Rubber"
        if "glass" in ml:
            return "RedAccent" if "tail" in ml else "Glass"
        if "license" in ml or "plate" in ml:
            return "DarkSteel"  # Strip third-party license plate cleanly!
        if "carpaint" in ml or "frontcolor" in ml or "details" in ml:
            return "MedicalWhite"
        if r > 0.65 and g < 0.22 and b < 0.18:
            return "MedicalRed"
        if r > 0.78 and g > 0.18 and b < 0.15:
            return "AmberLight"
        lum = 0.299 * r + 0.587 * g + 0.114 * b
        if lum < 0.18:
            return "DarkSteel"
        if lum > 0.68:
            return "GalvSteel"
        return "DarkSteel"

    obj = join_and_remap_materials(meshes, "SM_MedicalVan", classify)
    # Native is inches (96.76, 277.74, 111.47) -> exact 0.0254 m/in -> (2.46, 7.05, 2.83)m; rotate -90 deg -> +X forward!
    normalize_object(obj, target_scale=0.0254, rot_z_deg=-90.0, ground_z=0.0, decimate_to_tris=72000)

    # Add sculpted FIA Medical Intervention rooftop strobe lightbar + crimson medical body side stripe trim
    red_idx = ensure_slot_index(obj, "MedicalRed")
    amber_idx = ensure_slot_index(obj, "AmberLight")
    dark_idx = ensure_slot_index(obj, "DarkSteel")
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    # Front roof emergency lightbar (red/amber/red FIA intervention profile)
    add_box_to_bmesh(bm, 1.35, 0.0, 2.86, 0.30, 1.48, 0.08, dark_idx)
    add_box_to_bmesh(bm, 1.35, -0.50, 2.95, 0.26, 0.42, 0.12, red_idx)
    add_box_to_bmesh(bm, 1.35,  0.00, 2.95, 0.24, 0.44, 0.11, amber_idx)
    add_box_to_bmesh(bm, 1.35, +0.50, 2.95, 0.26, 0.42, 0.12, red_idx)
    # Rear warning strobe pods
    add_box_to_bmesh(bm, -3.15, -0.68, 2.88, 0.18, 0.26, 0.10, red_idx)
    add_box_to_bmesh(bm, -3.15, +0.68, 2.88, 0.18, 0.26, 0.10, red_idx)
    bm.to_mesh(obj.data)
    bm.free()
    obj.data.update()
    return export_fbx(obj, "SM_MedicalVan")


# ==============================================================================
# 4. SM_MarshalHut (CC-BY AspectStudio Security/Parking Booth 4f557163)
#    Corrugated steel + glass-mullioned FIA marshal shelter with hillside plinth,
#    safety header fascia, and trackside flag/comms mast!
# ==============================================================================
def build_marshal_hut() -> dict:
    reset_scene()
    pkg = SRC / "marshalbooth"
    tex_dir = pkg / "textures"
    textures = {
        "Metal_Base": save_resized_texture(tex_dir / "Metal_baseColor.png", OUT / "T_MarshalHut_Metal_Base.png"),
        "Metal_Normal": save_resized_texture(tex_dir / "Metal_normal.png", OUT / "T_MarshalHut_Metal_Normal.png", True),
        "Frames_Base": save_resized_texture(tex_dir / "Frames_baseColor.png", OUT / "T_MarshalHut_Frames_Base.png"),
        "Frames_Normal": save_resized_texture(tex_dir / "Frames_normal.png", OUT / "T_MarshalHut_Frames_Normal.png", True),
        "Rusty_Base": save_resized_texture(tex_dir / "Rusty-Metal_baseColor.png", OUT / "T_MarshalHut_Rusty_Base.png"),
        "Rusty_Normal": save_resized_texture(tex_dir / "Rusty-Metal_normal.png", OUT / "T_MarshalHut_Rusty_Normal.png", True),
    }

    meshes = import_gltf_meshes("marshalbooth")

    def classify(mname: str, rgb: tuple[float, float, float]) -> str:
        ml = mname.lower()
        if "glass" in ml:
            return "Glass"
        if "frame" in ml:
            return "HutFrames"
        if "rusty" in ml:
            return "HutRusty"
        if "wood" in ml:
            return "DarkSteel"
        return "HutMetal"

    obj = join_and_remap_materials(meshes, "SM_MarshalHut", classify)
    # Native (2.85, 2.97, 2.62)m -> scale 1.08 -> ~3.08 m x 3.20 m x 2.83 m FIA marshal hut!
    normalize_object(obj, target_scale=1.08, rot_z_deg=0.0, ground_z=0.06, decimate_to_tris=0)

    # Add deep concrete hillside foundation plinth (Z=-1.20..+0.08m -> ZERO floating on Spa/Suzuka slopes!),
    # FIA orange-red safety roof trim stripe, radio comms antenna & marshal safety flag mast
    conc_idx = ensure_slot_index(obj, "Concrete")
    red_idx = ensure_slot_index(obj, "RedAccent")
    dark_idx = ensure_slot_index(obj, "DarkSteel")
    galv_idx = ensure_slot_index(obj, "GalvSteel")

    bm = bmesh.new()
    bm.from_mesh(obj.data)
    add_box_to_bmesh(bm, 0.0, 0.0, -0.56, 3.45, 3.55, 1.28, conc_idx)
    # High-vis FIA marshal post roof fascia collar
    add_box_to_bmesh(bm, 0.0, 0.0, 2.86, 3.22, 3.34, 0.14, red_idx)
    # Trackside safety flagpole & radio comms antenna on corner
    add_cyl_to_bmesh(bm, 1.66, 1.56, 2.25, 0.032, 0.022, 4.40, 8, galv_idx)
    add_cyl_to_bmesh(bm, -1.45, -1.42, 3.55, 0.018, 0.008, 1.40, 6, dark_idx)
    # Exterior fire-extinguisher safety cabinet mounted on side wall
    add_box_to_bmesh(bm, 1.58, 0.0, 0.95, 0.28, 0.56, 0.84, red_idx)
    bm.to_mesh(obj.data)
    bm.free()
    obj.data.update()
    return export_fbx(obj, "SM_MarshalHut", textures)


# ==============================================================================
# 5. SM_HospitalityTent (CC-BY xyzdisplayscloud Casita Canopy Tent ae30d77f)
#    De-branded tensioned-fabric paddock hospitality pavilion with sculpted
#    creases, folding steel truss frame & timber/concrete deck pad!
# ==============================================================================
def build_hospitality_tent() -> dict:
    reset_scene()
    meshes = import_gltf_meshes("canopytent")

    def classify(mname: str, rgb: tuple[float, float, float]) -> str:
        ml = mname.lower()
        r, g, b = rgb
        # De-brand canopy fabric (remove vendor printed logos -> clean weathered FIA paddock fabric!)
        if "extrusion" in ml or "1806" in ml or (r < 0.2 and g < 0.2 and b < 0.2):
            return "DarkSteel"
        if "133" in ml:
            return "GalvSteel"
        return "CanopyFabric"

    obj_a = join_and_remap_materials(meshes, "TentBayA", classify)
    # Native 3.08 x 3.08 x 3.37 m -> scale 1.45 -> 4.46 x 4.46 x 4.88 m per bay; twin-bay = 8.92 x 4.46 x 4.88 m!
    normalize_object(obj_a, target_scale=1.45, rot_z_deg=0.0, ground_z=0.14, decimate_to_tris=0)

    # Duplicate into twin-bay 2x2 motorsport hospitality marquee cluster (8.9 m x 8.9 m x 5.0 m)
    bays = []
    for ox in (-2.24, +2.24):
        for oy in (-2.24, +2.24):
            dup = obj_a.copy()
            dup.data = obj_a.data.copy()
            dup.data.transform(Matrix.Translation((ox, oy, 0.0)))
            bpy.context.scene.collection.objects.link(dup)
            bays.append(dup)
    bpy.data.objects.remove(obj_a, do_unlink=True)

    bpy.ops.object.select_all(action="DESELECT")
    for d in bays:
        d.select_set(True)
    bpy.context.view_layer.objects.active = bays[0]
    bpy.ops.object.join()
    obj = bpy.context.view_layer.objects.active
    obj.name = "SM_HospitalityTent"
    obj.data.name = "SM_HospitalityTent"

    # Add grounded paddock deck plinth (Z=-0.60..+0.16m -> zero floating on sloped paddocks) + motorsport fascia trim
    conc_idx = ensure_slot_index(obj, "Concrete")
    red_idx = ensure_slot_index(obj, "RedAccent")
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    add_box_to_bmesh(bm, 0.0, 0.0, -0.22, 9.35, 9.35, 0.76, conc_idx)
    # Crisp motorsport hospitality valance stripe along outer perimeter eaves
    add_box_to_bmesh(bm, 0.0, +4.49, 3.05, 8.96, 0.05, 0.14, red_idx)
    add_box_to_bmesh(bm, 0.0, -4.49, 3.05, 8.96, 0.05, 0.14, red_idx)
    add_box_to_bmesh(bm, +4.49, 0.0, 3.05, 0.05, 8.96, 0.14, red_idx)
    add_box_to_bmesh(bm, -4.49, 0.0, 3.05, 0.05, 8.96, 0.14, red_idx)
    bm.to_mesh(obj.data)
    bm.free()
    obj.data.update()
    return export_fbx(obj, "SM_HospitalityTent")


# ==============================================================================
# 6. SM_RaceTransporter (CC-BY vividvision0274 European Semi Truck 51797d86)
#    Full-scale 16.5 m European 4x2 COE tractor & tri-axle motorsport trailer!
# ==============================================================================
def build_race_transporter() -> dict:
    reset_scene()
    pkg = SRC / "transporter"
    textures = {}
    pnorm = pkg / "textures" / "Trailer_Panel_Displacement_normal.png"
    if pnorm.is_file():
        textures["TrailerPanel_Normal"] = save_resized_texture(
            pnorm, OUT / "T_RaceTransporter_Panel_Normal.png", is_non_color=True
        )

    meshes = import_gltf_meshes("transporter")

    def classify(mname: str, rgb: tuple[float, float, float]) -> str:
        ml = mname.lower()
        r, g, b = rgb
        if "glass" in ml or "window" in ml:
            return "Glass"
        if "tire" in ml or "tyre" in ml or "rubber" in ml or "mud" in ml:
            return "Rubber"
        if "amber" in ml or "yellow" in ml or (r > 0.75 and g > 0.45 and b < 0.20):
            return "AmberLight"
        if "red" in ml or "taillight" in ml or (r > 0.65 and g < 0.22 and b < 0.20):
            return "RedAccent"
        if "cab_metallic_blue" in ml or (b > 0.35 and r < 0.20):
            return "CabNavy"
        if "chrome" in ml or "aluminum" in ml or "brushed" in ml:
            return "GalvSteel"
        if "trailer_white" in ml or "panel_displacement" in ml:
            return "TrailerWhite"
        lum = 0.299 * r + 0.587 * g + 0.114 * b
        if lum < 0.16:
            return "Rubber" if "tire" in ml else "DarkSteel"
        if lum > 0.72:
            return "TrailerWhite"
        if lum > 0.48:
            return "GalvSteel"
        return "DarkSteel"

    obj = join_and_remap_materials(meshes, "SM_RaceTransporter", classify)
    # Already exact 16.63 x 3.09 x 4.00 m along +X!
    normalize_object(obj, target_scale=1.0, rot_z_deg=0.0, ground_z=0.0, decimate_to_tris=72000)
    return export_fbx(obj, "SM_RaceTransporter", textures)


# ==============================================================================
# 7. SM_TyreRack (CC-BY horrd Tire rack 4e0b5d0b)
#    Two-level galvanized steel motorsport tyre rack with neat stacked tyres!
# ==============================================================================
def build_tyre_rack() -> dict:
    reset_scene()
    pkg = SRC / "tirerack"
    tex_dir = pkg / "textures"
    textures = {
        "Rubber_Base": save_resized_texture(tex_dir / "Molded_carbon_black_rubber_baseColor.jpeg", OUT / "T_TyreRack_Rubber_Base.png"),
        "Rubber_Normal": save_resized_texture(tex_dir / "Molded_carbon_black_rubber_normal.png", OUT / "T_TyreRack_Rubber_Normal.png", True),
        "Steel_Base": save_resized_texture(tex_dir / "Satin_galvanized_steel_baseColor.jpeg", OUT / "T_TyreRack_Steel_Base.png"),
        "Steel_Normal": save_resized_texture(tex_dir / "Satin_galvanized_steel_normal.png", OUT / "T_TyreRack_Steel_Normal.png", True),
    }
    meshes = import_gltf_meshes("tirerack")

    def classify(mname: str, rgb: tuple[float, float, float]) -> str:
        return "RackRubber" if "rubber" in mname.lower() else "RackSteel"

    obj = join_and_remap_materials(meshes, "SM_TyreRack", classify)
    normalize_object(obj, target_scale=1.08, rot_z_deg=0.0, ground_z=0.0, decimate_to_tris=28000)
    return export_fbx(obj, "SM_TyreRack", textures)


# ==============================================================================
# 8. SM_PitWallTelemetryStand (CC-BY dub12 23" LED Monitor bb9d6552 x 4
#    assembled onto a detailed FIA pit-wall tubular gantry, desk & engineer seats!)
#    Coordinates match Silverstone/Spa/Suzuka SM_*PitWallStand (5.2m x 1.65m x 2.5m)
# ==============================================================================
def build_pit_wall_telemetry_stand() -> dict:
    reset_scene()
    meshes = import_gltf_meshes("monitor")

    def classify_mon(mname: str, rgb: tuple[float, float, float]) -> str:
        ml = mname.lower()
        # Material.025 is the LCD screen face in dub12's model; keep bezel/stand dark/galv steel
        if "025" in ml:
            return "DarkSteel"  # We place a crisp UV-mapped PitMonitor glass screen slightly in front!
        lum = 0.299 * rgb[0] + 0.587 * rgb[1] + 0.114 * rgb[2]
        if lum > 0.42:
            return "GalvSteel"
        return "DarkSteel"

    mon_src = join_and_remap_materials(meshes, "MonitorTemplate", classify_mon)
    # Native monitor size (2.02, 4.50, 3.59) -> scale 0.155 -> 0.31 m deep x 0.70 m wide x 0.56 m tall 27" FIA pit monitor!
    # Rotate -90 deg around Z so screen faces -Y in Blender (= toward engineers seated at -Y/+Y)!
    normalize_object(mon_src, target_scale=0.155, rot_z_deg=-90.0, ground_z=0.0, decimate_to_tris=3200)

    # Create 4 Sketchfab CC-BY monitors arranged along the 5.2 m FIA pit-wall console
    # Match existing SM_*PitWallStand orientation:
    #   X in [-2.6..+2.6] m along pit wall, Y = -0.58 m console (facing engineers at +Y in Blender = -Y in UE)
    mon_objs = []
    for mx in (-1.85, -0.62, +0.62, +1.85):
        m = mon_src.copy()
        m.data = mon_src.data.copy()
        m.data.transform(Matrix.Translation((mx, -0.56, 1.06)))
        bpy.context.scene.collection.objects.link(m)
        mon_objs.append(m)
    bpy.data.objects.remove(mon_src, do_unlink=True)

    bpy.ops.object.select_all(action="DESELECT")
    for m in mon_objs:
        m.select_set(True)
    bpy.context.view_layer.objects.active = mon_objs[0]
    bpy.ops.object.join()
    obj = bpy.context.view_layer.objects.active
    obj.name = "SM_PitWallTelemetryStand"
    obj.data.name = "SM_PitWallTelemetryStand"

    dark_idx = ensure_slot_index(obj, "DarkSteel")
    galv_idx = ensure_slot_index(obj, "GalvSteel")
    red_idx = ensure_slot_index(obj, "RedAccent")
    rub_idx = ensure_slot_index(obj, "Rubber")
    mon_idx = ensure_slot_index(obj, "PitMonitor")

    bm = bmesh.new()
    bm.from_mesh(obj.data)
    uv_layer = bm.loops.layers.uv.verify()

    # Heavy modular steel floor deck & non-slip rubber tread mat
    add_box_to_bmesh(bm, 0.0, 0.0, 0.09, 5.28, 1.72, 0.18, dark_idx)
    add_box_to_bmesh(bm, 0.0, 0.0, 0.19, 5.14, 1.56, 0.02, rub_idx)
    # 4 vertical tubular corner/bay stanchions + diagonal canopy gussets
    for sx in (-2.50, -0.84, +0.84, +2.50):
        add_cyl_to_bmesh(bm, sx, +0.74, 1.32, 0.055, 0.055, 2.34, 10, dark_idx)
        add_cyl_to_bmesh(bm, sx, -0.72, 0.62, 0.048, 0.048, 1.02, 10, dark_idx)
        # Diagonal roof brace struts
        add_box_to_bmesh(bm, sx, +0.46, 2.24, 0.04, 0.62, 0.04, galv_idx, rot_x=-28.0)
    # Front track-facing aerodynamic pit-wall shroud (-Y in Blender = +Y in UE)
    add_box_to_bmesh(bm, 0.0, -0.77, 0.62, 5.18, 0.07, 0.96, dark_idx)
    add_box_to_bmesh(bm, 0.0, -0.81, 0.96, 5.14, 0.03, 0.16, red_idx)
    add_box_to_bmesh(bm, 0.0, -0.81, 0.74, 5.14, 0.03, 0.06, galv_idx)
    # Cantilevered telemetry engineering console desktop + cable conduit tray
    add_box_to_bmesh(bm, 0.0, -0.44, 1.04, 5.08, 0.64, 0.05, dark_idx)
    add_box_to_bmesh(bm, 0.0, -0.68, 0.86, 4.96, 0.12, 0.08, galv_idx)
    # 4 sculpted motorsport race-engineer bucket seats + pedestals + telemetry keyboards
    for mx in (-1.85, -0.62, +0.62, +1.85):
        # Keyboard / intercom box on desk
        add_box_to_bmesh(bm, mx, -0.26, 1.08, 0.42, 0.18, 0.03, rub_idx)
        # Swivel pedestal + base ring
        add_cyl_to_bmesh(bm, mx, +0.26, 0.42, 0.045, 0.045, 0.46, 10, galv_idx)
        add_cyl_to_bmesh(bm, mx, +0.26, 0.21, 0.24, 0.26, 0.04, 12, dark_idx)
        # Bucket seat cushion, side bolsters, backrest & headrest
        add_box_to_bmesh(bm, mx, +0.26, 0.66, 0.48, 0.48, 0.09, rub_idx)
        add_box_to_bmesh(bm, mx, +0.49, 1.04, 0.46, 0.09, 0.74, rub_idx, rot_x=-8.0)
        add_box_to_bmesh(bm, mx - 0.24, +0.44, 0.96, 0.07, 0.18, 0.54, red_idx, rot_x=-8.0)
        add_box_to_bmesh(bm, mx + 0.24, +0.44, 0.96, 0.07, 0.18, 0.54, red_idx, rot_x=-8.0)
        add_box_to_bmesh(bm, mx, +0.52, 1.46, 0.28, 0.09, 0.18, rub_idx)

        # Crisp live glowing telemetry LCD display quad aligned cleanly in front of each Sketchfab monitor bezel
        q_y = -0.44
        v0 = bm.verts.new((mx - 0.31, q_y, 1.24))
        v1 = bm.verts.new((mx + 0.31, q_y, 1.24))
        v2 = bm.verts.new((mx + 0.31, q_y, 1.56))
        v3 = bm.verts.new((mx - 0.31, q_y, 1.56))
        face = bm.faces.new((v0, v1, v2, v3))
        face.material_index = mon_idx
        uvs = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]
        for loop, uv in zip(face.loops, uvs):
            loop[uv_layer].uv = uv

    # Sleek cantilevered steel pit-wall roof canopy + rear truss fascia + comms whip antennas
    add_box_to_bmesh(bm, 0.0, -0.04, 2.48, 5.44, 1.94, 0.11, dark_idx, rot_x=-2.5)
    add_box_to_bmesh(bm, 0.0, -1.01, 2.44, 5.42, 0.04, 0.14, red_idx)
    add_box_to_bmesh(bm, 0.0, +0.92, 2.52, 5.42, 0.04, 0.10, galv_idx)
    # Twin motorsport telemetry whip antennas on canopy roof
    for ax in (-2.20, +2.20):
        add_cyl_to_bmesh(bm, ax, -0.60, 2.95, 0.018, 0.008, 0.88, 6, galv_idx)

    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(obj.data)
    bm.free()
    obj.data.update()
    return export_fbx(obj, "SM_PitWallTelemetryStand")


def main():
    manifest = {}
    manifest["SM_RecoveryTelehandler"] = build_telehandler()
    manifest["SM_RecoveryFlatbed"] = build_recovery_flatbed()
    manifest["SM_MedicalVan"] = build_medical_van()
    manifest["SM_MarshalHut"] = build_marshal_hut()
    manifest["SM_HospitalityTent"] = build_hospitality_tent()
    manifest["SM_RaceTransporter"] = build_race_transporter()
    manifest["SM_TyreRack"] = build_tyre_rack()
    manifest["SM_PitWallTelemetryStand"] = build_pit_wall_telemetry_stand()
    (OUT / "manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    print("All Wave 2B Sketchfab hero props written to", OUT)


if __name__ == "__main__":
    main()

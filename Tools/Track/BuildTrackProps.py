"""Process CC-BY Sketchfab trackside props into normalised FBX + textures.

Run under headless Blender 5.3 from the repository root:

    & 'C:\\Program Files\\Blender Foundation\\Blender 5.3\\blender.exe' `
        -b --factory-startup --python-exit-code 1 -P Tools/Track/BuildTrackProps.py

The CC-BY models are downloaded first with the Sketchfab tool from branch
orca/sketchfab-tools into Saved/Sketchfab/props/<key>/ (credits in CREDITS.md
and Docs/TrackUpgrade/SketchfabAssets.md):

    tires        f9d64bd1fdde49fe8571f83f59114663  ZiemniaQ (tyre stack)
    extinguisher 5676b179b3b744c0aaae53a3dcea2300  Loic (@loichuet1)
    roadbarrier  bbc824137db540cabcccb0091fcd3222  Miguel Teixeira (cone only)
    haybales     6b775049e57e4d9da87977905493ebfb  FrodoUndead (round/square)

Outputs land in Saved/TrackProps/ (git ignored):
  SM_TyreStack.fbx, SM_TrafficCone.fbx, SM_FireExtinguisher.fbx,
  SM_HayBaleRound.fbx, SM_HayBaleSquare.fbx
  T_<Prop>_Base.png, T_<Prop>_Normal.png (where present), manifest.json
"""

import json
from pathlib import Path

import bpy
from mathutils import Matrix

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "Saved" / "Sketchfab" / "props"
OUT = ROOT / "Saved" / "TrackProps"
MAX_TEXTURE = 1024

PROPS = {
    "SM_TyreStack": {
        "package": "tires",
        "object": "Retopo_model to retopo_Material_0",
        "scale": 0.95,
        "decimate": 0.42,
        "textures": {
            "Base": ("Material_baseColor.jpeg", "base"),
            "Normal": ("Material_normal.png", "normal"),
        },
    },
    "SM_TrafficCone": {
        "package": "roadbarrier",
        "object": "Cone_Cone_0",
        "scale": 0.50,
        "textures": {
            "Base": ("Cone_baseColor.png", "base"),
            "Normal": ("Cone_normal.png", "normal"),
        },
    },
    "SM_FireExtinguisher": {
        "package": "extinguisher",
        "object": "defaultMaterial",
        "scale": 0.31,
        "textures": {
            "Base": ("extincteur_baseColor.jpeg", "base"),
            "Normal": ("extincteur_normal.png", "normal"),
        },
    },
    "SM_HayBaleRound": {
        "package": "haybales",
        "object": "Object_4",
        "scale": 0.75,
        "textures": {
            "Base": ("Material.001_baseColor.png", "base"),
        },
    },
    "SM_HayBaleSquare": {
        "package": "haybales",
        "object": "Object_6",
        "scale": 0.75,
        "texture_prefix": "HayBaleRound",
        "textures": {
            "Base": ("Material.001_baseColor.png", "base"),
        },
    },
}


def save_texture(pkg, rel, kind, dest):
    src = pkg / "textures" / rel
    if not src.exists():
        raise SystemExit(f"Missing texture {src}")
    img = bpy.data.images.load(str(src))
    w, h = img.size
    if kind == "normal":
        img.colorspace_settings.name = "Non-Color"
    _ = img.pixels[0]
    if max(w, h) > MAX_TEXTURE:
        scale = MAX_TEXTURE / max(w, h)
        img.scale(max(1, int(round(w * scale))), max(1, int(round(h * scale))))
        _ = img.pixels[0]
    img.filepath_raw = str(dest)
    img.file_format = "PNG"
    img.save()
    bpy.data.images.remove(img)


def process(name, spec):
    pkg = SRC / spec["package"]
    gltf = pkg / "scene.gltf"
    if not gltf.exists():
        raise SystemExit(f"Missing {gltf}; download the model first (see docstring)")
    bpy.ops.wm.read_factory_settings(use_empty=True)
    textures = {}
    prefix = spec.get("texture_prefix", name[3:])
    for key, (rel, kind) in spec["textures"].items():
        dest = OUT / f"T_{prefix}_{key}.png"
        save_texture(pkg, rel, kind, dest)
        textures[key] = dest.name
    bpy.ops.import_scene.gltf(filepath=str(gltf))
    bpy.context.view_layer.update()
    obj = bpy.data.objects.get(spec["object"])
    if obj is None or obj.type != "MESH":
        meshes = sorted(o.name for o in bpy.data.objects if o.type == "MESH")
        raise SystemExit(f"{name}: missing mesh {spec['object']}; have {meshes}")
    world = obj.matrix_world.copy()
    obj.parent = None
    obj.matrix_world = world
    bpy.context.view_layer.update()
    obj.data.transform(obj.matrix_world)
    obj.matrix_world = Matrix.Identity(4)
    if spec.get("decimate"):
        bpy.context.view_layer.objects.active = obj
        obj.select_set(True)
        mod = obj.modifiers.new("Optimize", "DECIMATE")
        mod.ratio = spec["decimate"]
        bpy.ops.object.modifier_apply(modifier=mod.name)
    obj.name = name
    obj.data.name = name
    me = obj.data
    pts = [v.co.copy() for v in me.vertices]
    cx = (min(p.x for p in pts) + max(p.x for p in pts)) * 0.5
    cy = (min(p.y for p in pts) + max(p.y for p in pts)) * 0.5
    lo_z = min(p.z for p in pts)
    scale = spec["scale"]
    me.transform(Matrix.Scale(scale, 4) @ Matrix.Translation((-cx, -cy, -lo_z)))
    me.update()
    pts = [v.co for v in me.vertices]
    bounds = [
        round(min(p.x for p in pts) * 100),
        round(max(p.x for p in pts) * 100),
        round(min(p.y for p in pts) * 100),
        round(max(p.y for p in pts) * 100),
        round(min(p.z for p in pts) * 100),
        round(max(p.z for p in pts) * 100),
    ]
    me.calc_loop_triangles()
    triangles = len(me.loop_triangles)
    bpy.ops.object.select_all(action="DESELECT")
    obj.select_set(True)
    bpy.context.view_layer.objects.active = obj
    bpy.ops.export_scene.fbx(
        filepath=str(OUT / (name + ".fbx")),
        use_selection=True,
        object_types={"MESH"},
        mesh_smooth_type="FACE",
        bake_anim=False,
    )
    print(f"{name}: tris={triangles} bounds_cm={bounds} textures={sorted(textures)}")
    return {
        "name": name,
        "package": spec["package"],
        "triangles": triangles,
        "bounds_cm": bounds,
        "textures": textures,
    }


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    manifest = {}
    for name, spec in PROPS.items():
        manifest[name] = process(name, spec)
    (OUT / "manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    print("Track props written to", OUT)


main()

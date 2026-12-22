"""Process CC-BY Sketchfab parkland trees into normalized FBX + textures.

Run under headless Blender 5.3 from the repository root:

    & 'C:\\Program Files\\Blender Foundation\\Blender 5.3\\blender.exe' `
        -b --factory-startup --python-exit-code 1 -P Tools/Track/BuildParklandTrees.py

The three CC-BY models are downloaded first with the Sketchfab tool from branch
orca/sketchfab-tools (see Docs/TrackUpgrade.md for attribution):

    sketchfab.ps1 download 0983d8933531491f9be71c669e8a907b --out Saved/Sketchfab/0983d8933531491f9be71c669e8a907b
    sketchfab.ps1 download 57b29f264f6b49fa8e15f59d56986d7c --out Saved/Sketchfab/57b29f264f6b49fa8e15f59d56986d7c
    sketchfab.ps1 download 3dc59560f2d24345bdbe65c44636453b --out Saved/Sketchfab/3dc59560f2d24345bdbe65c44636453b

Each tree is joined into one mesh with two material slots (0 = Bark, 1 = Leaves),
re-centred on its trunk base and scaled to 10 m tall so it matches the existing
roadside tree instances. Leafy textures keep their alpha channel for the masked
Unreal leaf material. Outputs land in Saved/ParklandTrees/ (git ignored):

    SM_EnglishBeech.fbx, SM_EnglishOak.fbx, SM_OldOak.fbx
    T_<Tree>_Bark_Base.png, T_<Tree>_Bark_Normal.png
    T_<Tree>_Leaf_Base.png, T_<Tree>_Leaf_Normal.png (where present)
    manifest.json
"""

import json
from pathlib import Path

import bpy
from mathutils import Matrix

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "Saved" / "Sketchfab"
OUT = ROOT / "Saved" / "ParklandTrees"
MAX_TEXTURE = 1024

TREES = {
    "SM_EnglishBeech": {
        "uid": "0983d8933531491f9be71c669e8a907b",
        "bark": ["Tree_0_Tree_0Mat_0"],
        "leaves": ["Tree_1_Tree_1Mat_0"],
        "textures": {
            "Bark_Base": ("Tree_0Mat_baseColor.png", "base"),
            "Bark_Normal": ("Tree_0Mat_normal.png", "normal"),
            "Leaf_Base": ("Tree_1Mat_baseColor.png", "base"),
            "Leaf_Normal": ("Tree_1Mat_normal.png", "normal"),
        },
    },
    "SM_EnglishOak": {
        "uid": "57b29f264f6b49fa8e15f59d56986d7c",
        "bark": ["Object_5"],
        "leaves": ["Object_7", "Object_8", "Object_9"],
        "textures": {
            "Bark_Base": ("Trunk_and_branch_bark_baseColor.jpeg", "base"),
            "Bark_Normal": ("Trunk_and_branch_bark_normal.jpeg", "normal"),
            "Leaf_Base": ("Leaves_baseColor.png", "base"),
        },
    },
    "SM_OldOak": {
        "uid": "3dc59560f2d24345bdbe65c44636453b",
        "bark": ["Object_4"],
        "leaves": ["Object_3"],
        "textures": {
            "Bark_Base": ("bark_diffuse.jpeg", "base"),
            "Leaf_Base": ("branches_projection_diffuse.png", "base"),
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
    # Force the lazy file loader to read pixel data before editing or saving.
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
    pkg = SRC / spec["uid"]
    gltf = pkg / "scene.gltf"
    if not gltf.exists():
        raise SystemExit(f"Missing {gltf}; download the model first (see docstring)")
    bpy.ops.wm.read_factory_settings(use_empty=True)
    textures = {}
    for key, (rel, kind) in spec["textures"].items():
        dest = OUT / f"T_{name[3:]}_{key}.png"
        save_texture(pkg, rel, kind, dest)
        textures[key] = dest.name
    bpy.ops.import_scene.gltf(filepath=str(gltf))
    bpy.context.view_layer.update()
    objects = {o.name: o for o in bpy.data.objects if o.type == "MESH"}
    missing = [n for n in spec["bark"] + spec["leaves"] if n not in objects]
    if missing:
        raise SystemExit(f"{name}: missing objects {missing}; have {sorted(objects)}")

    # Bake world transforms into mesh data, then detach from glTF helper empties.
    for obj in objects.values():
        world = obj.matrix_world.copy()
        obj.parent = None
        obj.matrix_world = world
    bpy.context.view_layer.update()
    for obj in objects.values():
        obj.data.transform(obj.matrix_world)
        obj.matrix_world = Matrix.Identity(4)

    bark = [objects[n] for n in spec["bark"]]
    leaves = [objects[n] for n in spec["leaves"]]
    for obj in bark:
        obj.data.materials.clear()
        mat = bpy.data.materials.get("Bark") or bpy.data.materials.new("Bark")
        obj.data.materials.append(mat)
    for obj in leaves:
        obj.data.materials.clear()
        mat = bpy.data.materials.get("Leaves") or bpy.data.materials.new("Leaves")
        obj.data.materials.append(mat)

    bpy.ops.object.select_all(action="DESELECT")
    for obj in bark + leaves:
        obj.select_set(True)
    bpy.context.view_layer.objects.active = bark[0]
    if len(bark) + len(leaves) > 1:
        bpy.ops.object.join()
    tree = bpy.context.view_layer.objects.active
    tree.name = name
    tree.data.name = name
    me = tree.data
    mats = [m.name for m in me.materials]
    if mats != ["Bark", "Leaves"]:
        raise SystemExit(f"{name}: expected Bark+Leaves material slots, got {mats}")

    # Re-centre on the trunk base and normalise height to 10 m (Unreal 1000 cm).
    pts = [tree.matrix_world @ v.co for v in me.vertices]
    lo_z = min(p.z for p in pts)
    hi_z = max(p.z for p in pts)
    height = hi_z - lo_z
    foot = [p for p in pts if p.z <= lo_z + height * 0.04]
    cx = sum(p.x for p in foot) / len(foot)
    cy = sum(p.y for p in foot) / len(foot)
    scale = 10.0 / height
    me.transform(Matrix.Scale(scale, 4) @ Matrix.Translation((-cx, -cy, -lo_z)))
    me.update()
    tree.matrix_world = Matrix.Identity(4)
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
    tree.select_set(True)
    bpy.context.view_layer.objects.active = tree
    bpy.ops.export_scene.fbx(
        filepath=str(OUT / (name + ".fbx")),
        use_selection=True,
        object_types={"MESH"},
        mesh_smooth_type="FACE",
        bake_anim=False,
    )
    print(f"{name}: tris={triangles} mats={mats} bounds_cm={bounds} textures={sorted(textures)}")
    return {
        "name": name,
        "source_uid": spec["uid"],
        "triangles": triangles,
        "bounds_cm": bounds,
        "textures": textures,
    }


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    manifest = {}
    for name, spec in TREES.items():
        manifest[name] = process(name, spec)
    (OUT / "manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    print("Parkland trees written to", OUT)


main()

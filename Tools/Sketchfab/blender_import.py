"""Headless Blender 5.3 importer for UnrealTour Sketchfab packages.

Run through the CLI (recommended):
    Tools/Sketchfab/sketchfab.ps1 import <package-dir> [--blend out.blend] [--glb x.glb] [--fbx x.fbx] [--obj x.obj]

Or directly:
    blender --background --factory-startup --python-exit-code 1 \
        --python Tools/Sketchfab/blender_import.py -- \
        --input scene.gltf --blend model.blend [--report report.json] \
        [--glb out.glb] [--fbx out.fbx] [--obj out.obj] [--pack]

Imports the glTF/GLB into a fresh empty Blender scene, saves a .blend, optionally
exports GLB/FBX/OBJ and writes a JSON report with mesh/vertex/material/texture
counts and world-space bounding-box dimensions in metres (Blender Z-up).
Exit code is non-zero on failure when run with --python-exit-code 1.
"""
import argparse
import datetime
import json
import math
import os
import sys
import time
import traceback
from pathlib import Path

import bpy
from mathutils import Vector


def parse_args(argv=None):
    if argv is None:
        argv = sys.argv
        argv = argv[argv.index("--") + 1:] if "--" in argv else []
    parser = argparse.ArgumentParser(description="UnrealTour headless Blender glTF import")
    parser.add_argument("--input", required=True, help=".gltf or .glb file to import")
    parser.add_argument("--blend", required=True, help="Output .blend path")
    parser.add_argument("--glb", help="Optional .glb export path")
    parser.add_argument("--fbx", help="Optional .fbx export path")
    parser.add_argument("--obj", help="Optional .obj export path")
    parser.add_argument("--pack", action="store_true", help="Pack external textures into the .blend")
    parser.add_argument("--report", help="Optional JSON report path")
    return parser.parse_args(argv)


def utc_now():
    return datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


def _r(value, digits=6):
    return round(float(value), digits)


def write_report(path, report):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    os.replace(tmp, path)


def blender_info():
    def _text(value):
        if isinstance(value, bytes):
            try:
                return value.decode("utf-8", "replace")
            except Exception:
                return str(value)
        return str(value or "")

    return {
        "version": bpy.app.version_string,
        "version_tuple": list(bpy.app.version),
        "binary_path": bpy.app.binary_path,
        "build_hash": _text(getattr(bpy.app, "build_hash", "")),
        "build_date": _text(getattr(bpy.app, "build_date", "")),
    }


def collect_images():
    images = []
    for img in bpy.data.images:
        if img.name in ("Render Result", "Viewer Node"):
            continue
        if getattr(img, "source", "") == "VIEWER":
            continue
        filepath = img.filepath or ""
        try:
            abspath = bpy.path.abspath(filepath) if filepath else ""
        except Exception:
            abspath = ""
        packed = img.packed_file is not None
        exists = packed or (getattr(img, "source", "") == "GENERATED") or (bool(abspath) and os.path.isfile(abspath))
        try:
            size = [int(img.size[0]), int(img.size[1])]
        except Exception:
            size = [0, 0]
        images.append({
            "name": img.name,
            "filepath": filepath,
            "abspath": abspath,
            "packed": packed,
            "exists": bool(exists),
            "size": size,
            "source": getattr(img, "source", ""),
        })
    return images


def collect_stats():
    scene = bpy.context.scene
    objects = list(scene.objects)
    counts = {"MESH": 0, "EMPTY": 0, "ARMATURE": 0, "LIGHT": 0, "CAMERA": 0}
    other = 0
    mesh_objects = []
    for obj in objects:
        if obj.type in counts:
            counts[obj.type] += 1
        else:
            other += 1
        if obj.type == "MESH":
            mesh_objects.append(obj)

    vertices = triangles = polygons = edges = loops = 0
    used_materials = {}
    for obj in mesh_objects:
        me = obj.data
        vertices += len(me.vertices)
        polygons += len(me.polygons)
        edges += len(me.edges)
        loops += len(me.loops)
        for poly in me.polygons:
            lt = poly.loop_total
            if lt >= 3:
                triangles += lt - 2
        for slot in obj.material_slots:
            mat = slot.material
            if mat is not None:
                used_materials[mat.name] = mat

    image_nodes = 0
    image_nodes_with_image = 0
    node_images = set()
    for mat in used_materials.values():
        if not getattr(mat, "use_nodes", False) or mat.node_tree is None:
            continue
        for node in mat.node_tree.nodes:
            if node.type == "TEX_IMAGE":
                image_nodes += 1
                if node.image is not None:
                    image_nodes_with_image += 1
                    node_images.add(node.image.name)

    images = collect_images()
    packed = sum(1 for img in images if img["packed"])
    missing = sum(1 for img in images if not img["exists"])

    armature_objects = [o for o in objects if o.type == "ARMATURE"]
    bones = sum(len(o.data.bones) for o in armature_objects)
    actions = len(bpy.data.actions)
    shape_keys = 0
    for obj in mesh_objects:
        key = getattr(obj.data, "shape_keys", None)
        if key is not None:
            shape_keys += len(key.key_blocks)
    collections = [c.name for c in bpy.data.collections]

    stats = {
        "objects_total": len(objects),
        "mesh_objects": counts["MESH"],
        "empty_objects": counts["EMPTY"],
        "armature_objects": counts["ARMATURE"],
        "light_objects": counts["LIGHT"],
        "camera_objects": counts["CAMERA"],
        "other_objects": other,
        "mesh_datablocks": len({o.data.name for o in mesh_objects}),
        "vertices": vertices,
        "triangles": triangles,
        "polygons": polygons,
        "edges": edges,
        "loops": loops,
        "materials": len(used_materials),
        "material_names": sorted(used_materials.keys()),
        "images": len(images),
        "images_packed": packed,
        "images_missing": missing,
        "image_texture_nodes": image_nodes,
        "image_texture_nodes_with_image": image_nodes_with_image,
        "node_image_names": sorted(node_images),
        "textures": images,
        "actions": actions,
        "armatures": counts["ARMATURE"],
        "bones": bones,
        "shape_keys": shape_keys,
        "collections": len(collections),
        "collection_names": collections,
    }
    return stats, mesh_objects


def collect_bounds(mesh_objects):
    mins = [math.inf, math.inf, math.inf]
    maxs = [-math.inf, -math.inf, -math.inf]
    for obj in mesh_objects:
        if len(obj.data.vertices) == 0:
            continue
        matrix = obj.matrix_world
        for corner in obj.bound_box:
            world = matrix @ Vector(corner)
            for i in range(3):
                if world[i] < mins[i]:
                    mins[i] = world[i]
                if world[i] > maxs[i]:
                    maxs[i] = world[i]
    if any(math.isinf(v) for v in mins) or any(math.isinf(v) for v in maxs):
        return {
            "min": [0.0, 0.0, 0.0],
            "max": [0.0, 0.0, 0.0],
            "dimensions": [0.0, 0.0, 0.0],
            "center": [0.0, 0.0, 0.0],
            "unit": "metres",
            "up_axis": "Z (Blender)",
            "note": "No mesh geometry was imported.",
        }
    dims = [maxs[i] - mins[i] for i in range(3)]
    center = [(maxs[i] + mins[i]) / 2.0 for i in range(3)]
    return {
        "min": [_r(v) for v in mins],
        "max": [_r(v) for v in maxs],
        "dimensions": [_r(v) for v in dims],
        "center": [_r(v) for v in center],
        "unit": "metres",
        "up_axis": "Z (Blender)",
        "note": "glTF is Y-up; Blender converts to Z-up on import. Unreal uses centimetres (1 m = 100 cm).",
    }


def call_operator(op, label, **kwargs):
    """Call a Blender operator, dropping keyword arguments this Blender version does not expose."""
    try:
        props = set(op.get_rna_type().properties.keys())
    except Exception:
        props = set(kwargs.keys())
    filtered = {k: v for k, v in kwargs.items() if k in props}
    result = op(**filtered)
    if "FINISHED" not in result:
        raise RuntimeError(f"{label} returned {sorted(result)}")
    return result


def run(args, report):
    input_path = Path(args.input).expanduser().resolve()
    blend_path = Path(args.blend).expanduser().resolve()
    if not input_path.is_file():
        raise FileNotFoundError(f"Input model not found: {input_path}")
    if input_path.suffix.lower() not in (".gltf", ".glb"):
        raise ValueError(f"Unsupported input extension {input_path.suffix!r} (expected .gltf or .glb)")
    report["input"] = str(input_path)
    report["blender"] = blender_info()

    bpy.ops.wm.read_factory_settings(use_empty=True)
    try:
        bpy.context.preferences.filepaths.save_version = 0
    except Exception:
        pass
    if not hasattr(bpy.ops.import_scene, "gltf"):
        raise RuntimeError("This Blender build has no glTF importer (bpy.ops.import_scene.gltf missing).")

    result = bpy.ops.import_scene.gltf(filepath=str(input_path))
    if "FINISHED" not in result:
        raise RuntimeError(f"glTF import operator returned {sorted(result)}")
    bpy.context.view_layer.update()

    stats, mesh_objects = collect_stats()
    warnings = []
    if stats["mesh_objects"] == 0:
        warnings.append("No mesh objects were imported.")

    if args.pack:
        try:
            packed_result = bpy.ops.file.pack_all()
            if "FINISHED" not in packed_result:
                warnings.append(f"Packing textures returned {sorted(packed_result)}.")
        except Exception as exc:
            warnings.append(f"Packing textures failed: {exc}")

    bounds = collect_bounds(mesh_objects)
    stats["textures"] = collect_images()
    stats["images"] = len(stats["textures"])
    stats["images_packed"] = sum(1 for img in stats["textures"] if img["packed"])
    stats["images_missing"] = sum(1 for img in stats["textures"] if not img["exists"])
    if stats["images_missing"]:
        warnings.append(f"{stats['images_missing']} image(s) could not be found on disk and are not packed.")

    blend_path.parent.mkdir(parents=True, exist_ok=True)
    save_result = bpy.ops.wm.save_as_mainfile(filepath=str(blend_path), check_existing=False, compress=False)
    if "FINISHED" not in save_result or not blend_path.is_file():
        raise RuntimeError(f"Saving .blend failed (operator returned {sorted(save_result)})")
    report["blend"] = {"path": str(blend_path), "bytes": blend_path.stat().st_size}

    exports = {}
    if args.glb:
        path = Path(args.glb).expanduser().resolve()
        path.parent.mkdir(parents=True, exist_ok=True)
        call_operator(
            bpy.ops.export_scene.gltf, "glTF export", filepath=str(path), check_existing=False,
            export_format="GLB", use_selection=False, export_apply=False, export_animations=True,
            export_cameras=False, export_lights=False,
        )
        if not path.is_file() or path.stat().st_size == 0:
            raise RuntimeError(f"GLB export did not produce a file: {path}")
        exports["glb"] = {"path": str(path), "bytes": path.stat().st_size}
    if args.fbx:
        path = Path(args.fbx).expanduser().resolve()
        path.parent.mkdir(parents=True, exist_ok=True)
        call_operator(
            bpy.ops.export_scene.fbx, "FBX export", filepath=str(path), check_existing=False,
            use_selection=False, object_types={"MESH", "ARMATURE", "EMPTY"}, path_mode="COPY",
            embed_textures=True, apply_scale_options="FBX_SCALE_ALL", axis_forward="-Z", axis_up="Y",
            add_leaf_bones=False, use_mesh_modifiers=True, bake_anim=True,
        )
        if not path.is_file() or path.stat().st_size == 0:
            raise RuntimeError(f"FBX export did not produce a file: {path}")
        exports["fbx"] = {"path": str(path), "bytes": path.stat().st_size}
    if args.obj:
        path = Path(args.obj).expanduser().resolve()
        path.parent.mkdir(parents=True, exist_ok=True)
        call_operator(
            bpy.ops.wm.obj_export, "OBJ export", filepath=str(path), check_existing=False,
            export_selected_objects=False, export_materials=True, export_uv=True, export_normals=True,
            export_triangulated_mesh=False, apply_modifiers=True, path_mode="AUTO",
        )
        if not path.is_file() or path.stat().st_size == 0:
            raise RuntimeError(f"OBJ export did not produce a file: {path}")
        exports["obj"] = {"path": str(path), "bytes": path.stat().st_size}

    report["exports"] = exports
    report["stats"] = stats
    report["bounds"] = bounds
    report["warnings"] = warnings


def print_summary(report):
    stats = report.get("stats") or {}
    bounds = report.get("bounds") or {}
    blend = report.get("blend") or {}
    dims = bounds.get("dimensions") or [0.0, 0.0, 0.0]
    mins = bounds.get("min") or [0.0, 0.0, 0.0]
    maxs = bounds.get("max") or [0.0, 0.0, 0.0]
    print("")
    print(f"Blender {report.get('blender', {}).get('version')} headless glTF import: OK")
    print(f"  Input:      {report.get('input')}")
    print(f"  Blend:      {blend.get('path')} ({blend.get('bytes')} bytes)")
    print(f"  Objects:    {stats.get('objects_total', 0)} total ({stats.get('mesh_objects', 0)} mesh, "
          f"{stats.get('empty_objects', 0)} empty, {stats.get('armature_objects', 0)} armature)")
    print(f"  Geometry:   {stats.get('triangles', 0):,} triangles, {stats.get('vertices', 0):,} vertices, "
          f"{stats.get('polygons', 0):,} polygons")
    print(f"  Materials:  {stats.get('materials', 0)} ({', '.join(stats.get('material_names') or []) or '-'})")
    print(f"  Textures:   {stats.get('images', 0)} image(s), {stats.get('image_texture_nodes', 0)} image texture node(s), "
          f"{stats.get('images_missing', 0)} missing, {stats.get('images_packed', 0)} packed")
    print(f"  Animations: {stats.get('actions', 0)} action(s), {stats.get('armatures', 0)} armature(s), "
          f"{stats.get('bones', 0)} bone(s)")
    print(f"  Bounds (m): X={dims[0]:.3f}  Y={dims[1]:.3f}  Z={dims[2]:.3f}  (Blender Z-up; Unreal cm: "
          f"{dims[0] * 100:.1f} x {dims[1] * 100:.1f} x {dims[2] * 100:.1f})")
    print(f"  Bounds min: [{mins[0]:.3f}, {mins[1]:.3f}, {mins[2]:.3f}]")
    print(f"  Bounds max: [{maxs[0]:.3f}, {maxs[1]:.3f}, {maxs[2]:.3f}]")
    for fmt_name, info in (report.get("exports") or {}).items():
        print(f"  Export {fmt_name.upper():<4} {info.get('path')} ({info.get('bytes')} bytes)")
    for warning in report.get("warnings") or []:
        print(f"  Warning:    {warning}")
    if report.get("report_path"):
        print(f"  Report:     {report.get('report_path')}")


def main():
    args = parse_args()
    started = time.time()
    report = {
        "ok": False,
        "command": "import",
        "tool": "UnrealTour Tools/Sketchfab blender_import.py",
        "started_at": utc_now(),
        "blender": blender_info(),
        "input": str(Path(args.input).expanduser().resolve()) if args.input else None,
        "blend": None,
        "exports": {},
        "stats": {},
        "bounds": {},
        "warnings": [],
    }
    try:
        run(args, report)
        report["ok"] = True
    except Exception as exc:
        report["error"] = f"{type(exc).__name__}: {exc}"
        report["traceback"] = traceback.format_exc()
        report["finished_at"] = utc_now()
        report["duration_seconds"] = round(time.time() - started, 3)
        if args.report:
            report["report_path"] = str(Path(args.report).expanduser().resolve())
            try:
                write_report(args.report, report)
            except Exception:
                pass
        raise
    report["finished_at"] = utc_now()
    report["duration_seconds"] = round(time.time() - started, 3)
    if args.report:
        report["report_path"] = str(Path(args.report).expanduser().resolve())
        write_report(args.report, report)
    print_summary(report)


if __name__ == "__main__":
    main()

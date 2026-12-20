"""Run in SummitCircuit.blend after editing the Race Control or Airfield collections."""
from pathlib import Path
import struct
import bpy
import numpy as np
from mathutils import Vector


def check_clearance(building, line):
    # Conservative XY bounds include overhangs. Reject intrusions before
    # publishing a binary, even from a distant building with a large footprint.
    for obj in building.all_objects:
        corners = np.array([obj.matrix_world @ Vector(p) for p in obj.bound_box])[:,:2]
        delta = line[:,:2] - np.clip(line[:,:2], corners.min(0), corners.max(0))
        clearance = np.linalg.norm(delta, axis=1)
        if clearance.min() < 15.0:
            raise ValueError(f"{obj.name} near sample {clearance.argmin()} has only {clearance.min():.1f} m clearance")


def export(path, collection="Race Control", line=None):
    if collection == "Airfield":
        if line is None:
            curve = bpy.data.objects["3000 m • racing centreline"]
            line = np.array([curve.matrix_world @ p.co.xyz for p in curve.data.splines[0].points])
        check_clearance(bpy.data.collections[collection], line)
    anchor = Vector((121.4, 67, 0)) if collection == "Race Control" else Vector()
    parts = [[], []]
    deps = bpy.context.evaluated_depsgraph_get()
    for obj in bpy.data.collections[collection].all_objects:
        if obj.type != 'MESH':
            continue
        source = obj.evaluated_get(deps)
        mesh = source.to_mesh()
        mesh.calc_loop_triangles()
        for tri in mesh.loop_triangles:
            mat = mesh.materials[tri.material_index]
            r, g, b = [round(255 * min(1, max(0, x))) for x in mat.diffuse_color[:3]]
            dst = parts[int(mat.name.startswith("Glass"))]
            if tri.area < 1e-7:
                continue
            for i in tri.vertices:
                x, y, z = (source.matrix_world @ mesh.vertices[i].co - anchor) * 100
                dst.append((struct.pack('<fff', x, -y, z), bytes([b, g, r, 255])))
        source.to_mesh_clear()
    total = parts[0] + parts[1]
    with path.open('wb') as out:
        out.write(struct.pack('<ii', len(total), len(parts[0])))
        for i in (0, 1):
            out.write(b''.join(v[i] for v in total))
    print(collection, "triangles", len(total) // 3)


if __name__ == "__main__":
    export(Path(__file__).resolve().parents[2] / 'Saved' / 'Tower.bin')
    export(Path(__file__).resolve().parents[2] / 'Saved' / 'Airfield.bin', 'Airfield')

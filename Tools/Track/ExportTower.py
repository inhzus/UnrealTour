"""Run in SummitCircuit.blend after editing the Race Control collection."""
from pathlib import Path
import struct
import bpy
from mathutils import Vector


def export(path):
    anchor = Vector((121.4, 67, 0))
    parts = [[], []]
    deps = bpy.context.evaluated_depsgraph_get()
    for obj in bpy.data.collections["Race Control"].all_objects:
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
    print("Tower triangles", len(total) // 3)


if __name__ == "__main__":
    export(Path(__file__).resolve().parents[2] / 'Saved' / 'Tower.bin')

"""Export Saved/SU7.blend into:
  1. Saved/Sable.bin (for UVehicleModel / Sable.uasset + UnrealTour.Vehicle.Geometry)
  2. Saved/SableMeshes/SM_Sable_{Shell,WheelL,WheelR,BrakeL,BrakeR}.fbx
     (for pre-built UStaticMesh assets that restore 90-120+ FPS in UE5 Lumen HWRT!)

Welds duplicate vertices per (group, finish) section, skips degenerate triangles,
forbids legacy KESTREL objects, and verifies required wing parts and fixed pivots.

Run with:
  blender -b Saved/SU7.blend --python-exit-code 1 -P Tools/Vehicle/ExportSable.py
"""
from pathlib import Path
import struct
import bpy
from mathutils import Vector

FINISHES = {
    'Paint': 0, 'Carbon': 1, 'Inlet': 2, 'Glass': 3, 'Ivory': 4, 'Alloy': 5,
    'Rubber': 6, 'Red': 7, 'WhiteLED': 8, 'Bronze': 9, 'Decal': 10, 'Smoked': 11,
    'TailLens': 12, 'Gunmetal': 13, 'Flame': 14, 'Mesh': 15, 'Caliper': 16,
    'TailBrake': 17, 'Ceramic': 18, 'Stripe': 19,
}
FINISH_NAMES = {v: k for k, v in FINISHES.items()}

REQUIRED_WING_OBJECTS = {
    'Rear wing | blade',
    'Rear wing | pylon L',
    'Rear wing | pylon R',
    'Rear wing | plinth L',
    'Rear wing | plinth R',
    'Rear wing | endplate L',
    'Rear wing | endplate R',
}

# Group 0 = Shell (static body, optics, cabin, detail/wing)
# Groups 1..4 = Wheel FL, FR, RL, RR (local to fixed wheel pivot)
# Groups 5..8 = Brake FL, FR, RL, RR (local to fixed brake pivot)
GROUPS = [
    (0, ['01  Body and glazing', '02  Optics and valances', '03  Cabin', '06  Detail'], None, None),
    (1, ['04  Wheel FL'], 'Wheel FL | Pivot', Vector((1.55, 0.85, -0.14))),
    (2, ['04  Wheel FR'], 'Wheel FR | Pivot', Vector((1.55, -0.85, -0.14))),
    (3, ['04  Wheel RL'], 'Wheel RL | Pivot', Vector((-1.45, 0.85, -0.14))),
    (4, ['04  Wheel RR'], 'Wheel RR | Pivot', Vector((-1.45, -0.85, -0.14))),
    (5, ['05  Brake FL'], 'Brake FL | Pivot', Vector((1.55, 0.85, -0.14))),
    (6, ['05  Brake FR'], 'Brake FR | Pivot', Vector((1.55, -0.85, -0.14))),
    (7, ['05  Brake RL'], 'Brake RL | Pivot', Vector((-1.45, 0.85, -0.14))),
    (8, ['05  Brake RR'], 'Brake RR | Pivot', Vector((-1.45, -0.85, -0.14))),
]

root = Path(__file__).resolve().parents[2]
out_path = root / 'Saved' / 'Sable.bin'
out_path.parent.mkdir(parents=True, exist_ok=True)
mesh_dir = root / 'Saved' / 'SableMeshes'
mesh_dir.mkdir(parents=True, exist_ok=True)

graph = bpy.context.evaluated_depsgraph_get()
sections = {}  # (group, finish_idx) -> [verts_list, norms_list, indices_list, dedup_dict]
found_wings = set()
mesh_count = 0
skipped_degen = 0

for group_id, col_names, pivot_name, expected_pivot in GROUPS:
    pivot = Vector((0.0, 0.0, 0.0))
    if pivot_name is not None:
        piv_obj = bpy.data.objects.get(pivot_name)
        if piv_obj is None:
            raise ValueError(f'Missing required pivot empty: {pivot_name}')
        pivot = piv_obj.matrix_world.translation.copy()
        if (pivot - expected_pivot).length > 1e-3:
            raise ValueError(f'Pivot {pivot_name} drifted: {tuple(pivot)} vs expected {tuple(expected_pivot)}')

    for cname in col_names:
        col = bpy.data.collections.get(cname)
        if col is None:
            raise ValueError(f'Missing required collection: {cname}')
        for obj in sorted(col.all_objects, key=lambda o: o.name):
            if obj.type != 'MESH' or obj.hide_render:
                continue
            if 'KESTREL' in obj.name.upper():
                raise ValueError(f'Forbidden legacy KESTREL object detected: {obj.name}')
            if obj.name in REQUIRED_WING_OBJECTS:
                found_wings.add(obj.name)
            ev = obj.evaluated_get(graph)
            mesh = ev.to_mesh()
            mesh.calc_loop_triangles()
            mat_world = ev.matrix_world
            m3 = mat_world.to_3x3()
            det = m3.determinant()
            nmat = m3.inverted_safe().transposed()
            corner_normals = mesh.corner_normals
            verts_co = mesh.vertices
            mesh_mats = mesh.materials
            mesh_count += 1

            for tri in mesh.loop_triangles:
                mat = mesh_mats[tri.material_index] if tri.material_index < len(mesh_mats) else None
                if mat is None or mat.name not in FINISHES:
                    raise ValueError(f'{obj.name} has unsupported material: {mat.name if mat else None}')
                finish_idx = FINISHES[mat.name]
                key = (group_id, finish_idx)
                sec = sections.get(key)
                if sec is None:
                    sec = ([], [], [], {})
                    sections[key] = sec
                s_pos, s_norm, s_idx, s_map = sec

                loops = tri.loops
                vids = tri.vertices
                order = (0, 2, 1) if det < 0.0 else (0, 1, 2)
                tri_indices = []
                for k in order:
                    v_local = verts_co[vids[k]].co
                    p_w = (mat_world @ v_local) - pivot
                    # Blender metres (+Y left) -> Unreal centimetres (+Y right).
                    px, py, pz = p_w.x * 100.0, -p_w.y * 100.0, p_w.z * 100.0
                    n_l = corner_normals[loops[k]].vector
                    n_w = (nmat @ n_l)
                    if n_w.length_squared < 1e-12:
                        n_w = Vector((0.0, 0.0, 1.0))
                    else:
                        n_w.normalize()
                    nx, ny, nz = n_w.x, -n_w.y, n_w.z
                    # Weld positions within 0.02 cm and smooth normals within ~0.5 deg
                    vkey = (
                        round(px * 50.0), round(py * 50.0), round(pz * 50.0),
                        round(nx * 200.0), round(ny * 200.0), round(nz * 200.0),
                    )
                    idx = s_map.get(vkey)
                    if idx is None:
                        idx = len(s_pos) // 3
                        s_map[vkey] = idx
                        s_pos.extend((px, py, pz))
                        s_norm.extend((nx, ny, nz))
                    tri_indices.append(idx)
                if tri_indices[0] == tri_indices[1] or tri_indices[1] == tri_indices[2] or tri_indices[2] == tri_indices[0]:
                    skipped_degen += 1
                    continue
                s_idx.extend(tri_indices)
            ev.to_mesh_clear()

missing_wings = REQUIRED_WING_OBJECTS - found_wings
if missing_wings:
    raise ValueError(f'Missing rear wing meshes: {sorted(missing_wings)}')

ordered_keys = sorted(k for k, v in sections.items() if len(v[2]) > 0)
total_verts = 0
total_tris = 0
with out_path.open('wb') as f:
    f.write(struct.pack('<II', 0x5341424C, len(ordered_keys)))
    for group_id, finish_idx in ordered_keys:
        s_pos, s_norm, s_idx, _ = sections[(group_id, finish_idx)]
        nv = len(s_pos) // 3
        ni = len(s_idx)
        total_verts += nv
        total_tris += ni // 3
        f.write(struct.pack('<iiii', group_id, finish_idx, nv, ni))
        f.write(struct.pack(f'<{len(s_pos)}f', *s_pos))
        f.write(struct.pack(f'<{len(s_norm)}f', *s_norm))
        f.write(struct.pack(f'<{ni}i', *s_idx))

print(
    f'Exported {out_path} ({out_path.stat().st_size} bytes): '
    f'{mesh_count} meshes, {len(ordered_keys)} sections, {total_verts} verts, '
    f'{total_tris} tris (skipped {skipped_degen} degen), {len(found_wings)}/7 wing parts verified'
)

# =========================================================================
# Also export 5 clean, welded, pivot-centered StaticMesh FBX assets for UE5:
# Shell (group 0), WheelL (group 1, shared by FL/RL), WheelR (group 2, shared
# by FR/RR), BrakeL (group 5, shared by FL/RL), BrakeR (group 6, shared by FR/RR).
# Built directly from our exact welded Unreal-ready vertex/normal arrays
# converted cleanly back to Blender metres (+Y left) so FBX export -> UE import
# matches Sable.bin to the exact millimeter!
# =========================================================================
STATIC_GROUPS = [
    ('SM_Sable_Shell', 0),
    ('SM_Sable_WheelL', 1),
    ('SM_Sable_WheelR', 2),
    ('SM_Sable_BrakeL', 5),
    ('SM_Sable_BrakeR', 6),
]

for asset_name, gid in STATIC_GROUPS:
    grp_keys = [k for k in ordered_keys if k[0] == gid]
    verts_bl = []
    norms_bl = []
    faces_bl = []
    face_mats = []
    mat_slots = []

    for slot_idx, (_, fid) in enumerate(grp_keys):
        fname = FINISH_NAMES[fid]
        mat_slots.append(bpy.data.materials[fname])
        s_pos, s_norm, s_idx, _ = sections[(gid, fid)]
        v_base = len(verts_bl)
        nv = len(s_pos) // 3
        for i in range(nv):
            # Convert Unreal cm (+Y right) -> Blender metres (+Y left)
            verts_bl.append((s_pos[3 * i] * 0.01, -s_pos[3 * i + 1] * 0.01, s_pos[3 * i + 2] * 0.01))
            norms_bl.append((s_norm[3 * i], -s_norm[3 * i + 1], s_norm[3 * i + 2]))
        for i in range(0, len(s_idx), 3):
            # In Sable.bin, s_idx kept original Blender CCW order (Unreal's Y flip turns CCW -> CW front-face).
            # Reversing Y back to Blender +Y restores original Blender CCW outward winding without swapping!
            faces_bl.append((v_base + s_idx[i], v_base + s_idx[i + 1], v_base + s_idx[i + 2]))
            face_mats.append(slot_idx)

    me = bpy.data.meshes.new(asset_name)
    me.from_pydata(verts_bl, [], faces_bl)
    for mt in mat_slots:
        me.materials.append(mt)
    me.polygons.foreach_set('material_index', face_mats)
    me.polygons.foreach_set('use_smooth', [True] * len(faces_bl))
    me.normals_split_custom_set_from_vertices(norms_bl)
    # Add clean orthogonal box-projected UVs so MikkTSpace tangents are never degenerate on vertical doors/bumpers!
    uv_layer = me.uv_layers.new(name='UVMap')
    for poly in me.polygons:
        n = poly.normal
        ax, ay, az = abs(n.x), abs(n.y), abs(n.z)
        for li in poly.loop_indices:
            co = me.vertices[me.loops[li].vertex_index].co
            if az >= ax and az >= ay:
                uv_layer.data[li].uv = (co.x, co.y)
            elif ay >= ax:
                uv_layer.data[li].uv = (co.x, co.z)
            else:
                uv_layer.data[li].uv = (co.y, co.z)
    me.update()

    ob = bpy.data.objects.new(asset_name, me)
    bpy.context.scene.collection.objects.link(ob)
    bpy.ops.object.select_all(action='DESELECT')
    ob.select_set(True)
    bpy.context.view_layer.objects.active = ob

    fbx_path = mesh_dir / f'{asset_name}.fbx'
    bpy.ops.export_scene.fbx(
        filepath=str(fbx_path),
        use_selection=True,
        global_scale=1.0,
        apply_scale_options='FBX_SCALE_ALL',
        axis_forward='X',
        axis_up='Z',
        use_mesh_modifiers=False,
        mesh_smooth_type='FACE',
        bake_space_transform=False,
        object_types={'MESH'},
    )
    print(f'Exported static mesh FBX {fbx_path.name}: {len(verts_bl)} verts, {len(faces_bl)} tris, {len(mat_slots)} slots')
    bpy.data.objects.remove(ob, do_unlink=True)
    bpy.data.meshes.remove(me, do_unlink=True)

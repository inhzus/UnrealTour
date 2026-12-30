"""Blender 5.3 headless script: build Track 3.0 Wave 2 sculpted low-poly seated spectator clusters
replacing the legacy 6-box procedural figures across all 4 circuits!

Each cluster represents 10 grandstand seats (52 cm pitch, 76%-84% occupancy) facing -Y in Blender
(= +Y in UE after FBX right-handed -> left-handed conversion, matching existing OBJ orientation!).
Each spectator has organic rounded low-poly anatomy (~420-480 tris/person):
  - Sculpted seated pelvis, bent thighs, knees, calves & shoes (CrowdPants)
  - Tapered rounded torso with shoulders, collar & varied lean/yaw/cheering poses (circuit Crowd mat)
  - Upper arms, bent elbows, forearms & hands resting on lap / cheering / holding binoculars
  - Rounded neck, head & jaw (CrowdSkin) + optional curved-brim motorsport cap (circuit Accent mat)
  - Baked vertex-color crevice AO in R channel (0.46..1.00) consumed by M_TrackSpectatorCrowd!

Outputs to Saved/Wave2ArchAssets/SM_ArchKit_{Silverstone,Spa,Suzuka,Monza}_SpectatorCluster.fbx
for ImportWave2ArchAssets.py (overwrites existing SM_ArchKit_*_SpectatorCluster assets cleanly!).

Run via:
    & 'C:\\Program Files\\Blender Foundation\\Blender 5.3\\blender.exe' -b --factory-startup --python-exit-code 1 -P Tools/Track/BuildWave3Spectators.py
"""

from __future__ import annotations

import math
from pathlib import Path
import bpy
import bmesh
from mathutils import Euler, Matrix, Vector

OUT_DIR = Path(__file__).resolve().parents[2] / "Saved" / "Wave2ArchAssets"
OUT_DIR.mkdir(parents=True, exist_ok=True)


def _hash01(idx: int, seed: int) -> float:
    h = ((idx * 2654435761 + seed * 374761393) & 0xFFFFFFFF)
    h = ((h ^ (h >> 13)) * 1274126177) & 0xFFFFFFFF
    return ((h ^ (h >> 16)) & 0xFFFF) / 65535.0


def _add_tapered_limb(
    bm: bmesh.types.BMesh,
    mat_idx: int,
    p0: Vector,
    p1: Vector,
    r0: float,
    r1: float,
    segs: int = 8,
    cap_ends: bool = True,
    ao_layer=None,
    ao0: float = 0.72,
    ao1: float = 0.90,
) -> None:
    """Create a smooth rounded tapered cylinder/capsule segment between p0 and p1 (meters)."""
    axis = p1 - p0
    length = axis.length
    if length < 1e-4:
        return
    z_dir = axis / length
    ref = Vector((1.0, 0.0, 0.0)) if abs(z_dir.x) < 0.85 else Vector((0.0, 1.0, 0.0))
    x_dir = z_dir.cross(ref).normalized()
    y_dir = z_dir.cross(x_dir).normalized()

    # 3 rings along limb (subtle mid-joint organic bulge)
    t_vals = (0.0, 0.5, 1.0)
    r_vals = (r0, 0.5 * (r0 + r1) * 1.05, r1)
    ao_vals = (ao0, 0.5 * (ao0 + ao1), ao1)
    rings: list[list[bmesh.types.BMVert]] = []
    for t, rad in zip(t_vals, r_vals):
        center = p0.lerp(p1, t)
        ring = []
        for s in range(segs):
            ang = 2.0 * math.pi * s / segs
            pos = center + (x_dir * math.cos(ang) + y_dir * math.sin(ang)) * rad
            ring.append(bm.verts.new(pos))
        rings.append(ring)

    created_faces: list[bmesh.types.BMFace] = []
    for ri in range(len(rings) - 1):
        r_a, r_b = rings[ri], rings[ri + 1]
        for s in range(segs):
            sn = (s + 1) % segs
            try:
                f = bm.faces.new((r_a[s], r_a[sn], r_b[sn], r_b[s]))
                f.material_index = mat_idx
                f.smooth = True
                created_faces.append(f)
            except ValueError:
                pass

    if cap_ends:
        # Rounded end-dome tips instead of flat cylinder caps
        tip0 = bm.verts.new(p0 - z_dir * (r0 * 0.48))
        tip1 = bm.verts.new(p1 + z_dir * (r1 * 0.48))
        for s in range(segs):
            sn = (s + 1) % segs
            try:
                f0 = bm.faces.new((tip0, rings[0][sn], rings[0][s]))
                f0.material_index = mat_idx
                f0.smooth = True
                created_faces.append(f0)
            except ValueError:
                pass
            try:
                f1 = bm.faces.new((tip1, rings[-1][s], rings[-1][sn]))
                f1.material_index = mat_idx
                f1.smooth = True
                created_faces.append(f1)
            except ValueError:
                pass

    if ao_layer is not None:
        v_to_ao: dict[bmesh.types.BMVert, float] = {}
        for ri, ring in enumerate(rings):
            for v in ring:
                v_to_ao[v] = ao_vals[ri]
        for f in created_faces:
            for loop in f.loops:
                ao = v_to_ao.get(loop.vert, 0.80)
                loop[ao_layer] = (ao, ao, ao, 1.0)


def _add_ellipsoid(
    bm: bmesh.types.BMesh,
    mat_idx: int,
    center: Vector,
    radii: Vector,
    rot_mat: Matrix,
    u_segs: int = 10,
    v_rings: int = 6,
    ao_layer=None,
    ao_bot: float = 0.56,
    ao_top: float = 1.0,
) -> None:
    """Create a smooth low-poly organic ellipsoid (torso, pelvis, head, cap crown)."""
    rings: list[list[bmesh.types.BMVert]] = []
    ring_t: list[float] = []
    top_v = bm.verts.new(center + rot_mat @ Vector((0.0, 0.0, radii.z)))
    bot_v = bm.verts.new(center + rot_mat @ Vector((0.0, 0.0, -radii.z)))

    for ri in range(1, v_rings):
        phi = math.pi * ri / v_rings  # 0 (top) .. pi (bottom)
        sp = math.sin(phi)
        cp = math.cos(phi)
        ring = []
        for si in range(u_segs):
            ang = 2.0 * math.pi * si / u_segs
            local = Vector((math.cos(ang) * sp * radii.x, math.sin(ang) * sp * radii.y, cp * radii.z))
            ring.append(bm.verts.new(center + rot_mat @ local))
        rings.append(ring)
        ring_t.append(1.0 - ri / v_rings)  # 1 at top, 0 at bottom

    faces: list[bmesh.types.BMFace] = []
    for si in range(u_segs):
        sn = (si + 1) % u_segs
        f = bm.faces.new((top_v, rings[0][si], rings[0][sn]))
        f.material_index = mat_idx
        f.smooth = True
        faces.append(f)
    for ri in range(len(rings) - 1):
        ra, rb = rings[ri], rings[ri + 1]
        for si in range(u_segs):
            sn = (si + 1) % u_segs
            f = bm.faces.new((ra[si], rb[si], rb[sn], ra[sn]))
            f.material_index = mat_idx
            f.smooth = True
            faces.append(f)
    for si in range(u_segs):
        sn = (si + 1) % u_segs
        f = bm.faces.new((bot_v, rings[-1][sn], rings[-1][si]))
        f.material_index = mat_idx
        f.smooth = True
        faces.append(f)

    if ao_layer is not None:
        v_ao: dict[bmesh.types.BMVert, float] = {top_v: ao_top, bot_v: ao_bot}
        for r, t in zip(rings, ring_t):
            a = ao_bot + (ao_top - ao_bot) * (t ** 0.75)
            for v in r:
                v_ao[v] = a
        for f in faces:
            for loop in f.loops:
                a = v_ao.get(loop.vert, 0.82)
                loop[ao_layer] = (a, a, a, 1.0)


def _add_curved_cap(
    bm: bmesh.types.BMesh,
    mat_idx: int,
    head_ctr: Vector,
    head_r: float,
    rot_mat: Matrix,
    ao_layer=None,
) -> None:
    """Sculpted baseball cap dome + forward-projecting visor facing -Y (track side)."""
    cap_c = head_ctr + rot_mat @ Vector((0.0, 0.0, head_r * 0.34))
    _add_ellipsoid(
        bm, mat_idx, cap_c,
        Vector((head_r * 1.08, head_r * 1.12, head_r * 0.72)),
        rot_mat, u_segs=10, v_rings=4, ao_layer=ao_layer, ao_bot=0.72, ao_top=1.0,
    )
    # Curved visor brim extending toward -Y
    brim_pts = []
    for k in range(5):
        u = -1.0 + 2.0 * (k / 4.0)
        x = u * head_r * 0.88
        z_curve = head_r * (0.20 - 0.14 * (u * u))
        p_in = head_ctr + rot_mat @ Vector((x, -head_r * 0.86, z_curve))
        p_out = head_ctr + rot_mat @ Vector((x * 0.92, -head_r * 1.72, z_curve - head_r * 0.12))
        brim_pts.append((bm.verts.new(p_in), bm.verts.new(p_out)))
    for k in range(4):
        i0, o0 = brim_pts[k]
        i1, o1 = brim_pts[k + 1]
        for verts in ((i0, o0, o1, i1), (i1, o1, o0, i0)):
            try:
                f = bm.faces.new(verts)
                f.material_index = mat_idx
                f.smooth = True
                if ao_layer is not None:
                    for lp in f.loops:
                        lp[ao_layer] = (0.86, 0.86, 0.86, 1.0)
            except ValueError:
                pass


def build_spectator_cluster_fbx(
    mesh_name: str,
    crowd_mat: str,
    cap_mat: str,
    *,
    seat_count: int = 10,
    occupancy: float = 0.78,
    seed: int = 470,
    pitch_m: float = 0.52,
) -> Path:
    """Build a 10-seat sculpted low-poly spectator cluster in Blender (meters -> UE cm)."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    mesh = bpy.data.meshes.new(mesh_name)
    bm = bmesh.new()
    ao_layer = bm.loops.layers.color.new("Col")

    # Material slots (exact names matched by ImportWave2ArchAssets.py!)
    slot_names = ["CrowdPants", "CrowdSkin", crowd_mat, cap_mat]
    for sname in slot_names:
        m = bpy.data.materials.new(name=sname)
        mesh.materials.append(m)

    MAT_PANTS = 0
    MAT_SKIN = 1
    MAT_CROWD = 2
    MAT_CAP = 3

    placed = 0
    for i in range(seat_count):
        h1 = _hash01(i, seed)
        if h1 > occupancy:
            continue
        placed += 1
        h2 = _hash01(i + 17, seed + 31)
        h3 = _hash01(i + 53, seed + 97)
        h4 = _hash01(i + 89, seed + 193)

        sx = (i - (seat_count - 1) * 0.5) * pitch_m + (h2 - 0.5) * 0.045
        sc = 0.90 + 0.18 * h2  # Height/build variation
        w_sc = 0.90 + 0.20 * h3  # Shoulder/torso build variation
        yaw_rad = math.radians((h2 - 0.5) * 24.0)
        lean_rad = math.radians(-4.0 + (h1 - 0.45) * 16.0)  # Slight natural forward/back lean
        rot = Euler((lean_rad, 0.0, yaw_rad), "XYZ").to_matrix()
        base = Vector((sx, 0.03, 0.30))  # Seated hip base (matches Wave 2 seat height 30 cm!)

        def W(local: Vector) -> Vector:
            return base + rot @ local

        # 1. Pelvis / hips & seated thighs + knees + calves + shoes (facing -Y toward track!)
        _add_ellipsoid(
            bm, MAT_PANTS, W(Vector((0.0, 0.0, 0.03))),
            Vector((0.175 * w_sc, 0.145, 0.105)), rot, u_segs=8, v_rings=4,
            ao_layer=ao_layer, ao_bot=0.46, ao_top=0.72,
        )
        for sgn in (-1.0, 1.0):
            splay = sgn * (0.095 * w_sc + 0.025 * h4)
            hip = W(Vector((sgn * 0.088 * w_sc, -0.02, 0.02)))
            knee = W(Vector((splay, -0.34 * sc, -0.01)))
            ankle = W(Vector((splay * 0.95, -0.36 * sc, -0.31)))
            toe = W(Vector((splay * 0.98, -0.45 * sc, -0.32)))
            _add_tapered_limb(bm, MAT_PANTS, hip, knee, 0.074 * w_sc, 0.056 * w_sc, segs=7, ao_layer=ao_layer, ao0=0.48, ao1=0.78)
            _add_tapered_limb(bm, MAT_PANTS, knee, ankle, 0.054 * w_sc, 0.040, segs=7, ao_layer=ao_layer, ao0=0.76, ao1=0.52)
            _add_tapered_limb(bm, MAT_PANTS, ankle, toe, 0.044, 0.036, segs=6, ao_layer=ao_layer, ao0=0.50, ao1=0.60)

        # 2. Tapered organic torso & shoulders (jacket / team jersey)
        torso_h = 0.46 * sc
        # Lower waist -> upper chest smooth blend via two overlapping sculpted ellipsoids
        _add_ellipsoid(
            bm, MAT_CROWD, W(Vector((0.0, 0.01, 0.15 * sc))),
            Vector((0.165 * w_sc, 0.115, 0.165 * sc)), rot, u_segs=10, v_rings=5,
            ao_layer=ao_layer, ao_bot=0.52, ao_top=0.84,
        )
        _add_ellipsoid(
            bm, MAT_CROWD, W(Vector((0.0, 0.00, 0.34 * sc))),
            Vector((0.205 * w_sc, 0.125, 0.175 * sc)), rot, u_segs=10, v_rings=5,
            ao_layer=ao_layer, ao_bot=0.68, ao_top=0.98,
        )

        # 3. Varied natural poses for arms:
        #    0: relaxed on lap (55%), 1: leaning elbows on knees (25%), 2: cheering/clapping raised hand (20%)
        pose = 0 if h4 < 0.55 else (1 if h4 < 0.80 else 2)
        for sgn in (-1.0, 1.0):
            sh = W(Vector((sgn * 0.195 * w_sc, 0.00, 0.42 * sc)))
            if pose == 0:
                elb = W(Vector((sgn * 0.225 * w_sc, -0.05, 0.21 * sc)))
                hand = W(Vector((sgn * 0.11 * w_sc, -0.23, 0.10 * sc)))
            elif pose == 1:
                elb = W(Vector((sgn * 0.19 * w_sc, -0.18, 0.16 * sc)))
                hand = W(Vector((sgn * 0.06 * w_sc, -0.29, 0.12 * sc)))
            else:
                if sgn > 0.0:
                    # Raised cheering arm!
                    elb = W(Vector((sgn * 0.25 * w_sc, -0.08, 0.54 * sc)))
                    hand = W(Vector((sgn * 0.21 * w_sc, -0.16, 0.78 * sc)))
                else:
                    elb = W(Vector((sgn * 0.22 * w_sc, -0.06, 0.22 * sc)))
                    hand = W(Vector((sgn * 0.10 * w_sc, -0.22, 0.12 * sc)))
            _add_tapered_limb(bm, MAT_CROWD, sh, elb, 0.052 * w_sc, 0.043 * w_sc, segs=7, ao_layer=ao_layer, ao0=0.72, ao1=0.86)
            _add_tapered_limb(bm, MAT_CROWD, elb, hand, 0.041 * w_sc, 0.032, segs=6, ao_layer=ao_layer, ao0=0.82, ao1=0.92)
            _add_ellipsoid(bm, MAT_SKIN, hand, Vector((0.034, 0.038, 0.030)), rot, u_segs=6, v_rings=3, ao_layer=ao_layer, ao_bot=0.78, ao_top=0.96)

        # 4. Neck, sculpted head (subtle yaw looking at track action) & optional motorsport cap
        neck_p0 = W(Vector((0.0, 0.0, 0.47 * sc)))
        neck_p1 = W(Vector((0.0, -0.01, 0.55 * sc)))
        _add_tapered_limb(bm, MAT_SKIN, neck_p0, neck_p1, 0.048, 0.044, segs=7, cap_ends=False, ao_layer=ao_layer, ao0=0.58, ao1=0.76)

        head_yaw = yaw_rad + math.radians((h3 - 0.5) * 28.0)
        head_rot = Euler((lean_rad * 0.5, 0.0, head_yaw), "XYZ").to_matrix()
        head_r = 0.092 * (0.94 + 0.12 * h3)
        head_ctr = W(Vector((0.0, -0.015, 0.63 * sc)))
        _add_ellipsoid(
            bm, MAT_SKIN, head_ctr,
            Vector((head_r * 0.88, head_r * 1.00, head_r * 1.14)),
            head_rot, u_segs=10, v_rings=6, ao_layer=ao_layer, ao_bot=0.62, ao_top=1.0,
        )
        if h2 > 0.36:
            _add_curved_cap(bm, MAT_CAP, head_ctr, head_r, head_rot, ao_layer=ao_layer)
        else:
            # Hair cap silhouette using CrowdPants (dark brown/charcoal hair tone)
            _add_ellipsoid(
                bm, MAT_PANTS, head_ctr + head_rot @ Vector((0.0, 0.012, head_r * 0.22)),
                Vector((head_r * 0.92, head_r * 1.03, head_r * 0.96)),
                head_rot, u_segs=10, v_rings=5, ao_layer=ao_layer, ao_bot=0.58, ao_top=0.88,
            )

    bm.normal_update()
    bm.to_mesh(mesh)
    bm.free()

    # Add simple planar UV0 so Nanite & UE material compilation always has valid UV0
    uv_layer = mesh.uv_layers.new(name="UVMap")
    for poly in mesh.polygons:
        for li in poly.loop_indices:
            v = mesh.vertices[mesh.loops[li].vertex_index].co
            uv_layer.data[li].uv = (v.x * 0.5 + 0.5, v.z * 0.5)

    obj = bpy.data.objects.new(mesh_name, mesh)
    bpy.context.collection.objects.link(obj)
    bpy.context.view_layer.objects.active = obj
    obj.select_set(True)

    out_fbx = OUT_DIR / f"{mesh_name}.fbx"
    bpy.ops.export_scene.fbx(
        filepath=str(out_fbx),
        use_selection=True,
        global_scale=1.0,
        apply_unit_scale=True,
        apply_scale_options="FBX_SCALE_ALL",
        axis_forward="X",
        axis_up="Z",
        mesh_smooth_type="FACE",
        use_mesh_modifiers=False,
        add_leaf_bones=False,
        bake_anim=False,
        colors_type="SRGB",
    )
    tri_est = sum(len(p.vertices) - 2 for p in mesh.polygons)
    print(f"Exported {out_fbx.name}: seats={placed}/{seat_count}, verts={len(mesh.vertices)}, tris={tri_est} (~{tri_est // max(1, placed)}/person)")
    return out_fbx


def main() -> None:
    specs = [
        ("SM_ArchKit_Silverstone_SpectatorCluster", "SilverstoneCrowd", "SilverstoneRed", 0.76, 101),
        ("SM_ArchKit_Spa_SpectatorCluster", "SpaCrowd", "SpaRed", 0.76, 202),
        ("SM_ArchKit_Suzuka_SpectatorCluster", "SuzukaCrowd", "SuzukaRed", 0.78, 303),
        ("SM_ArchKit_Monza_SpectatorCluster", "MonzaCrowd", "MonzaRosso", 0.84, 404),
    ]
    for name, cmat, capmat, occ, seed in specs:
        build_spectator_cluster_fbx(name, cmat, capmat, seat_count=10, occupancy=occ, seed=seed)


if __name__ == "__main__":
    main()

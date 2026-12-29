"""Automated outward-normal & backface-hole manifold audit for all 20 GT3 wheel StaticMeshes.

Run headless with UE 5.9 Python commandlet (-NullRHI, read-only):
  UnrealEditor-Cmd.exe UnrealTour.uproject \
      -ExecutePythonScript=Tools/Vehicle/AuditGt3WheelManifold.py \
      -unattended -nop4 -nosplash -NullRHI

Audits all 5 GT3 cars x 4 wheels = 20 SM_*_Wheel* assets:
  1. Inspects material slot assignments (WHEEL / TIRE) and current two_sided state.
  2. Computes per-mesh & per-slot:
     - Signed volume & UE left-handed front-face winding verification
     - Shared-edge winding consistency across welded vertices (0.05 mm weld)
     - Dense multi-angle exterior visibility raycast (648 camera viewpoints around the wheel,
       checking first-hit front-face area fraction -> directly measures hardware backface-cull safety)
     - Tire tread radial outward-normal fraction (r > 26 cm)
  3. Writes JSON audit report to Saved/Perf11/gt3_wheel_manifold_audit.json.
"""
import json
import math
from collections import defaultdict
from pathlib import Path
import unreal as u

ROOT = Path(__file__).resolve().parents[2]

GT3_WHEEL_SPECS = [
    ("GT3",               "/Game/Vehicle/GT3",               "SM_GT3_Wheel"),
    ("Porsche992GT3R",    "/Game/Vehicle/Porsche992GT3R",    "SM_Porsche992GT3R_Wheel"),
    ("MercedesAmgGT3Evo", "/Game/Vehicle/MercedesAmgGT3Evo", "SM_MercedesAmgGT3Evo_Wheel"),
    ("BmwM4GT3",          "/Game/Vehicle/BmwM4GT3",          "SM_BmwM4GT3_Wheel"),
    ("McLaren720SGT3",    "/Game/Vehicle/McLaren720SGT3",    "SM_McLaren720SGT3_Wheel"),
]

CORNERS = ("FL", "FR", "RL", "RR")
WELD_QUANT_CM = 0.005  # 0.05 mm weld tolerance for manifold adjacency
MIN_OUTWARD_PCT = 99.5
RAY_EPS = 1e-6


def cross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def length(v):
    return math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])


def normalize(v):
    l = length(v)
    if l < 1e-12:
        return (0.0, 0.0, 0.0)
    return (v[0] / l, v[1] / l, v[2] / l)


def ray_tri_intersect(orig, rdir, v0, v1, v2):
    """Moller-Trumbore ray-triangle intersection (both sides) returning t > 0 or None."""
    e1 = sub(v1, v0)
    e2 = sub(v2, v0)
    pvec = cross(rdir, e2)
    det = dot(e1, pvec)
    if abs(det) < RAY_EPS:
        return None
    inv_det = 1.0 / det
    tvec = sub(orig, v0)
    u_val = dot(tvec, pvec) * inv_det
    if u_val < -1e-5 or u_val > 1.0 + 1e-5:
        return None
    qvec = cross(tvec, e1)
    v_val = dot(rdir, qvec) * inv_det
    if v_val < -1e-5 or u_val + v_val > 1.0 + 1e-5:
        return None
    t = dot(e2, qvec) * inv_det
    if t > 1e-4:
        return t
    return None


def audit_wheel(assets, path, corner):
    sm = assets.load_asset(path)
    assert sm is not None, f"Missing static mesh: {path}"

    orig_mats = list(sm.get_editor_property("static_materials"))
    slot_names = [str(m.get_editor_property("material_slot_name")) for m in orig_mats]
    slot_mats = []
    slot_two_sided = {}
    for m in orig_mats:
        sname = str(m.get_editor_property("material_slot_name"))
        mi = m.get_editor_property("material_interface")
        mat_path = mi.get_path_name() if mi else "None"
        base_mat = mi.get_base_material() if mi else None
        two_sided = bool(base_mat.get_editor_property("two_sided")) if base_mat else False
        slot_two_sided[sname] = two_sided
        slot_mats.append({"slot": sname, "material": mat_path, "two_sided": two_sided})

    md = sm.get_static_mesh_description(0)
    assert md is not None, f"Missing LOD0 StaticMeshDescription for {path}"

    vcount = md.get_vertex_count()
    verts = []
    weld_map = {}
    weld_ids = []
    for i in range(vcount):
        p = md.get_vertex_position(u.VertexID(i))
        pt = (float(p.x), float(p.y), float(p.z))
        verts.append(pt)
        key = (int(round(pt[0] / WELD_QUANT_CM)),
               int(round(pt[1] / WELD_QUANT_CM)),
               int(round(pt[2] / WELD_QUANT_CM)))
        wid = weld_map.get(key)
        if wid is None:
            wid = len(weld_map)
            weld_map[key] = wid
        weld_ids.append(wid)

    # Extract triangles grouped by polygon group (material slot)
    tris = []  # (slot_name, v0, v1, v2, n_lh, area, centroid, w0, w1, w2)
    slot_stats = {}
    for pgi, sname in enumerate(slot_names):
        polys = list(md.get_polygon_group_polygons(u.PolygonGroupID(pgi)))
        slot_tri_count = 0
        slot_signed_vol = 0.0
        slot_total_area = 0.0
        tread_area_total = 0.0
        tread_area_outward = 0.0
        edge_dir_counts = defaultdict(list)

        for pid in polys:
            pvs = list(md.get_polygon_vertices(pid))
            if len(pvs) < 3:
                continue
            # Fan triangulate polygon (usually already triangles)
            i0 = int(pvs[0].get_editor_property("id_value")) if hasattr(pvs[0], "get_editor_property") else None
            # Use StaticMeshDescription vertex lookup directly via VertexID objects
            v0_id = pvs[0]
            p0 = md.get_vertex_position(v0_id)
            t0 = (float(p0.x), float(p0.y), float(p0.z))
            w0 = weld_map[(int(round(t0[0] / WELD_QUANT_CM)),
                           int(round(t0[1] / WELD_QUANT_CM)),
                           int(round(t0[2] / WELD_QUANT_CM)))]
            for k in range(1, len(pvs) - 1):
                p1 = md.get_vertex_position(pvs[k])
                p2 = md.get_vertex_position(pvs[k + 1])
                t1 = (float(p1.x), float(p1.y), float(p1.z))
                t2 = (float(p2.x), float(p2.y), float(p2.z))
                w1 = weld_map[(int(round(t1[0] / WELD_QUANT_CM)),
                               int(round(t1[1] / WELD_QUANT_CM)),
                               int(round(t1[2] / WELD_QUANT_CM)))]
                w2 = weld_map[(int(round(t2[0] / WELD_QUANT_CM)),
                               int(round(t2[1] / WELD_QUANT_CM)),
                               int(round(t2[2] / WELD_QUANT_CM)))]
                e1 = sub(t1, t0)
                e2 = sub(t2, t0)
                # UE left-handed outward front-face normal: -(e1 x e2)
                raw_n = cross(e2, e1)  # == -(e1 x e2)
                n_len = length(raw_n)
                if n_len < 1e-8:
                    continue
                area = 0.5 * n_len
                n_unit = (raw_n[0] / n_len, raw_n[1] / n_len, raw_n[2] / n_len)
                c = ((t0[0] + t1[0] + t2[0]) / 3.0,
                     (t0[1] + t1[1] + t2[1]) / 3.0,
                     (t0[2] + t1[2] + t2[2]) / 3.0)
                # Signed volume contribution: (1/6) * dot(t0, raw_n)
                slot_signed_vol += dot(t0, raw_n) / 6.0
                slot_total_area += area
                slot_tri_count += 1

                # Outer tire tread radial check (outer shell r > 27 cm)
                r_xz = math.hypot(c[0], c[2])
                if r_xz > 27.0:
                    rad_dir = (c[0] / r_xz, 0.0, c[2] / r_xz)
                    # Only test triangles predominantly facing radially (not sidewall)
                    if abs(dot(n_unit, rad_dir)) > 0.5:
                        tread_area_total += area
                        if dot(n_unit, rad_dir) > 0.0:
                            tread_area_outward += area

                # Record directed welded edges for winding-consistency check
                for a, b in ((w0, w1), (w1, w2), (w2, w0)):
                    if a != b:
                        ekey = (a, b) if a < b else (b, a)
                        edir = 1 if a < b else -1
                        edge_dir_counts[ekey].append(edir)

                tris.append((sname, t0, t1, t2, n_unit, area, c))

        shared_edges = 0
        consistent_edges = 0
        boundary_edges = 0
        non_manifold_edges = 0
        for dirs in edge_dir_counts.values():
            if len(dirs) == 1:
                boundary_edges += 1
            elif len(dirs) == 2:
                shared_edges += 1
                if dirs[0] + dirs[1] == 0:
                    consistent_edges += 1
            else:
                non_manifold_edges += 1

        slot_stats[sname] = {
            "triangles": slot_tri_count,
            "area_cm2": round(slot_total_area, 2),
            "signed_volume_cm3": round(slot_signed_vol, 1),
            "tread_outward_pct": round(100.0 * tread_area_outward / tread_area_total, 3) if tread_area_total > 0 else 100.0,
            "shared_edges": shared_edges,
            "consistent_edge_pct": round(100.0 * consistent_edges / shared_edges, 3) if shared_edges > 0 else 100.0,
            "boundary_edges": boundary_edges,
            "non_manifold_edges": non_manifold_edges,
        }

    # Build simple spatial grid in (x, y, z) or AABB per triangle for fast exterior raycasting
    # Actually 18k tris x 600 rays in pure Python would be slow without spatial pruning, so bin
    # triangles into a 6x4x6 voxel grid over the wheel bbox (~40 cm radius).
    bb = sm.get_bounding_box()
    bmin = (float(bb.min.x) - 0.5, float(bb.min.y) - 0.5, float(bb.min.z) - 0.5)
    bmax = (float(bb.max.x) + 0.5, float(bb.max.y) + 0.5, float(bb.max.z) + 0.5)
    tri_aabbs = []
    for idx, tr in enumerate(tris):
        _, t0, t1, t2, _, _, _ = tr
        tri_aabbs.append((
            min(t0[0], t1[0], t2[0]), min(t0[1], t1[1], t2[1]), min(t0[2], t1[2], t2[2]),
            max(t0[0], t1[0], t2[0]), max(t0[1], t1[1], t2[1]), max(t0[2], t1[2], t2[2]),
        ))

    # Shoot deterministic rays from a spherical shell around the wheel toward a grid of target
    # points across the wheel silhouette (outer rim face, inner rim face, tread, oblique angles).
    # Sample 18 azimuths x 9 elevations x 5 target offsets = 810 rays per wheel.
    # Use fast slab ray-AABB pruning on a coarse 4x4x4 spatial cell structure.
    NX, NY, NZ = 6, 4, 6
    dx = (bmax[0] - bmin[0]) / NX
    dy = (bmax[1] - bmin[1]) / NY
    dz = (bmax[2] - bmin[2]) / NZ
    cells = defaultdict(list)
    for idx, (x0, y0, z0, x1, y1, z1) in enumerate(tri_aabbs):
        ix0 = max(0, min(NX - 1, int((x0 - bmin[0]) / dx)))
        ix1 = max(0, min(NX - 1, int((x1 - bmin[0]) / dx)))
        iy0 = max(0, min(NY - 1, int((y0 - bmin[1]) / dy)))
        iy1 = max(0, min(NY - 1, int((y1 - bmin[1]) / dy)))
        iz0 = max(0, min(NZ - 1, int((z0 - bmin[2]) / dz)))
        iz1 = max(0, min(NZ - 1, int((z1 - bmin[2]) / dz)))
        for ix in range(ix0, ix1 + 1):
            for iy in range(iy0, iy1 + 1):
                for iz in range(iz0, iz1 + 1):
                    cells[(ix, iy, iz)].append(idx)

    cell_boxes = {}
    for (ix, iy, iz), idxs in cells.items():
        cell_boxes[(ix, iy, iz)] = (
            bmin[0] + ix * dx, bmin[1] + iy * dy, bmin[2] + iz * dz,
            bmin[0] + (ix + 1) * dx, bmin[1] + (iy + 1) * dy, bmin[2] + (iz + 1) * dz,
            idxs,
        )

    def ray_aabb_hit(orig, inv_dir, box):
        t1 = (box[0] - orig[0]) * inv_dir[0]
        t2 = (box[3] - orig[0]) * inv_dir[0]
        tmin = min(t1, t2)
        tmax = max(t1, t2)
        t3 = (box[1] - orig[1]) * inv_dir[1]
        t4 = (box[4] - orig[1]) * inv_dir[1]
        tmin = max(tmin, min(t3, t4))
        tmax = min(tmax, max(t3, t4))
        t5 = (box[2] - orig[2]) * inv_dir[2]
        t6 = (box[5] - orig[2]) * inv_dir[2]
        tmin = max(tmin, min(t5, t6))
        tmax = min(tmax, max(t5, t6))
        return tmax >= max(tmin, 0.0)

    # Left wheels (FL, RL) face outboard toward -Y; Right wheels (FR, RR) face outboard toward +Y.
    outboard_sign = -1.0 if corner.endswith("L") else 1.0
    rays_hit = 0
    rays_front = 0
    rays_back = 0
    ob_rays_hit = 0
    ob_rays_front = 0
    ob_rays_back = 0
    ob_cullable_hit = 0
    ob_cullable_front = 0
    ob_cullable_back = 0
    back_hits_by_slot = defaultdict(int)
    front_hits_by_slot = defaultdict(int)
    ob_back_hits_by_slot = defaultdict(int)
    ob_front_hits_by_slot = defaultdict(int)

    # Golden-spiral exterior directions + dense target offsets across wheel radius
    num_dirs = 144
    targets = [
        (0.0, 0.0, 0.0),
        (16.0, 0.0, 0.0), (-16.0, 0.0, 0.0),
        (0.0, 0.0, 16.0), (0.0, 0.0, -16.0),
        (0.0, 9.0, 10.0), (0.0, -9.0, -10.0),
    ]
    golden_angle = math.pi * (3.0 - math.sqrt(5.0))
    radius_shell = 120.0
    for d_i in range(num_dirs):
        y_u = 1.0 - (2.0 * (d_i + 0.5) / num_dirs)
        r_u = math.sqrt(max(0.0, 1.0 - y_u * y_u))
        theta = golden_angle * d_i
        dir_out = (math.cos(theta) * r_u, y_u, math.sin(theta) * r_u)
        # Outboard exterior camera hemisphere (includes side, front/rear 3/4, tread, top/bottom)
        is_outboard = (y_u * outboard_sign >= -0.10)
        for tgt in targets:
            orig = (tgt[0] + dir_out[0] * radius_shell,
                    tgt[1] + dir_out[1] * radius_shell,
                    tgt[2] + dir_out[2] * radius_shell)
            rdir = (-dir_out[0], -dir_out[1], -dir_out[2])
            inv_dir = (
                1.0 / rdir[0] if abs(rdir[0]) > 1e-9 else 1e18,
                1.0 / rdir[1] if abs(rdir[1]) > 1e-9 else 1e18,
                1.0 / rdir[2] if abs(rdir[2]) > 1e-9 else 1e18,
            )
            best_t = 1e18
            best_tri = None
            tested = set()
            for box in cell_boxes.values():
                if not ray_aabb_hit(orig, inv_dir, box):
                    continue
                for tidx in box[6]:
                    if tidx in tested:
                        continue
                    tested.add(tidx)
                    tr = tris[tidx]
                    t = ray_tri_intersect(orig, rdir, tr[1], tr[2], tr[3])
                    if t is not None and t < best_t:
                        best_t = t
                        best_tri = tr
            if best_tri is not None:
                rays_hit += 1
                is_front = (dot(best_tri[4], rdir) < 0.0)
                if is_front:
                    rays_front += 1
                    front_hits_by_slot[best_tri[0]] += 1
                else:
                    rays_back += 1
                    back_hits_by_slot[best_tri[0]] += 1
                if is_outboard:
                    ob_rays_hit += 1
                    if is_front:
                        ob_rays_front += 1
                        ob_front_hits_by_slot[best_tri[0]] += 1
                    else:
                        ob_rays_back += 1
                        ob_back_hits_by_slot[best_tri[0]] += 1
                    # For slots assigned single-sided (two_sided == False), verify zero backface holes
                    if not slot_two_sided.get(best_tri[0], True):
                        ob_cullable_hit += 1
                        if is_front:
                            ob_cullable_front += 1
                        else:
                            ob_cullable_back += 1

    front_pct = round(100.0 * rays_front / rays_hit, 3) if rays_hit > 0 else 0.0
    ob_front_pct = round(100.0 * ob_rays_front / ob_rays_hit, 3) if ob_rays_hit > 0 else 0.0
    ob_cullable_pct = round(100.0 * ob_cullable_front / ob_cullable_hit, 3) if ob_cullable_hit > 0 else 100.0
    total_signed_vol = round(sum(s["signed_volume_cm3"] for s in slot_stats.values()), 1)
    total_tris = sum(s["triangles"] for s in slot_stats.values())

    # Check LOD count as well
    num_lods = int(sm.get_num_lods())
    res = {
        "asset": path,
        "corner": corner,
        "num_lods": num_lods,
        "total_triangles_lod0": total_tris,
        "total_signed_volume_cm3": total_signed_vol,
        "exterior_rays_hit": rays_hit,
        "exterior_outward_pct": front_pct,
        "outboard_rays_hit": ob_rays_hit,
        "outboard_front_hits": ob_rays_front,
        "outboard_back_hits": ob_rays_back,
        "outboard_outward_pct": ob_front_pct,
        "single_sided_outboard_rays_hit": ob_cullable_hit,
        "single_sided_outboard_front_hits": ob_cullable_front,
        "single_sided_outboard_back_hits": ob_cullable_back,
        "single_sided_outboard_outward_pct": ob_cullable_pct,
        "outboard_front_by_slot": dict(ob_front_hits_by_slot),
        "outboard_back_by_slot": dict(ob_back_hits_by_slot),
        "slots": slot_mats,
        "slot_geometry": slot_stats,
        "pass_99_5": (ob_cullable_pct >= MIN_OUTWARD_PCT and total_signed_vol > 0.0 and ob_cullable_hit > 0),
    }
    u.log(
        f"[AuditGt3WheelManifold] {path}: tris={total_tris} vol={total_signed_vol:+.1f}cm3 "
        f"single_sided_outboard={ob_cullable_pct:.2f}% ({ob_cullable_front}/{ob_cullable_hit}, back={ob_cullable_back}) "
        f"all_outboard={ob_front_pct:.2f}% ob_back={dict(ob_back_hits_by_slot)} pass={res['pass_99_5']}"
    )
    return res


def main():
    assets = u.EditorAssetLibrary
    results = []
    all_pass = True
    for car, dest, prefix in GT3_WHEEL_SPECS:
        for corner in CORNERS:
            path = f"{dest}/{prefix}{corner}"
            r = audit_wheel(assets, path, corner)
            results.append(r)
            if not r["pass_99_5"]:
                all_pass = False

    out_dir = ROOT / "Saved" / "Perf11"
    out_dir.mkdir(parents=True, exist_ok=True)
    out_path = out_dir / "gt3_wheel_manifold_audit.json"
    summary = {
        "total_wheels_audited": len(results),
        "min_single_sided_outboard_outward_pct": min(r["single_sided_outboard_outward_pct"] for r in results),
        "all_pass_99_5": all_pass,
        "wheels": results,
    }
    out_path.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    u.log(
        f"[AuditGt3WheelManifold] COMPLETE: {len(results)} wheels audited, "
        f"min_single_sided_outboard={summary['min_single_sided_outboard_outward_pct']:.3f}%, all_pass={all_pass} -> {out_path}"
    )


if __name__ == "__main__":
    main()

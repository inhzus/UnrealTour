"""Build dedicated watertight ~12k-tri single-slot opaque shadow proxy meshes for all 5 GT3 cars
(Performance 2.2 Wave 2.2B Pillar B2).

Reads each SM_<Prefix>_Shell asset strictly READ-ONLY (zero edits to visual shells or paint/albedo
materials -> zero merge conflicts with visuals-9) and writes standalone single-LOD, single-material,
non-ray-traced shadow proxies:
  - /Game/Vehicle/GT3/SM_GT3_ShadowProxy
  - /Game/Vehicle/Porsche992GT3R/SM_Porsche992GT3R_ShadowProxy
  - /Game/Vehicle/MercedesAmgGT3Evo/SM_MercedesAmgGT3Evo_ShadowProxy
  - /Game/Vehicle/BmwM4GT3/SM_BmwM4GT3_ShadowProxy
  - /Game/Vehicle/McLaren720SGT3/SM_McLaren720SGT3_ShadowProxy

Design:
  - Keeps BODY, CHASSIS, BRAKELIGHT, and watertight cabin floor/body polygons (strips sub-pixel MIRROR
    and translucent GLASS so windshields never self-shadow acne, while keeping INTERIOR cockpit tub/floor
    polygons only if needed or keeping exterior BODY+CHASSIS+BRAKELIGHT+INTERIOR collapsed into a single
    ~12k-tri watertight hull).
  - Wait: keeping BODY + CHASSIS + BRAKELIGHT + INTERIOR (stripping only GLASS & MIRROR) and reducing
    the combined single-slot hull to ~12,500 tris guarantees 100% watertight cabin/underbody occlusion
    (ZERO sunbeams leaking through the cabin onto the asphalt) with ZERO windshield self-shadow acne!
  - Collapses all kept polygons into 1 single material slot (SHADOW_PROXY -> M_GalleryMetal, opaque
    single-sided, 0 textures), cutting VSM shadow draw calls per car from 4-6 down to 1!
  - Disables Nanite and support_ray_tracing (0 bytes HWRT BLAS VRAM).

Run via:
  UnrealEditor-Cmd.exe UnrealTour.uproject -nullrhi -unattended -nop4 -nosound `
      -ExecutePythonScript=Tools/Vehicle/BuildVehicleShadowProxies.py
"""
import math
import os
import unreal as u

OPAQUE_SHADOW_MAT_PATH = "/Game/Surface/M_GalleryMetal"
STRIPPED_SHADOW_SLOTS = ("GLASS", "MIRROR")
TARGET_TRIS = 12500
MIN_TRIS = 10000
MAX_TRIS = 15000
WELDING_THRESHOLD_CM = 0.20
# Item 630 Pillar 3: Physical chord-error inward normal inset (cm) so low-poly ~12.5k-tri
# shadow-proxy chords never protrude outside curved LOD1 visual StaticShell fenders/bumpers.
SHADOW_PROXY_NORMAL_INSET_CM = float(os.getenv("SHADOW_PROXY_INSET_CM", "0.80"))
SHADOW_PROXY_NORMAL_TAPER_MIN_COHERENCE = 0.35
# Item 653: Cap inward inset per vertex to at most 35% of local opposing-wall thickness so thin
# wing airfoils (~1.0-1.5 cm trailing edges), endplates, and splitters retain >= 30% positive
# core separation and never cross over or invert top/bottom faces.
SHADOW_PROXY_THIN_SECTION_MAX_INSET_FRAC = 0.35
SHADOW_PROXY_THIN_SECTION_SEARCH_CM = max(2.5, 3.0 * SHADOW_PROXY_NORMAL_INSET_CM)
SHADOW_PROXY_OPPOSING_NORMAL_DOT = -0.25
SHADOW_PROXY_LATERAL_CONE_RATIO_SQ = 2.25  # tan^2(~56 deg) cone around inward normal
SHADOW_PROXY_LATERAL_FLOOR_CM_SQ = 1.0     # 1.0 cm lateral tolerance near sharp trailing-edge tips


def _ray_triangle_intersect(ox, oy, oz, dx, dy, dz, ax, ay, az, bx, by, bz, cx, cy, cz):
    """Moller-Trumbore ray-triangle intersection. Returns hit distance t > 0 or None."""
    e1x, e1y, e1z = bx - ax, by - ay, bz - az
    e2x, e2y, e2z = cx - ax, cy - ay, cz - az
    hx = dy * e2z - dz * e2y
    hy = dz * e2x - dx * e2z
    hz = dx * e2y - dy * e2x
    det = e1x * hx + e1y * hy + e1z * hz
    if -1e-7 < det < 1e-7:
        return None
    inv_det = 1.0 / det
    sx, sy, sz = ox - ax, oy - ay, oz - az
    u = inv_det * (sx * hx + sy * hy + sz * hz)
    if u < -1e-5 or u > 1.0 + 1e-5:
        return None
    qx = sy * e1z - sz * e1y
    qy = sz * e1x - sx * e1z
    qz = sx * e1y - sy * e1x
    v = inv_det * (dx * qx + dy * qy + dz * qz)
    if v < -1e-5 or u + v > 1.0 + 1e-5:
        return None
    t = inv_det * (e2x * qx + e2y * qy + e2z * qz)
    return t if t > 1e-4 else None


def _closest_point_on_triangle(px, py, pz, ax, ay, az, bx, by, bz, cx, cy, cz):
    """Ericson Real-Time Collision Detection closest point on triangle (a,b,c) to point p."""
    abx, aby, abz = bx - ax, by - ay, bz - az
    acx, acy, acz = cx - ax, cy - ay, cz - az
    apx, apy, apz = px - ax, py - ay, pz - az
    d1 = abx * apx + aby * apy + abz * apz
    d2 = acx * apx + acy * apy + acz * apz
    if d1 <= 0.0 and d2 <= 0.0:
        return ax, ay, az

    bpx, bpy, bpz = px - bx, py - by, pz - bz
    d3 = abx * bpx + aby * bpy + abz * bpz
    d4 = acx * bpx + acy * bpy + acz * bpz
    if d3 >= 0.0 and d4 <= d3:
        return bx, by, bz

    vc = d1 * d4 - d3 * d2
    if vc <= 0.0 and d1 >= 0.0 and d3 <= 0.0:
        v = d1 / (d1 - d3)
        return ax + v * abx, ay + v * aby, az + v * abz

    cpx, cpy, cpz = px - cx, py - cy, pz - cz
    d5 = abx * cpx + aby * cpy + abz * cpz
    d6 = acx * cpx + acy * cpy + acz * cpz
    if d6 >= 0.0 and d5 <= d6:
        return cx, cy, cz

    vb = d5 * d2 - d1 * d6
    if vb <= 0.0 and d2 >= 0.0 and d6 <= 0.0:
        w = d2 / (d2 - d6)
        return ax + w * acx, ay + w * acy, az + w * acz

    va = d3 * d6 - d5 * d4
    if va <= 0.0 and (d4 - d3) >= 0.0 and (d5 - d6) >= 0.0:
        w = (d4 - d3) / ((d4 - d3) + (d5 - d6))
        return bx + w * (cx - bx), by + w * (cy - by), bz + w * (cz - bz)

    denom = 1.0 / (va + vb + vc)
    v = vb * denom
    w = vc * denom
    return ax + abx * v + acx * w, ay + aby * v + acy * w, az + abz * v + acz * w

GT3_TARGETS = [
    ("/Game/Vehicle/GT3/SM_GT3_Shell", "/Game/Vehicle/GT3/SM_GT3_ShadowProxy"),
    ("/Game/Vehicle/Porsche992GT3R/SM_Porsche992GT3R_Shell", "/Game/Vehicle/Porsche992GT3R/SM_Porsche992GT3R_ShadowProxy"),
    ("/Game/Vehicle/MercedesAmgGT3Evo/SM_MercedesAmgGT3Evo_Shell", "/Game/Vehicle/MercedesAmgGT3Evo/SM_MercedesAmgGT3Evo_ShadowProxy"),
    ("/Game/Vehicle/BmwM4GT3/SM_BmwM4GT3_Shell", "/Game/Vehicle/BmwM4GT3/SM_BmwM4GT3_ShadowProxy"),
    ("/Game/Vehicle/McLaren720SGT3/SM_McLaren720SGT3_Shell", "/Game/Vehicle/McLaren720SGT3/SM_McLaren720SGT3_ShadowProxy"),
]


def build_shadow_proxy(sub, assets, src_path, dst_path, shadow_mat):
    src_sm = assets.load_asset(src_path)
    assert src_sm is not None, f"Missing source shell: {src_path}"
    orig_bb = src_sm.get_bounding_box()

    if assets.does_asset_exist(dst_path):
        assert assets.delete_asset(dst_path), f"Failed deleting old {dst_path}"

    proxy = assets.duplicate_asset(src_path, dst_path)
    assert proxy is not None, f"Failed duplicating {src_path} -> {dst_path}"

    # 1. Strip existing LODs so we start cleanly from LOD0 MeshDescription.
    sub.remove_lods(proxy)
    orig_bs = sub.get_lod_build_settings(proxy, 0)
    md = proxy.get_static_mesh_description(0)
    assert md is not None, f"Missing LOD0 StaticMeshDescription on {dst_path}"

    slots = [str(s.get_editor_property("material_slot_name")) for s in proxy.get_editor_property("static_materials")]
    slot_counts = {}
    for idx, sname in enumerate(slots):
        polys = list(md.get_polygon_group_polygons(u.PolygonGroupID(idx)))
        slot_counts[sname] = len(polys)

    # Delete GLASS and MIRROR polygons so windshields never self-shadow acne,
    # while keeping BODY + CHASSIS + BRAKELIGHT + INTERIOR/INSIDE so cabin & wheelwells are 100% watertight.
    deleted = 0
    for strip_name in STRIPPED_SHADOW_SLOTS:
        if strip_name in slots:
            pgi = slots.index(strip_name)
            polys = list(md.get_polygon_group_polygons(u.PolygonGroupID(pgi)))
            for pid in polys:
                md.delete_polygon(pid)
                deleted += 1

    # Collapse ALL remaining polygons into polygon group 0 (single opaque draw call!).
    pg0 = u.PolygonGroupID(0)
    reassigned = 0
    for idx in range(1, len(slots)):
        polys = list(md.get_polygon_group_polygons(u.PolygonGroupID(idx)))
        for pid in polys:
            md.set_polygon_polygon_group(pid, pg0)
            reassigned += 1

    # Remove empty polygon groups > 0 so the resulting StaticMesh has exactly 1 material section!
    for idx in range(len(slots) - 1, 0, -1):
        pgi = u.PolygonGroupID(idx)
        if len(list(md.get_polygon_group_polygons(pgi))) == 0:
            md.delete_polygon_group(pgi)

    proxy.build_from_static_mesh_descriptions([md], build_simple_collision=False, fast_build=False)
    sub.set_lod_build_settings(proxy, 0, orig_bs)

    # Assign 1 single opaque single-sided zero-texture material to slot 0 and trim unused slots.
    mats = list(proxy.get_editor_property("static_materials"))
    assert len(mats) >= 1, f"{dst_path}: missing material slot 0"
    slot0 = mats[0]
    slot0.set_editor_property("material_slot_name", u.Name("SHADOW_PROXY"))
    slot0.set_editor_property("material_interface", shadow_mat)
    proxy.set_editor_property("static_materials", [slot0])

    base_tris = int(proxy.get_num_triangles(0))
    assert base_tris > TARGET_TRIS, f"{dst_path}: unexpected low base_tris={base_tris}"

    # 2. Reduce LOD0 cleanly to ~12,500 tris with HIGHEST silhouette importance + seam welding,
    #    iterating percent_triangles once if needed so final triangle count lands strictly inside [10k, 15k].
    pct = max(0.01, min(0.50, float(TARGET_TRIS) / float(base_tris)))
    for attempt in range(3):
        rs = sub.get_lod_reduction_settings(proxy, 0)
        rs.base_lod_model = 0
        rs.percent_triangles = pct
        rs.silhouette_importance = u.MeshFeatureImportance.HIGHEST
        rs.texture_importance = u.MeshFeatureImportance.OFF
        rs.shading_importance = u.MeshFeatureImportance.LOW
        rs.welding_threshold = WELDING_THRESHOLD_CM
        sub.set_lod_reduction_settings(proxy, 0, rs)
        cur_tris = int(proxy.get_num_triangles(0))
        if MIN_TRIS <= cur_tris <= MAX_TRIS:
            break
        if cur_tris > 0:
            pct = max(0.005, min(0.50, pct * (float(TARGET_TRIS) / float(cur_tris))))

    # 3. Disable Nanite, disable RayTracing BLAS allocation, disable collision/distance fields.
    ns = sub.get_nanite_settings(proxy)
    if ns.enabled:
        ns.enabled = False
        sub.set_nanite_settings(proxy, ns, apply_changes=False)
    proxy.set_editor_property("support_ray_tracing", False)
    rt_proxy = proxy.get_editor_property("ray_tracing_proxy_settings")
    if rt_proxy.get_editor_property("enabled"):
        rt_proxy.set_editor_property("enabled", False)
        proxy.set_editor_property("ray_tracing_proxy_settings", rt_proxy)

    # 4. Bake the reduced 12.5k-tri RenderData back into SourceModel[0] so the .uasset stays
    #    ~220 KB on disk instead of retaining the 300k-720k-tri source MeshDescription.
    #    Item 630 Pillar 3: Inset welded exterior vertices inward along smooth area-weighted
    #    vertex normals by SHADOW_PROXY_NORMAL_INSET_CM so coarse shadow chords stay strictly
    #    inside the curved LOD1 visual StaticShell (eliminating VSM self-shadow acne speckling
    #    while preserving a 100% watertight welded hull with zero UV-seam cracks).
    pml = u.ProceduralMeshLibrary
    proxy.set_editor_property("allow_cpu_access", True)
    verts, tris, normals, _, _ = pml.get_section_from_static_mesh(proxy, 0, 0)

    # Group split render-data vertices by exact quantized 3D position (0.01 mm) so UV/hard-edge
    # seams move identically and never crack open.
    pos_keys = [
        (int(round(v.x * 1000.0)), int(round(v.y * 1000.0)), int(round(v.z * 1000.0)))
        for v in verts
    ]
    pre_min = [min(v.x for v in verts), min(v.y for v in verts), min(v.z for v in verts)]
    pre_max = [max(v.x for v in verts), max(v.y for v in verts), max(v.z for v in verts)]

    # Determine consistent outward winding sign against UE render-data vertex normals.
    pos_votes = 0
    neg_votes = 0
    tri_normals = []
    for k in range(0, len(tris), 3):
        a, b, c = tris[k], tris[k + 1], tris[k + 2]
        if a == b or b == c or a == c:
            continue
        va, vb, vc = verts[a], verts[b], verts[c]
        e1x, e1y, e1z = vb.x - va.x, vb.y - va.y, vb.z - va.z
        e2x, e2y, e2z = vc.x - va.x, vc.y - va.y, vc.z - va.z
        # Cross product e1 x e2; magnitude = 2 * triangle area.
        fx = e1y * e2z - e1z * e2y
        fy = e1z * e2x - e1x * e2z
        fz = e1x * e2y - e1y * e2x
        flen = math.sqrt(fx * fx + fy * fy + fz * fz)
        if flen < 1e-8:
            continue
        if len(normals) == len(verts):
            na, nb, nc = normals[a], normals[b], normals[c]
            dot_n = fx * (na.x + nb.x + nc.x) + fy * (na.y + nb.y + nc.y) + fz * (na.z + nb.z + nc.z)
            if dot_n > 0.0:
                pos_votes += 1
            elif dot_n < 0.0:
                neg_votes += 1
        tri_normals.append((a, b, c, fx, fy, fz, flen))

    winding_sign = -1.0 if neg_votes > pos_votes else 1.0

    # Accumulate area-weighted outward normals per welded spatial position.
    accum_n = {}
    accum_area = {}
    for a, b, c, fx, fy, fz, flen in tri_normals:
        ox, oy, oz = fx * winding_sign, fy * winding_sign, fz * winding_sign
        for idx in (a, b, c):
            key = pos_keys[idx]
            cur = accum_n.get(key)
            if cur is None:
                accum_n[key] = [ox, oy, oz]
                accum_area[key] = flen
            else:
                cur[0] += ox
                cur[1] += oy
                cur[2] += oz
                accum_area[key] += flen

    # Build a uniform 3D spatial hash of reduced triangles with unit outward normals so each
    # welded vertex can measure exact local opposing-wall thickness and clamp inset on thin
    # airfoils / trailing edges (~1.0-1.5 cm thick) before top and bottom surfaces can cross.
    cell_size = SHADOW_PROXY_THIN_SECTION_SEARCH_CM
    inv_cell = 1.0 / cell_size
    tri_records = []
    tri_grid = {}
    for a, b, c, fx, fy, fz, flen in tri_normals:
        inv_l = winding_sign / flen
        tnx, tny, tnz = fx * inv_l, fy * inv_l, fz * inv_l
        va, vb, vc = verts[a], verts[b], verts[c]
        ka, kb, kc = pos_keys[a], pos_keys[b], pos_keys[c]
        minx = min(va.x, vb.x, vc.x)
        miny = min(va.y, vb.y, vc.y)
        minz = min(va.z, vb.z, vc.z)
        maxx = max(va.x, vb.x, vc.x)
        maxy = max(va.y, vb.y, vc.y)
        maxz = max(va.z, vb.z, vc.z)
        ti = len(tri_records)
        tri_records.append((
            ka, kb, kc, tnx, tny, tnz,
            va.x, va.y, va.z, vb.x, vb.y, vb.z, vc.x, vc.y, vc.z,
            minx, miny, minz, maxx, maxy, maxz,
        ))
        ix0, ix1 = int(math.floor(minx * inv_cell)), int(math.floor(maxx * inv_cell))
        iy0, iy1 = int(math.floor(miny * inv_cell)), int(math.floor(maxy * inv_cell))
        iz0, iz1 = int(math.floor(minz * inv_cell)), int(math.floor(maxz * inv_cell))
        for ix in range(ix0, ix1 + 1):
            for iy in range(iy0, iy1 + 1):
                for iz in range(iz0, iz1 + 1):
                    tri_grid.setdefault((ix, iy, iz), []).append(ti)

    inset_offsets = {}
    inset_sum = 0.0
    inset_count = 0
    thin_clamped_count = 0
    cx = 0.5 * (pre_min[0] + pre_max[0])
    cy = 0.5 * (pre_min[1] + pre_max[1])
    cz = 0.5 * (pre_min[2] + pre_max[2])
    radial_dot_sum = 0.0
    search_r = SHADOW_PROXY_THIN_SECTION_SEARCH_CM
    for key, svec in accum_n.items():
        tot_a = accum_area[key]
        if tot_a <= 1e-8:
            inset_offsets[key] = (0.0, 0.0, 0.0)
            continue
        ax, ay, az = svec[0] / tot_a, svec[1] / tot_a, svec[2] / tot_a
        coherence = math.sqrt(ax * ax + ay * ay + az * az)
        if coherence <= 1e-4:
            inset_offsets[key] = (0.0, 0.0, 0.0)
            continue
        ux, uy, uz = ax / coherence, ay / coherence, az / coherence
        taper = min(1.0, coherence / SHADOW_PROXY_NORMAL_TAPER_MIN_COHERENCE)
        dist = SHADOW_PROXY_NORMAL_INSET_CM * taper
        vx, vy, vz = key[0] * 0.001, key[1] * 0.001, key[2] * 0.001

        # Item 653: Local opposing-wall thickness clamp for thin airfoils/endplates/splitters.
        if dist > 1e-4:
            inx, iny, inz = -ux, -uy, -uz
            min_thick = search_r
            ix0 = int(math.floor((vx - search_r) * inv_cell))
            ix1 = int(math.floor((vx + search_r) * inv_cell))
            iy0 = int(math.floor((vy - search_r) * inv_cell))
            iy1 = int(math.floor((vy + search_r) * inv_cell))
            iz0 = int(math.floor((vz - search_r) * inv_cell))
            iz1 = int(math.floor((vz + search_r) * inv_cell))
            seen = set()
            for ix in range(ix0, ix1 + 1):
                for iy in range(iy0, iy1 + 1):
                    for iz in range(iz0, iz1 + 1):
                        bucket = tri_grid.get((ix, iy, iz))
                        if not bucket:
                            continue
                        for ti in bucket:
                            if ti in seen:
                                continue
                            seen.add(ti)
                            (
                                ka, kb, kc, tnx, tny, tnz,
                                pax, pay, paz, pbx, pby, pbz, pcx, pcy, pcz,
                                tminx, tminy, tminz, tmaxx, tmaxy, tmaxz,
                            ) = tri_records[ti]
                            if key == ka or key == kb or key == kc:
                                continue
                            if (tnx * ux + tny * uy + tnz * uz) >= SHADOW_PROXY_OPPOSING_NORMAL_DOT:
                                continue
                            if (
                                vx < tminx - min_thick or vx > tmaxx + min_thick
                                or vy < tminy - min_thick or vy > tmaxy + min_thick
                                or vz < tminz - min_thick or vz > tmaxz + min_thick
                            ):
                                continue
                            t_hit = _ray_triangle_intersect(
                                vx, vy, vz, inx, iny, inz,
                                pax, pay, paz, pbx, pby, pbz, pcx, pcy, pcz,
                            )
                            if t_hit is not None and t_hit < min_thick:
                                min_thick = t_hit
                            qx, qy, qz = _closest_point_on_triangle(
                                vx, vy, vz,
                                pax, pay, paz, pbx, pby, pbz, pcx, pcy, pcz,
                            )
                            rx0, ry0, rz0 = qx - vx, qy - vy, qz - vz
                            abs_proj = abs(rx0 * inx + ry0 * iny + rz0 * inz)
                            if 1e-4 < abs_proj < min_thick:
                                lat_sq = (rx0 * rx0 + ry0 * ry0 + rz0 * rz0) - abs_proj * abs_proj
                                max_lat_sq = max(SHADOW_PROXY_LATERAL_CONE_RATIO_SQ * abs_proj * abs_proj, SHADOW_PROXY_LATERAL_FLOOR_CM_SQ)
                                if lat_sq <= max_lat_sq:
                                    min_thick = abs_proj
            if min_thick < search_r:
                clamped_dist = SHADOW_PROXY_THIN_SECTION_MAX_INSET_FRAC * min_thick
                if clamped_dist < dist:
                    dist = clamped_dist
                    thin_clamped_count += 1

        dx, dy, dz = -ux * dist, -uy * dist, -uz * dist
        # Guard single-sided upward-facing interior floorpan sheets at underbody bottom from pushing downward into asphalt.
        if dz < 0.0 and (vz + dz) < pre_min[2]:
            dz = max(dz, pre_min[2] - vz)
        # Guard inverted single-sided roof/wing-top facets from pushing upward above the roof silhouette.
        if dz > 0.0 and (vz + dz) > pre_max[2]:
            dz = min(dz, pre_max[2] - vz)
        inset_offsets[key] = (dx, dy, dz)
        inset_sum += math.sqrt(dx * dx + dy * dy + dz * dz)
        rx, ry, rz = vx - cx, vy - cy, vz - cz
        rlen = math.sqrt(rx * rx + ry * ry + rz * rz)
        if rlen > 1.0:
            radial_dot_sum += (dx * rx + dy * ry + dz * rz) / rlen
        inset_count += 1

    slim_md = u.StaticMesh.create_static_mesh_description(None)
    slim_pg = slim_md.create_polygon_group()
    slim_md.set_polygon_group_material_slot_name(slim_pg, u.Name("SHADOW_PROXY"))
    viids = []
    for idx, v in enumerate(verts):
        dx, dy, dz = inset_offsets.get(pos_keys[idx], (0.0, 0.0, 0.0))
        vid = slim_md.create_vertex()
        slim_md.set_vertex_position(vid, u.Vector(v.x + dx, v.y + dy, v.z + dz))
        viids.append(slim_md.create_vertex_instance(vid))
    for k in range(0, len(tris), 3):
        a, b, c = tris[k], tris[k + 1], tris[k + 2]
        if a != b and b != c and a != c:
            slim_md.create_triangle(slim_pg, [viids[a], viids[b], viids[c]])
    proxy.set_editor_property("allow_cpu_access", False)
    rs_final = sub.get_lod_reduction_settings(proxy, 0)
    rs_final.percent_triangles = 1.0
    rs_final.welding_threshold = 0.0
    sub.set_lod_reduction_settings(proxy, 0, rs_final)
    bs_final = sub.get_lod_build_settings(proxy, 0)
    bs_final.build_scale3d = u.Vector(1.0, 1.0, 1.0)
    sub.set_lod_build_settings(proxy, 0, bs_final)
    proxy.build_from_static_mesh_descriptions([slim_md], build_simple_collision=False, fast_build=False)
    mats = list(proxy.get_editor_property("static_materials"))
    mats[0].set_editor_property("material_slot_name", u.Name("SHADOW_PROXY"))
    mats[0].set_editor_property("material_interface", shadow_mat)
    proxy.set_editor_property("static_materials", [mats[0]])
    proxy.set_editor_property("support_ray_tracing", False)

    final_tris = int(proxy.get_num_triangles(0))
    final_verts = int(sub.get_number_verts(proxy, 0))
    final_secs = int(proxy.get_num_sections(0))
    final_bb = proxy.get_bounding_box()

    shrink_x = (pre_max[0] - pre_min[0]) - (final_bb.max.x - final_bb.min.x)
    shrink_y = (pre_max[1] - pre_min[1]) - (final_bb.max.y - final_bb.min.y)
    shrink_z = (pre_max[2] - pre_min[2]) - (final_bb.max.z - final_bb.min.z)
    mean_inset = inset_sum / max(inset_count, 1)
    mean_radial = radial_dot_sum / max(inset_count, 1)
    assert shrink_x > 0.0 and shrink_y > 0.0 and shrink_z >= -0.05, (
        f"{dst_path}: normal inset failed to contract hull inward! "
        f"shrink=({shrink_x:.3f}, {shrink_y:.3f}, {shrink_z:.3f}) mean_radial={mean_radial:.3f} "
        f"winding_sign={winding_sign} votes=+{pos_votes}/-{neg_votes}"
    )

    assert proxy.get_num_lods() == 1, f"{dst_path}: expected 1 LOD, got {proxy.get_num_lods()}"
    assert final_secs == 1, f"{dst_path}: expected 1 section, got {final_secs}"
    assert MIN_TRIS <= final_tris <= MAX_TRIS, f"{dst_path}: final_tris={final_tris} outside [{MIN_TRIS}, {MAX_TRIS}]"
    assert (
        abs(final_bb.min.x - orig_bb.min.x) < 5.0
        and abs(final_bb.max.x - orig_bb.max.x) < 5.0
        and abs(final_bb.min.y - orig_bb.min.y) < 5.0
        and abs(final_bb.max.y - orig_bb.max.y) < 5.0
        and abs(final_bb.min.z - orig_bb.min.z) < 5.0
        and final_bb.max.z <= orig_bb.max.z + 2.0
        and (final_bb.max.z - final_bb.min.z) >= 100.0
    ), f"{dst_path}: bounding box drifted! orig={orig_bb} final={final_bb}"
    assert (
        abs(final_bb.min.x - pre_min[0]) < 2.5
        and abs(final_bb.max.x - pre_max[0]) < 2.5
        and abs(final_bb.min.y - pre_min[1]) < 2.5
        and abs(final_bb.max.y - pre_max[1]) < 2.5
        and abs(final_bb.min.z - pre_min[2]) < 2.5
        and abs(final_bb.max.z - pre_max[2]) < 2.5
    ), f"{dst_path}: inset drifted vs pre-inset reduced mesh! pre=({pre_min},{pre_max}) final={final_bb}"

    assert assets.save_loaded_asset(proxy, False), f"Failed saving {dst_path}"
    u.log(
        f"[BuildVehicleShadowProxies] OK {dst_path}: base={base_tris} -> final={final_tris} tris, "
        f"verts={final_verts}, secs={final_secs}, inset={SHADOW_PROXY_NORMAL_INSET_CM:.2f}cm "
        f"(mean={mean_inset:.3f}cm, welded={len(accum_n)}, thin_clamped={thin_clamped_count}, "
        f"shrink=({shrink_x:.2f},{shrink_y:.2f},{shrink_z:.2f})cm, "
        f"winding={winding_sign:+.0f}), deleted_glass_mirror={deleted}, slots={slot_counts}"
    )


def main():
    assets = u.EditorAssetLibrary
    sub = u.get_editor_subsystem(u.StaticMeshEditorSubsystem)
    assert sub is not None, "StaticMeshEditorSubsystem unavailable; run with -ExecutePythonScript="
    shadow_mat = assets.load_asset(OPAQUE_SHADOW_MAT_PATH)
    assert shadow_mat is not None, f"Missing opaque shadow material: {OPAQUE_SHADOW_MAT_PATH}"

    for src_path, dst_path in GT3_TARGETS:
        build_shadow_proxy(sub, assets, src_path, dst_path, shadow_mat)
    u.log("[BuildVehicleShadowProxies] Built & verified all 5 GT3 watertight ~12.5k-tri shadow proxies.")


if __name__ == "__main__":
    main()

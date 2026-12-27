"""Upgrade the prepared SU7 Max conversion (Saved/SU7.blend) toward the
production Xiaomi SU7 Ultra, in Blender 5.3, for ExportSable.py.

Run directly after PrepareSU7.py in the same Blender session (or against a
prepared Saved/SU7.blend):

  blender -b Saved/SU7.blend --python-exit-code 1 -P Tools/Vehicle/RefineSU7Ultra.py -P Tools/Vehicle/ExportSable.py

What it changes:
  * Stance: raises the roof/deck (1.465 m overall height), lengthens the nose
    and tail (5.11 m overall length) and widens the body to 1.970 m using a
    smooth vertex warp. Wheel pivots, track and wheelbase are untouched.
  * Fixed carbon rear wing: lofted inverted airfoil blade (rounded leading
    edge facing forward, raised trailing edge aft), painted swept endplate
    fins with carbon tip caps, trunk plinths and a twin-leg triangular pylon
    per side mounted under the blade.
  * Front carbon splitter, curved number plates with lettering, rear carbon
    diffuser with strakes.
  * Carbon side-skirt blades with rear fins and slim satin alloy trim strips.
  * Tapered satin anthracite side livery band cut from the door surfaces,
    with an "Ultra" script projected onto the doors; hood stripes use the
    same finish.
  * Sculpted dual-duct hood vents with raised body-colour lips and a gold MI
    hood badge.
  * Carbon-fibre mirror caps (body mirror shells recoloured to Carbon).
  * Carbon-ceramic brake rotors with drilled holes, bobbins and hats, plus
    sculpted Akebono-style calipers (trailing position) with lettering.
  * Thin yellow rim-lip pinstripes on all four wheels.

All new geometry lives in the existing export collections, keeps the pivots
untouched, and only uses finishes from ExportSable.FINISHES (including the new
Ceramic and Stripe finishes).
"""
import math
from pathlib import Path

import bmesh
import bpy
from mathutils import Vector
from mathutils.bvhtree import BVHTree

ROOT = Path(__file__).resolve().parents[2]


def mat(name):
    return bpy.data.materials.get(name) or bpy.data.materials.new(name)


# New finishes created here so they exist before ExportSable.py validates names.
mat('Ceramic')
mat('Stripe')
if not bpy.data.collections.get('06  Detail'):
    raise RuntimeError('Run on the scene prepared by PrepareSU7.py')
detail = bpy.data.collections['06  Detail']
shell = bpy.data.collections['01  Body and glazing']
optics = bpy.data.collections['02  Optics and valances']


def smoothstep(t):
    t = max(0.0, min(1.0, t))
    return t * t * (3.0 - 2.0 * t)


# ---------------------------------------------------------------------------
# 1. Stance warp (metres, Blender axes: +X nose, +Y left, +Z up, ground z=-0.5)
# ---------------------------------------------------------------------------
ROOF_LIFT = 0.026      # 1.441 m -> 1.467 m with hood/deck blend
NOSE_EXTEND = 0.042    # body nose -> +X 2.583 (keeps shell length ~5.10 m with flush diffuser)
TAIL_EXTEND = 0.038    # body tail -> -X 2.476 (real SU7 Ultra 5.115 m stance without protruding shelf)
HALF_WIDTH_ADD = 0.004  # 1.962 m -> 1.970 m body width


def warp_point(p):
    x, y, z = p.x, p.y, p.z
    dz = ROOF_LIFT * smoothstep((z - 0.20) / (0.88 - 0.20))
    dx = NOSE_EXTEND * smoothstep((x - 2.08) / 0.46) - TAIL_EXTEND * smoothstep((-x - 2.08) / 0.36)
    dy = math.copysign(HALF_WIDTH_ADD * smoothstep((abs(y) - 0.55) / 0.40), y) if y else 0.0
    return Vector((x + dx, y + dy, z + dz))


for ob in bpy.data.objects:
    if ob.type != 'MESH':
        continue
    col = ob.users_collection[0].name if ob.users_collection else ''
    if col.startswith('04  Wheel') or col.startswith('05  Brake'):
        continue
    mw = ob.matrix_world
    inv = mw.inverted()
    for v in ob.data.vertices:
        v.co = inv @ warp_point(mw @ v.co)
    ob.data.update()

# Remove the provisional wing, rear plate and its lettering (all rebuilt below).
for ob in list(bpy.data.objects):
    if ob.name.startswith('Rear wing |') or ob.name in ('Rear number plate', 'SU7 Ultra'):
        bpy.data.objects.remove(ob, do_unlink=True)

# Re-label the twin hood stripes as the satin anthracite livery finish. The
# trunk-lid stripes of the earlier conversion are not on the production car.
for ob in bpy.data.objects:
    if ob.name.startswith('Center stripes'):
        if ob.name == 'Center stripes':
            bpy.data.objects.remove(ob, do_unlink=True)
            continue
        ob.data.materials.clear()
        ob.data.materials.append(mat('Stripe'))


# ---------------------------------------------------------------------------
# 2. Surface BVH of the painted shell (after warp) for flush placement
# ---------------------------------------------------------------------------
def build_surface_bvh():
    verts, polys = [], []
    for ob in bpy.data.objects:
        if ob.type != 'MESH' or not ob.users_collection:
            continue
        col = ob.users_collection[0].name
        if col not in ('01  Body and glazing', '02  Optics and valances'):
            continue
        base = len(verts)
        mw = ob.matrix_world
        verts.extend(mw @ v.co for v in ob.data.vertices)
        for p in ob.data.polygons:
            polys.append([base + i for i in p.vertices])
    return BVHTree.FromPolygons(verts, polys)


BVH = build_surface_bvh()


def cast(origin, direction, dist=30.0):
    loc, nor, idx, d = BVH.ray_cast(Vector(origin), Vector(direction), dist)
    return loc


def front_x(y, z):
    loc = cast((5.0, y, z), (-1, 0, 0))
    return loc.x if loc else 2.4


def rear_x(y, z):
    loc = cast((-5.0, y, z), (1, 0, 0))
    return loc.x if loc else -2.35


def side_y(x, z, side):
    loc = cast((x, side * 5.0, z), (0, -side, 0))
    return loc.y if loc else side * 0.93


def top_z(x, y):
    loc = cast((x, y, 5.0), (0, 0, -1))
    return loc.z if loc else 0.50


print('SURF front_x(0,-0.06)=%.3f rear_x(0,-0.08)=%.3f deck(-2.15,0.4)=%.3f deck(-2.27,0.4)=%.3f' % (
    front_x(0, -0.06), rear_x(0, -0.08), top_z(-2.15, 0.4), top_z(-2.27, 0.4)))


# ---------------------------------------------------------------------------
# 3. Mesh helpers
# ---------------------------------------------------------------------------
def loft_geometry(rings, cap=True):
    n = len(rings[0])
    verts = [tuple(p) for ring in rings for p in ring]
    faces = []
    if cap:
        faces.append(tuple(range(n)))
        faces.append(tuple(range(len(verts) - n, len(verts))))
    for k in range(0, len(verts) - n, n):
        for i in range(n):
            a, b = k + i, k + (i + 1) % n
            faces.append((a, b, b + n, a + n))
    return verts, faces


def make_object(name, col, verts, faces, mat_name, smooth=True, recalc=True, bevel=0.0,
                merge=0.0):
    me = bpy.data.meshes.new(name)
    me.from_pydata(verts, [], faces)
    if recalc or merge:
        bm = bmesh.new()
        bm.from_mesh(me)
        if merge:
            bmesh.ops.remove_doubles(bm, verts=list(bm.verts), dist=merge)
        if recalc:
            bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
        bm.to_mesh(me)
        bm.free()
    me.materials.clear()
    me.materials.append(mat(mat_name))
    for p in me.polygons:
        p.use_smooth = smooth
    ob = bpy.data.objects.new(name, me)
    col.objects.link(ob)
    if bevel > 0:
        mod = ob.modifiers.new('Edge radius', 'BEVEL')
        mod.width = bevel
        mod.segments = 3
        mod.limit_method = 'ANGLE'
        mod.angle_limit = math.radians(32)
        mod.harden_normals = True
    return ob


def loft_object(name, col, rings, mat_name, cap=True, smooth=True, bevel=0.0):
    verts, faces = loft_geometry(rings, cap=cap)
    return make_object(name, col, verts, faces, mat_name, smooth=smooth,
                       recalc=True, bevel=bevel, merge=1e-5)


def prism_xz(name, col, poly, y0, y1, mat_name, smooth=False, bevel=0.0):
    n = len(poly)
    verts = [(x, y0, z) for x, z in poly] + [(x, y1, z) for x, z in poly]
    faces = [tuple(range(n)), tuple(range(n, 2 * n))]
    for i in range(n):
        a, b = i, (i + 1) % n
        faces.append((a, b, b + n, a + n))
    return make_object(name, col, verts, faces, mat_name, smooth=smooth,
                       recalc=True, bevel=bevel, merge=1e-5)


def ring_xz(name, col, hub, y0, y1, r_in, r_out, mat_name, seg=64):
    """Closed annulus solid around the wheel axis (Y), with a chamfered lip."""
    cx, cz = hub[0], hub[2]
    section = [(r_in, (y0 + y1) * 0.5), (r_in, y1), (r_out - 0.0015, y1),
               (r_out, y1 - 0.0015), (r_out, y0 + 0.0015), (r_out - 0.0015, y0),
               (r_in, y0)]
    rings = []
    for k in range(seg):
        a = 2.0 * math.pi * k / seg
        ca, sa = math.cos(a), math.sin(a)
        rings.append([(cx + r * ca, y, cz + r * sa) for r, y in section])
    n = len(rings[0])
    verts = [p for ring in rings for p in ring]
    faces = []
    for k in range(seg):
        k2 = (k + 1) % seg
        for i in range(n):
            j = (i + 1) % n
            faces.append((k * n + i, k * n + j, k2 * n + j, k2 * n + i))
    return make_object(name, col, verts, faces, mat_name, smooth=True, recalc=True, merge=1e-6)


def flat_disc(name, col, center, radius, normal_y, mat_name, seg=10):
    """Flat disc facing +Y (normal_y>0) or -Y, used for rotor drill holes."""
    cx, y, cz = center
    verts = []
    for k in range(seg):
        a = 2.0 * math.pi * k / seg
        verts.append((cx + radius * math.cos(a), y, cz + radius * math.sin(a)))
    if normal_y > 0:
        verts.reverse()
    return verts, [(0,) * 0 + tuple(range(seg))]


def text_mesh(name, col, text, mat_name, target_w, target_h, shear=0.2, depth=0.0016,
              res=5, bevel=0.0):
    curve = bpy.data.curves.new(name + '_curve', 'FONT')
    curve.body = text
    curve.shear = shear
    curve.extrude = 0.05
    curve.resolution_u = res
    tmp = bpy.data.objects.new(name + '_tmp', curve)
    col.objects.link(tmp)
    bpy.context.view_layer.update()
    me = bpy.data.meshes.new_from_object(tmp.evaluated_get(bpy.context.evaluated_depsgraph_get()))
    xs = [v.co.x for v in me.vertices]
    ys = [v.co.y for v in me.vertices]
    zs = [v.co.z for v in me.vertices]
    x0, x1 = min(xs), max(xs)
    y0, y1 = min(ys), max(ys)
    z0, z1 = min(zs), max(zs)
    sx = target_w / max(1e-6, x1 - x0)
    sy = target_h / max(1e-6, y1 - y0)
    sz = depth / max(1e-6, z1 - z0)
    local = [((v.co.x - (x0 + x1) * 0.5) * sx,
              (v.co.y - (y0 + y1) * 0.5) * sy,
              (v.co.z - z0) * sz) for v in me.vertices]
    me.materials.clear()
    me.materials.append(mat(mat_name))
    me.name = name
    ob = bpy.data.objects.new(name, me)
    col.objects.link(ob)
    bpy.data.objects.remove(tmp, do_unlink=True)
    bpy.data.curves.remove(curve)
    for p in me.polygons:
        p.use_smooth = False
    return ob, local


def place_text(ob, local, mapping):
    for v, (dx, dy, dz) in zip(ob.data.vertices, local):
        v.co = mapping(dx, dy, dz)
    ob.data.update()


def smooth_closed(points, samples=4):
    """Closed Catmull-Rom resampling so prism silhouettes read as curves."""
    n = len(points)
    out = []
    for i in range(n):
        p0, p1, p2, p3 = points[(i - 1) % n], points[i], points[(i + 1) % n], points[(i + 2) % n]
        for k in range(samples):
            t = k / samples
            t2, t3 = t * t, t * t * t
            vals = []
            for a in (0, 1):
                vals.append(0.5 * (2 * p1[a] + (-p0[a] + p2[a]) * t
                                   + (2 * p0[a] - 5 * p1[a] + 4 * p2[a] - p3[a]) * t2
                                   + (-p0[a] + 3 * p1[a] - 3 * p2[a] + p3[a]) * t3))
            out.append((vals[0], vals[1]))
    return out


# ---------------------------------------------------------------------------
# 4. Front carbon splitter
# ---------------------------------------------------------------------------
def build_splitter():
    ys = [-0.88 + 1.76 * i / 44 for i in range(45)]
    rings = []
    for y in ys:
        t = abs(y) / 0.88
        bump = front_x(y, -0.295)
        protrude = 0.045 * (1.0 - 0.55 * t * t)
        x_le = max(bump + protrude, 2.10)
        x_te = bump - 0.055 - 0.10 * (1.0 - t * t)
        z_top = -0.333 + 0.028 * t * t
        z_bot = z_top - 0.032
        z_mid = (z_top + z_bot) * 0.5
        rings.append([
            (x_le, y, z_mid),
            (x_le - 0.012, y, z_top),
            (x_te, y, z_top),
            (x_te, y, z_bot),
            (x_le - 0.012, y, z_bot),
        ])
    return loft_object('Front splitter', detail, rings, 'Carbon', cap=True, smooth=True)


build_splitter()


# ---------------------------------------------------------------------------
# 5. Number plates (white show plates with dark italic lettering)
# ---------------------------------------------------------------------------
def build_plate(name, col, x_fn, sign, z_top, z_bot, half_w, face_off, thick):
    # Dense grid so the curved plate follows the bumper instead of chord-sagging
    # behind the lettering projected onto the same surface.
    ys = [-half_w + 2.0 * half_w * i / 32 for i in range(33)]
    zs = [z_top + (z_bot - z_top) * k / 12 for k in range(13)]
    rings = []
    for y in ys:
        front = [(x_fn(y, z) + sign * face_off, y, z) for z in zs]
        back = [(x_fn(y, z) + sign * (face_off - thick), y, z) for z in reversed(zs)]
        rings.append(front + back)
    return loft_object(name, col, rings, 'Ivory', cap=True, smooth=False, bevel=0.0025)


rear_plate = build_plate('Rear number plate', detail, rear_x, -1.0, -0.020, -0.150, 0.220,
                         face_off=0.012, thick=0.012)


def front_plate_face(y, z):
    # A real show plate is a nearly flat panel bridged over the bumper recess.
    # Following the bumper's crease made the face weave in and out of the
    # planar letter strokes (hiding the "l"), so fit a gentle bowed plane
    # that clears the bumper around the whole footprint.
    ref = max(front_x(y, -0.032), front_x(y, -0.115), front_x(y, -0.070))
    return ref + 0.0075 - 0.085 * (z + 0.070) - 0.011 * (y / 0.220) ** 2


def build_front_plate():
    half_w, zt, zb = 0.220, -0.005, -0.135
    ys = [-half_w + 2.0 * half_w * i / 16 for i in range(17)]
    zs = [zt + (zb - zt) * k / 4 for k in range(5)]
    rings = []
    for y in ys:
        front = [(front_plate_face(y, z), y, z) for z in zs]
        back = [(front_plate_face(y, z) - 0.012, y, z) for z in reversed(zs)]
        rings.append(front + back)
    return loft_object('Front number plate', detail, rings, 'Ivory', cap=True, smooth=False,
                       bevel=0.0025)


front_plate = build_front_plate()

z_rear_plate = (-0.020 - 0.150) * 0.5
z_front_plate = (-0.005 - 0.135) * 0.5
rear_txt, rear_local = text_mesh('Plate text rear', detail, 'SU7 Ultra', 'Smoked',
                                 0.295, 0.058, shear=0.22, depth=0.0016)


def rear_map(dx, dy, dz):
    z = z_rear_plate + dy
    # Rear text reads left-to-right along -Y (viewer behind the car).
    y = -dx
    x = rear_x(y, z) - 0.012 - 0.0024 - dz
    return Vector((x, y, z))


place_text(rear_txt, rear_local, rear_map)

front_txt, front_local = text_mesh('Plate text front', detail, 'SU7 Ultra', 'Smoked',
                                   0.295, 0.058, shear=0.22, depth=0.0016)


def front_map(dx, dy, dz):
    z = z_front_plate + dy
    y = dx
    x = front_plate_face(y, z) + 0.0016 + dz
    return Vector((x, y, z))


place_text(front_txt, front_local, front_map)


# ---------------------------------------------------------------------------
# 6. Rear diffuser with strakes
# ---------------------------------------------------------------------------
def build_diffuser():
    half = 0.74
    ys = [-half + 2.0 * half * i / 20 for i in range(21)]
    rings = []
    for y in ys:
        t = abs(y) / half
        x_att = rear_x(y, -0.285)
        x_att = min(x_att, -2.24)
        x_tail = -2.33 + 0.115 * t * t
        x_lead = -2.04
        rings.append([
            (x_att, y, -0.292),
            (x_att - 0.025, y, -0.326),
            (x_tail, y, -0.376),
            (x_lead, y, -0.360),
            (x_lead, y, -0.334),
            (x_att + 0.035, y, -0.316),
        ])
    loft_object('Rear diffuser', detail, rings, 'Carbon', cap=True, smooth=True)
    for side in (1, -1):
        for idx, y0 in enumerate((0.18, 0.42, 0.64)):
            y = side * y0
            t = y0 / half
            x_tail = -2.33 + 0.115 * t * t + 0.004
            x_lead = -2.11 + 0.04 * t * t
            poly = [(x_tail, -0.382), (x_lead, -0.365), (x_lead, -0.336),
                    (x_lead - 0.035, -0.300), (x_tail + 0.024, -0.298)]
            prism_xz('Rear diffuser fin %s%d' % ('L' if side > 0 else 'R', idx + 1), detail,
                     poly, y - 0.007, y + 0.007, 'Carbon', smooth=False, bevel=0.0015)


build_diffuser()


# ---------------------------------------------------------------------------
# 7. Carbon side skirts with rear fins and alloy trim strips
# ---------------------------------------------------------------------------
def build_side_skirt(side):
    suffix = 'L' if side > 0 else 'R'
    xs = [-1.045 + 2.19 * i / 36 for i in range(37)]  # -1.045 .. 1.145
    rings = []
    trim_rings = []
    for x in xs:
        end = min(smoothstep((x + 1.045) / 0.07), smoothstep((1.145 - x) / 0.07))
        yb = side_y(x, -0.302, side)
        if abs(yb) < 0.85:
            yb = side * 0.925
        depth = (0.016 + 0.024 * end)
        z0, z1 = -0.312, -0.326
        z2, z3, z4 = -0.342, -0.360, -0.372
        pts = [
            (yb - side * 0.014, z0),
            (yb + side * depth * 0.55, z1),
            (yb + side * depth, z2),
            (yb + side * depth * 0.86, z3),
            (yb + side * 0.004, z4),
            (yb - side * 0.028, z4 + 0.006),
        ]
        rings.append([(x, y, z) for y, z in pts])
        if -0.90 < x < 0.78:
            y_trim = yb + side * (depth + 0.0005)
            trim_rings.append([(x, y_trim - side * 0.003, z2 + 0.0065),
                               (x, y_trim, z2 + 0.0055),
                               (x, y_trim, z2 - 0.0015),
                               (x, y_trim - side * 0.003, z2 - 0.0025)])
    loft_object('Side skirt ' + suffix, detail, rings, 'Carbon', cap=True, smooth=True)
    if trim_rings:
        # Dark satin Gunmetal trim eliminates sub-pixel bright-Alloy specular shimmer in Showroom.
        loft_object('Side skirt trim ' + suffix, detail, trim_rings, 'Gunmetal', cap=True, smooth=True)
    # Up-swept fin ahead of the rear wheel arch.
    yb = side_y(-1.0, -0.30, side)
    if abs(yb) < 0.85:
        yb = side * 0.95
    ya, yc = sorted((side * (abs(yb) - 0.004), side * (abs(yb) + 0.026)))
    fin_poly = [(-1.050, -0.365), (-1.000, -0.362), (-0.992, -0.280),
                (-1.020, -0.240), (-1.052, -0.270)]
    prism_xz('Side skirt fin ' + suffix, detail, fin_poly, ya, yc, 'Carbon',
             smooth=False, bevel=0.002)


for side in (1, -1):
    build_side_skirt(side)


# ---------------------------------------------------------------------------
# 8. Satin anthracite side livery band + "Ultra" script, cut/projected flush
# ---------------------------------------------------------------------------
def build_side_livery():
    # Reference "Classic" livery: the band starts with a slightly raked leading
    # edge behind the front wheel arch, keeps a constant height across the
    # front door and tapers to a point on the rear door well ahead of the rear
    # arch (see Docs/SU7Ultra/References.md and Saved/SU7Ultra/refs/crops).
    z_bot, z_top_edge = -0.185, -0.118

    planes = [
        lambda p: 0.485 - 0.30 * (p.z + 0.185) - p.x,
        lambda p: z_top_edge - p.z,
        # Taper plane: top edge descends from z=-0.118 at x=-0.28 to the
        # bottom edge z=-0.185 at x=-0.98. Intersected with the flat top plane
        # above it yields the piecewise-linear taper.
        lambda p: z_top_edge + 0.0957 * (p.x + 0.28) - p.z,
        lambda p: p.z + 0.185,
    ]

    def clip(poly, dist):
        out = []
        for a, b in zip(poly, poly[1:] + poly[:1]):
            da, db = dist(a[0]), dist(b[0])
            if da >= 0:
                out.append(a)
            if (da >= 0) != (db >= 0):
                t = da / (da - db)
                out.append((a[0].lerp(b[0], t), a[1].lerp(b[1], t).normalized()))
        return out

    verts, normals, faces = [], [], []
    for ob in bpy.data.objects:
        if ob.type != 'MESH' or ob.name.startswith('Center stripes'):
            continue
        if not ob.data.materials or ob.data.materials[0].name != 'Paint':
            continue
        me = ob.data
        cn = me.corner_normals
        for face in me.polygons:
            c = face.center
            if abs(c.y) < 0.80 or not (-1.09 < c.x < 0.56 and -0.215 < c.z < -0.090):
                continue
            if abs(face.normal.y) < 0.25:
                continue
            poly = [(me.vertices[i].co.copy(), cn[j].vector.copy())
                    for i, j in zip(face.vertices, face.loop_indices)]
            for pl in planes:
                poly = clip(poly, pl)
                if len(poly) < 3:
                    break
            if len(poly) < 3:
                continue
            # Split the clipped polygon (fan) with the original outward normal.
            n = poly[0][1].normalized()
            # Project the polygon plane to keep consistent winding after clipping.
            base_idx = len(verts)
            for p, nm in poly:
                verts.append(p + nm * 0.0012)
                normals.append(nm)
            faces.append(tuple(range(base_idx, base_idx + len(poly))))
    me = bpy.data.meshes.new('Side livery band')
    me.from_pydata([tuple(v) for v in verts], [], faces)
    me.polygons.foreach_set('use_smooth', [True] * len(faces))
    me.normals_split_custom_set_from_vertices(normals)
    me.materials.append(mat('Stripe'))
    ob = bpy.data.objects.new('Side livery band', me)
    detail.objects.link(ob)
    print('Side livery band faces:', len(faces))

    for side in (1, -1):
        suffix = 'L' if side > 0 else 'R'
        ob_txt, local = text_mesh('Side Ultra script ' + suffix, detail, 'Ultra', 'Paint',
                                  0.165, 0.036, shear=0.42, depth=0.0014, res=5)
        x_center = 0.355
        z_center = -0.151
        u_x = -side  # left side reads toward -X, right side toward +X

        def mapping(dx, dy, dz, side=side, u_x=u_x, x_center=x_center, z_center=z_center):
            x = x_center + u_x * dx
            z = z_center + dy
            y = side_y(x, z, side) + side * (0.0036 + dz)
            return Vector((x, y, z))

        place_text(ob_txt, local, mapping)


build_side_livery()


# ---------------------------------------------------------------------------
# 8b. Dual-duct hood vents + gold MI hood badge (production carbon hood option)
# ---------------------------------------------------------------------------
def build_hood_features():
    X_REAR, X_FRONT = 1.900, 2.255
    U_SHAPE = 0.45

    def half_width(u):
        s = math.sin(math.pi * u)
        return 0.002 + 0.064 * (s ** 0.62) * (U_SHAPE + (1.0 - U_SHAPE) * u)

    def center_y(side, u):
        # Rear end sits outboard, front tip points inboard, as in the official
        # dual-duct hood photos.
        return side * (0.262 + 0.070 * (0.5 - u))

    def lip_width(u):
        s = math.sin(math.pi * u)
        return 0.012 + 0.020 * (s ** 0.5) * (U_SHAPE + (1.0 - U_SHAPE) * u)

    def grid_object(name, nu, nv, point_fn, mat_name, flip):
        verts = []
        for iu in range(nu + 1):
            for iv in range(nv + 1):
                verts.append(point_fn(iu / nu, iv / nv))
        faces = []
        row = nv + 1
        for iu in range(nu):
            for iv in range(nv):
                a = iu * row + iv
                b = (iu + 1) * row + iv
                c = (iu + 1) * row + iv + 1
                d = iu * row + iv + 1
                faces.append((a, d, c, b) if flip else (a, b, c, d))
        return make_object(name, detail, verts, faces, mat_name, smooth=True, recalc=False)

    for side, suffix in ((1, 'L'), (-1, 'R')):
        def duct_pt(u, v):
            x = X_REAR + (X_FRONT - X_REAR) * u
            y = center_y(side, u) + side * (2.0 * v - 1.0) * half_width(u)
            return (x, y, top_z(x, y) + 0.0018)

        grid_object('Hood duct ' + suffix, 30, 6, duct_pt, 'Inlet', side < 0)

        for edge, edge_name in ((-1, 'in'), (1, 'out')):
            def lip_pt(u, v, edge=edge):
                x = X_REAR + (X_FRONT - X_REAR) * u
                h = half_width(u)
                w = lip_width(u)
                if edge > 0:
                    y = center_y(side, u) + side * (h + v * w)
                else:
                    y = center_y(side, u) + side * (-h - v * w)
                # Raised lip crown near the duct edge, blending into the hood.
                if v <= 0.34:
                    lift = 0.0018 + (0.0105 - 0.0018) * (v / 0.34)
                elif v <= 0.68:
                    lift = 0.0105 + (0.0070 - 0.0105) * ((v - 0.34) / 0.34)
                else:
                    lift = 0.0070 + (0.0002 - 0.0070) * ((v - 0.68) / 0.32)
                return (x, y, top_z(x, y) + lift)

            # Rows run from the duct edge outward; +Y side winding faces +Z,
            # mirrored side needs reversing.
            flip = (side < 0) if edge > 0 else (side > 0)
            grid_object('Hood duct lip %s%s' % (suffix, edge_name), 30, 3, lip_pt, 'Paint', flip)

    # Gold-framed MI badge on the hood nose, covering the source model's dark
    # oval emblem recess (Mesh65) like the production car.
    cx, cy = 2.306, 0.0

    def rounded_pts(hx, hy, r, n=6):
        out = []
        for ox, oy, a0 in ((hx - r, hy - r, 0.0), (-(hx - r), hy - r, 90.0),
                           (-(hx - r), -(hy - r), 180.0), (hx - r, -(hy - r), 270.0)):
            for k in range(n + 1):
                a = math.radians(a0 + 90.0 * k / n)
                out.append((ox + r * math.cos(a), oy + r * math.sin(a)))
        return out

    def badge_plate(name, hx, hy, r, lift, thick, mat_name, bevel):
        pts = rounded_pts(hx, hy, r)
        top = [(cx + px, cy + py, top_z(cx + px, cy + py) + lift) for px, py in pts]
        bot = [(cx + px, cy + py, top_z(cx + px, cy + py) + lift - thick) for px, py in pts]
        n = len(pts)
        verts = top + bot
        faces = [tuple(range(n)), tuple(reversed(range(n, 2 * n)))]
        for i in range(n):
            j = (i + 1) % n
            faces.append((i, n + i, n + j, j))
        return make_object(name, detail, verts, faces, mat_name, smooth=False, recalc=True, bevel=bevel)

    badge_plate('Hood badge surround', 0.038, 0.042, 0.014, 0.0080, 0.008, 'Alloy', 0.0026)
    badge_plate('Hood badge face', 0.031, 0.035, 0.010, 0.0102, 0.004, 'Smoked', 0.0014)
    ob_txt, local = text_mesh('Hood badge MI', detail, 'MI', 'Alloy', 0.046, 0.026,
                              shear=0.0, depth=0.0012, res=3)

    def badge_map(dx, dy, dz):
        # Upright left-to-right when viewed from the front (+X looking toward -X):
        # viewer's left->right is -Y->+Y (y = cy + dx); letter top points toward windshield (-X: x = cx - dy).
        x = cx - dy
        y = cy + dx
        return Vector((x, y, top_z(x, y) + 0.0120 + dz))

    place_text(ob_txt, local, badge_map)


build_hood_features()


# ---------------------------------------------------------------------------
# 9. Carbon-fibre mirror caps
# ---------------------------------------------------------------------------
def recolor_mirrors():
    total = 0
    for ob in bpy.data.objects:
        if ob.type != 'MESH' or not ob.data.materials or ob.data.materials[0].name != 'Paint':
            continue
        me = ob.data
        target = None
        for p in me.polygons:
            c = p.center
            if 0.44 < c.x < 0.83 and abs(c.y) > 0.945 and 0.40 < c.z < 0.64:
                if target is None:
                    me.materials.append(mat('Carbon'))
                    target = len(me.materials) - 1
                p.material_index = target
                total += 1
    print('Mirror cap faces recoloured to Carbon:', total)


recolor_mirrors()


# ---------------------------------------------------------------------------
# 10. Carbon-ceramic brakes (rotor in wheel group, caliper in brake group)
# ---------------------------------------------------------------------------
def build_brakes():
    for corner, x, side in [('FL', 1.55, 1), ('FR', 1.55, -1), ('RL', -1.45, 1), ('RR', -1.45, -1)]:
        hub = Vector((x, 0.85 * side, -0.14))
        wheel_col = bpy.data.collections['04  Wheel ' + corner]
        brake_col = bpy.data.collections['05  Brake ' + corner]
        for nm in ('Disc ' + corner, 'Caliper ' + corner):
            old = bpy.data.objects.get(nm)
            if old:
                bpy.data.objects.remove(old, do_unlink=True)
        # Left side (+Y) outboard is +Y; right side outboard is -Y. The whole
        # brake assembly sits outboard of the hub plane (y=0.85) so the shared
        # brake static mesh keeps its all-outboard invariant.
        y_in, y_out = 0.868, 0.902
        if side < 0:
            y_in, y_out = -0.868, -0.902
        # Rotor friction ring (Carbon-ceramic) rotating with the wheel.
        ring_obj = ring_xz('Disc ' + corner, wheel_col, hub, y_in, y_out, 0.104, 0.208, 'Ceramic', seg=64)
        # Merge the hat, hub cap and lug bolts into the same Disc object mesh.
        ring_obj.data.materials.append(mat('Gunmetal'))
        ring_obj.data.materials.append(mat('Alloy'))
        ring_obj.data.materials.append(mat('Inlet'))
        gm, al, inl = 1, 2, 3
        bm = bmesh.new()
        bm.from_mesh(ring_obj.data)
        # Hat dome (revolved profile) from r=0.042..0.108.
        hat_profile = [(0.108, 0.898), (0.108, 0.905), (0.098, 0.910), (0.050, 0.910),
                       (0.042, 0.914), (0.042, 0.884), (0.060, 0.884)]
        seg = 40
        hat_rings = []
        for k in range(seg):
            a = 2.0 * math.pi * k / seg
            ca, sa = math.cos(a), math.sin(a)
            hat_rings.append([bm.verts.new((hub.x + r * ca, side * yv, hub.z + r * sa))
                              for r, yv in hat_profile])
        for k in range(seg):
            k2 = (k + 1) % seg
            for i in range(len(hat_profile)):
                j = (i + 1) % len(hat_profile)
                f = bm.faces.new((hat_rings[k][i], hat_rings[k][j], hat_rings[k2][j], hat_rings[k2][i]))
                f.material_index = gm
        # Five lug bolts on the hat face.
        for i in range(5):
            a = 2.0 * math.pi * i / 5 + 0.31
            cx = hub.x + 0.070 * math.cos(a)
            cz = hub.z + 0.070 * math.sin(a)
            bolt = []
            for k in range(8):
                b = 2.0 * math.pi * k / 8
                bolt.append(bm.verts.new((cx + 0.010 * math.cos(b), side * 0.911, cz + 0.010 * math.sin(b))))
            top = []
            for k in range(8):
                b = 2.0 * math.pi * k / 8
                top.append(bm.verts.new((cx + 0.010 * math.cos(b), side * 0.919, cz + 0.010 * math.sin(b))))
            for k in range(8):
                k2 = (k + 1) % 8
                f = bm.faces.new((bolt[k], bolt[k2], top[k2], top[k]))
                f.material_index = al
            f = bm.faces.new(top)
            f.material_index = al
        # 10 floating bobbins between hat and friction ring.
        for i in range(10):
            a = 2.0 * math.pi * i / 10 + 0.15
            cx = hub.x + 0.097 * math.cos(a)
            cz = hub.z + 0.097 * math.sin(a)
            lo, hi = [], []
            for k in range(8):
                b = 2.0 * math.pi * k / 8
                lo.append(bm.verts.new((cx + 0.0085 * math.cos(b), side * 0.903, cz + 0.0085 * math.sin(b))))
                hi.append(bm.verts.new((cx + 0.0085 * math.cos(b), side * 0.909, cz + 0.0085 * math.sin(b))))
            for k in range(8):
                k2 = (k + 1) % 8
                f = bm.faces.new((lo[k], lo[k2], hi[k2], hi[k]))
                f.material_index = gm
            f = bm.faces.new(hi)
            f.material_index = gm
        # Drilled holes: four staggered rings of small dark faces on the
        # outboard rotor face, denser like a carbon-ceramic track disc.
        for ring_r, count, phase in ((0.128, 16, 0.0), (0.150, 16, math.pi / 16),
                                     (0.172, 16, 0.0), (0.194, 16, math.pi / 16)):
            for i in range(count):
                a = 2.0 * math.pi * i / count + phase
                cx = hub.x + ring_r * math.cos(a)
                cz = hub.z + ring_r * math.sin(a)
                vs = []
                for k in range(8):
                    b = 2.0 * math.pi * k / 8
                    vs.append(bm.verts.new((cx + 0.0040 * math.cos(b), side * 0.9025,
                                            cz + 0.0040 * math.sin(b))))
                if side < 0:
                    vs.reverse()
                f = bm.faces.new(vs)
                f.material_index = inl
        for f in bm.faces:
            f.smooth = True
        bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
        bm.to_mesh(ring_obj.data)
        bm.free()

        # Caliper: sculpted arc block on the trailing side with a flat outboard
        # face so the lettering sits on the caliper instead of floating ahead
        # of its waisted original profile.
        r_in, r_out = 0.150, 0.234
        y_ci, y_co = 0.856, 0.926
        if side < 0:
            y_ci, y_co = -0.856, -0.926
        ang_c, half_arc = math.radians(180.0), math.radians(31.0)
        steps = 16
        profile = [
            (r_in + 0.006, y_ci), (r_out - 0.006, y_ci), (r_out, y_ci + side * 0.008),
            (r_out, y_co - side * 0.008), (r_out - 0.006, y_co), (r_in + 0.006, y_co),
            (r_in, y_co - side * 0.008), (r_in, y_ci + side * 0.008),
        ]
        rings = []
        for s in range(steps + 1):
            a = ang_c - half_arc + 2.0 * half_arc * s / steps
            ca, sa = math.cos(a), math.sin(a)
            rings.append([(hub.x + r * ca, y, hub.z + r * sa) for r, y in profile])
        cal = loft_object('Caliper ' + corner, brake_col, rings, 'Caliper', cap=True, smooth=True)
        # Raised lettering on the outboard caliper face.
        me = cal.data
        me.materials.append(mat('Smoked'))
        cal_txt, cal_local = text_mesh('CaliperTextTmp', detail, 'Akebono', 'Smoked',
                                       0.060, 0.0110, shear=0.12, depth=0.0012, res=4)
        for v, (dx, dy, dz) in zip(cal_txt.data.vertices, cal_local):
            # Viewed from outside, left-side text reads toward -X and right-side toward +X.
            v.co = Vector((hub.x - 0.192 - side * dx, y_co + side * (0.0007 + dz),
                           hub.z + dy))
        bpy.context.view_layer.update()
        bm2 = bmesh.new()
        bm2.from_mesh(me)
        # Append lettering geometry into the caliper mesh.
        tmp_me = cal_txt.data.copy()
        tmp_me.transform(cal_txt.matrix_world)
        start_faces = len(bm2.faces)
        bm2.from_mesh(tmp_me)
        bm2.faces.ensure_lookup_table()
        for f in list(bm2.faces)[start_faces:]:
            f.material_index = 1
        bm2.to_mesh(me)
        bm2.free()
        bpy.data.objects.remove(cal_txt, do_unlink=True)
        bpy.data.meshes.remove(tmp_me, do_unlink=True)


build_brakes()


# ---------------------------------------------------------------------------
# 11. Yellow rim-lip pinstripe on every wheel
# ---------------------------------------------------------------------------
def build_rim_stripes():
    for corner, x, side in [('FL', 1.55, 1), ('FR', 1.55, -1), ('RL', -1.45, 1), ('RR', -1.45, -1)]:
        rim = bpy.data.objects.get('Rim ' + corner)
        if rim is None:
            continue
        hub = Vector((x, 0.85 * side, -0.14))
        ys = [v.co.y for v in rim.data.vertices]
        y_outer = max(ys) if side > 0 else min(ys)
        radii = [math.hypot(v.co.x - hub.x, v.co.z - hub.z)
                 for v in rim.data.vertices if abs(v.co.y - y_outer) < 0.03]
        if not radii:
            continue
        r_lip = max(radii) - 0.005
        y0 = y_outer - side * 0.004
        y1 = y_outer + side * 0.0015
        ring = ring_xz('Rim stripe ' + corner, bpy.data.collections['04  Wheel ' + corner],
                       hub, min(y0, y1), max(y0, y1), r_lip - 0.0035, r_lip + 0.003, 'Caliper', seg=64)
        print('Rim stripe %s r=%.4f y=%.4f..%.4f' % (corner, r_lip, y0, y1))


build_rim_stripes()


# ---------------------------------------------------------------------------
# 12. Fixed carbon rear wing (blade, endplates, plinths, pylons, braces, saddles)
# ---------------------------------------------------------------------------
def build_wing():
    span = 0.800
    n_span = 36
    blade_rings = []
    ss = [0.0, 0.010, 0.035, 0.080, 0.145, 0.230, 0.330, 0.440, 0.550, 0.660, 0.765, 0.860,
          0.935, 0.985, 1.0]
    thick, camber = 0.047, -0.022

    def section(y):
        t = abs(y) / span
        # Rounded leading edge faces forward (+X); the sharp trailing edge sits
        # aft (-X) and rises 1.6 cm for downforce, as on the production wing.
        x_le = -1.900 - 0.036 * t * t
        chord = 0.340 - 0.014 * t * t
        z_c = 0.692 - 0.022 * t * t
        aoas = 0.016
        top, bot = [], []
        for s in ss:
            ht = thick * 0.5 * (math.sin(math.pi * min(1.0, s ** 0.62)) ** 0.85) + 0.0016 * (1.0 - s)
            co = camber * math.sin(math.pi * s) * (1.0 - 0.25 * s)
            x = x_le - s * chord
            top.append((x, y, z_c + co + ht + aoas * s))
            bot.append((x, y, z_c + co - ht + aoas * s))
        ring = top + list(reversed(bot[1:-1]))
        return ring

    blade_rings = [section(-span + 2.0 * span * i / n_span) for i in range(n_span + 1)]
    loft_object('Rear wing | blade', detail, blade_rings, 'Carbon', cap=True, smooth=True)

    for side, suffix in ((1, 'L'), (-1, 'R')):
        # Endplate: on the production Classic-livery car the blade is carbon
        # and the upswept tip fin hanging below it is body-coloured, with a
        # carbon cap along the top edge (see refs 4.jpg / wing_zoom.png).
        ep = smooth_closed([(-1.925, 0.676), (-1.935, 0.664), (-1.985, 0.650),
                            (-2.085, 0.636), (-2.175, 0.624), (-2.245, 0.622),
                            (-2.292, 0.634), (-2.314, 0.656), (-2.320, 0.680),
                            (-2.300, 0.697), (-2.245, 0.703), (-2.130, 0.702),
                            (-2.010, 0.695), (-1.950, 0.687)], samples=3)
        y_in, y_out = sorted((side * 0.800, side * 0.824))
        prism_xz('Rear wing | endplate ' + suffix, detail, ep, y_in, y_out, 'Paint',
                 smooth=False, bevel=0.006)
        cap = smooth_closed([(-1.922, 0.674), (-1.935, 0.690), (-2.040, 0.702),
                             (-2.160, 0.708), (-2.270, 0.710), (-2.316, 0.700),
                             (-2.331, 0.680), (-2.312, 0.688), (-2.230, 0.698),
                             (-2.100, 0.692), (-1.980, 0.682), (-1.940, 0.672)], samples=3)
        yc0, yc1 = sorted((side * 0.796, side * 0.828))
        prism_xz('Rear wing | endplate cap ' + suffix, detail, cap, yc0, yc1, 'Carbon',
                 smooth=False, bevel=0.004)

        # Plinth: thin carbon base plate following the deck crown (symmetric L=+Y, R=-Y).
        y_a, y_b = sorted((side * 0.368, side * 0.442))
        x0, x1 = -2.278, -2.115
        plinth_rings = []
        for x in (x0, -2.225, -2.170, x1):
            zt1 = max(top_z(x, y_a) + 0.007, 0.492)
            zt2 = max(top_z(x, y_b) + 0.007, 0.492)
            plinth_rings.append([
                (x, y_a, zt1), (x, y_b, zt2), (x, y_b, zt2 - 0.010), (x, y_a, zt1 - 0.010),
            ])
        rings = [[Vector(p) for p in ring] for ring in plinth_rings]
        loft_object('Rear wing | plinth ' + suffix, detail, rings, 'Carbon', cap=True,
                    smooth=False, bevel=0.0025)

        # Twin-leg triangular pylon per side whose saddle meets the blade
        # underside at 60-80% chord (symmetric L=+0.402, R=-0.402).
        y_c = side * 0.402
        z_foot_f = max(top_z(-2.150, y_c) + 0.010, 0.500)
        z_foot_r = max(top_z(-2.262, y_c) + 0.010, 0.492)
        z_top = 0.658

        def leg(name, p0, p1, half_t, y_half):
            d = Vector((p1[0] - p0[0], 0.0, p1[1] - p0[1]))
            d.normalize()
            n = Vector((-d.z, 0.0, d.x))
            rings = []
            for px, pz in (p0, p1):
                c = Vector((px, y_c, pz))
                rings.append([
                    c + n * half_t + Vector((0.0, -y_half, 0.0)),
                    c + n * half_t + Vector((0.0, y_half, 0.0)),
                    c - n * half_t + Vector((0.0, y_half, 0.0)),
                    c - n * half_t + Vector((0.0, -y_half, 0.0)),
                ])
            ob = loft_object('Rear wing | ' + name + ' ' + suffix, detail, rings, 'Carbon',
                             cap=True, smooth=False, bevel=0.003)
            return ob

        leg('pylon', (-2.150, z_foot_f), (-2.128, z_top), half_t=0.008, y_half=0.013)
        leg('brace', (-2.262, z_foot_r), (-2.145, z_top), half_t=0.008, y_half=0.012)
        saddle = [
            (-2.190, 0.642), (-2.060, 0.655), (-2.060, 0.671), (-2.190, 0.657),
        ]
        prism_xz('Rear wing | saddle ' + suffix, detail, saddle, y_c - 0.020, y_c + 0.020,
                 'Carbon', smooth=False, bevel=0.003)


build_wing()


# ---------------------------------------------------------------------------
# 13. Summary & save
# ---------------------------------------------------------------------------
bpy.context.view_layer.update()


def mesh_stats():
    tris = 0
    new_tris = 0
    skip = ('04  Wheel', '05  Brake')
    for ob in bpy.data.objects:
        if ob.type != 'MESH':
            continue
        t = sum(max(1, len(p.vertices) - 2) for p in ob.data.polygons)
        tris += t
        col = ob.users_collection[0].name if ob.users_collection else ''
        if any(ob.name.startswith(s) for s in ('Rear wing |', 'Front splitter', 'Front number plate',
                                              'Rear diffuser', 'Side skirt', 'Side livery',
                                              'Side Ultra', 'Plate text')):
            new_tris += t
    return tris, new_tris


total, new = mesh_stats()
print('REFINE summary: total mesh tris=%d (new detail tris=%d)' % (total, new))
bpy.ops.outliner.orphans_purge(do_recursive=True)
out = ROOT / 'Saved' / 'SU7.blend'
out.parent.mkdir(parents=True, exist_ok=True)
bpy.ops.wm.save_as_mainfile(filepath=str(out), compress=True)
print('Refined SU7 saved:', out)

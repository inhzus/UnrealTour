"""Prepare the 2024 Xiaomi SU7 OBJ in Blender 5.3 for ExportSable.py.

Source and rebuild commands in SU7.md. Mesh numbers are OBJ group IDs.
No source archive handling or execution. Only read the known extracted OBJ.
"""
import hashlib
import math
from pathlib import Path
import sys

import bmesh
import bpy
import numpy as np
from mathutils import Matrix, Vector

source = Path(sys.argv[sys.argv.index('--') + 1]).resolve()
assert hashlib.sha256(source.read_bytes()).hexdigest() == (
    '9244c3ee7d2692bb5efc531925f20cfe8a2693ac78bcaef4d37cee47685389d3'
), 'Expected the 92,410-triangle 2024 Xiaomi SU7 OBJ'
assert hashlib.sha256(source.with_suffix('.mtl').read_bytes()).hexdigest() == (
    '6abd0285f8b092a22974dfea64337000ecfa0e87415b3875453bc19d4ad0d25a'
), 'Unexpected MTL or texture references'
root = Path(__file__).resolve().parents[2]
bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.wm.obj_import(filepath=str(source), use_split_groups=True)
scene = bpy.context.scene
parts = {o.name: o for o in scene.objects}
assert sum(len(o.data.polygons) for o in parts.values()) == 92410


def collection(name):
    col = bpy.data.collections.new(name)
    scene.collection.children.link(col)
    return col


shell = collection('01  Body and glazing')
optics = collection('02  Optics and valances')
cabin = collection('03  Cabin')
detail = collection('06  Detail')


def move(obj, col, transform):
    # OBJ data are Y up, nose toward -Z. Bake the complete basis change once.
    obj.data.transform(transform)
    obj.matrix_world = Matrix.Identity(4)
    for old in list(obj.users_collection):
        old.objects.unlink(obj)
    col.objects.link(obj)


def material(name):
    return bpy.data.materials.get(name) or bpy.data.materials.new(name)


def finish(obj, name):
    obj.data.materials.clear()
    obj.data.materials.append(material(name))


def palette(obj, atlas, choose):
    # Bake the source atlas into UE finish IDs at triangle centroids. UVs
    # are often collapsed to single texels in these Roblox palette maps.
    im = bpy.data.images[f'Mesh{atlas}_diff.png']
    w, h = im.size
    rgb = np.empty(w*h*4, dtype=np.float32)
    im.pixels.foreach_get(rgb)
    rgb = rgb.reshape(h, w, 4)
    mesh = obj.data
    uv = mesh.uv_layers.active.data
    slots = {}
    mesh.materials.clear()
    for f in mesh.polygons:
        u, v = sum((uv[i].uv for i in f.loop_indices), Vector((0., 0.)))/3
        name = choose(rgb[int(v*h) % h, int(u*w) % w], f.center)
        if name not in slots:
            slots[name] = len(slots)
            mesh.materials.append(material(name))
        f.material_index = slots[name]


def solid(name, col, rings, paint='Carbon', bevel=0):
    # Closed loft, in cm. Recalculate normals only for new geometry.
    n = len(rings[0])
    vertices = [Vector(p)*.01 for ring in rings for p in ring]
    faces = [list(range(n)), list(range(len(vertices)-n, len(vertices)))]
    for k in range(0, len(vertices)-n, n):
        for i in range(n):
            a, b = k+i, k+(i+1)%n
            faces.append((a, b, b+n, a+n))
    me = bpy.data.meshes.new(name)
    me.from_pydata(vertices, [], faces)
    bm = bmesh.new()
    bm.from_mesh(me)
    bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
    bm.to_mesh(me)
    bm.free()
    ob = bpy.data.objects.new(name, me)
    col.objects.link(ob)
    finish(ob, paint)
    if bevel:
        mod = ob.modifiers.new('Edge radius', 'BEVEL')
        mod.width, mod.segments = bevel*.01, 3
        mod.harden_normals = True
    else:
        for p in me.polygons[2:]:
            p.use_smooth = True
    return ob


basis = Matrix(((0, 0, -1, 0), (-1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 0, 1)))
body_transform = Matrix.Translation((.05-.852*.2525, 0, -.5)) @ Matrix.Diagonal(
    (.2525, .2525, .254, 1)) @ basis

# The supplied wheel positions have up to 3 cm of left/right asymmetry.
# Recenter each tire from its tread, keeping the offsets of rim and rotor.
for corner, start in [('FL', 1), ('FR', 74), ('RL', 9), ('RR', 5)]:
    side = 1 if corner[1] == 'L' else -1
    hub = Vector((1.55 if corner[0] == 'F' else -1.45, .85*side, -.14))
    wheel, brake = collection('04  Wheel '+corner), collection('05  Brake '+corner)
    for prefix, col in [('Wheel ', wheel), ('Brake ', brake)]:
        pivot = bpy.data.objects.new(prefix+corner+' | Pivot', None)
        col.objects.link(pivot)
        pivot.location = hub
    group = [parts.pop(f'Mesh{i}') for i in range(start, start+4)]
    center = sum((Vector(v) for v in group[0].bound_box), Vector())/8
    radius = max(math.hypot(v.co.y-center.y, v.co.z-center.z) for v in group[0].data.vertices)
    transform = Matrix.Translation(hub) @ Matrix.Scale(.36/radius, 4) @ basis @ Matrix.Translation(-center)
    for ob, label in zip(group, ('Tread', 'Disc', 'Rim', 'Sidewall')):
        move(ob, wheel, transform)
        ob.name = label+' '+corner
        if label == 'Rim':
            palette(ob, 3, lambda c, p: 'Alloy' if c[0] > .22 else 'Gunmetal')
        else:
            finish(ob, 'Alloy' if label == 'Disc' else 'Rubber')
    # The OBJ has rotors but no stationary calipers. Fit behind the spokes.
    x, y, z = hub*100
    solid('Caliper '+corner, brake, [
        [(x+dx, y+side*dy, z+dz) for dx, dz in
         [(-18,-5), (-15,-9), (-11,-7), (-10,6), (-14,9), (-18,6)]]
        for dy in (2, 6.7)], 'Caliper', 1.1)

# Paint groups contain all four doors as well as the bonnet and tailgate.
# Remove duplicate tinted panes and hidden instruments, footwells and trim.
for name, ob in parts.items():
    if name.startswith('Paint'):
        move(ob, shell, body_transform)
        finish(ob, 'Paint')
        continue
    i = int(name[4:])
    if i in {13,14,15,16,27,28,30,31,34,36,38,40,41,43,44,47,49,51,54,56,57,59}:
        bpy.data.objects.remove(ob, do_unlink=True)
        continue
    move(ob, shell, body_transform)
    if i == 53:
        move(ob, cabin, Matrix.Identity(4))
        finish(ob, 'Inlet')
        # Retain seat and dash silhouettes behind the tinted glass.
        mod = ob.modifiers.new('Cockpit LOD', 'DECIMATE')
        mod.ratio = .28
    elif i in (26,33,39,46,63,69,70,71):
        finish(ob, 'Glass')
    elif i in (52,55,58,65):
        finish(ob, 'Gunmetal')
    elif i in (17,18,19,20,21,23,60,61,62,68,73):
        move(ob, optics, Matrix.Identity(4))
        if i == 68:
            palette(ob, 17, lambda c, p: 'Alloy' if c[0] > .35 else 'Smoked')
        elif i == 18:
            palette(ob, 17, lambda c, p: 'TailLens' if c[0] > 2*c[1]+.04 else 'Smoked')
        else:
            finish(ob, {17:'TailBrake',19:'TailBrake',20:'TailBrake',21:'Red',
                        23:'Red',60:'TailBrake',61:'Alloy',62:'WhiteLED',73:'WhiteLED'}[i])
    elif i in (35,48):
        finish(ob, 'Alloy')
    elif i in (22,66):
        finish(ob, 'Inlet')
    elif i in (24,64,67):
        finish(ob, 'Carbon')
    else:
        finish(ob, 'Smoked')

# Production Ultra wing. The central foil sweeps forward toward the tips,
# then rolls down and inward. Twin open braces lean aft over the boot lid.
def foil(y, drop=0, angle=0, chord=1):
    t = (y/80)**2
    x, z = -231 + 16*t, 69 - 3*t - drop
    profile = [(11,0), (10,1), (7,1.6), (3,1.8), (-4,2), (-10,2.6),
               (-11,2.4), (-10,1.6), (-5,.1), (3,-1.5), (8,-1.3), (10,-.8)]
    return [(x+dx*chord, y+math.sin(angle)*dz, z+math.cos(angle)*dz) for dx,dz in profile]


solid('Rear wing | blade', detail, [foil(y) for y in range(-72,73,3)])
for side, suffix in [(1,'L'),(-1,'R')]:
    tip = []
    for j in range(19):
        a = math.radians(110*j/18)
        y = 72+11*math.sin(a)
        tip.append(foil(side*y, 11*(1-math.cos(a)), side*a, 1-.25*(j/18)**2))
    solid('Rear wing | endplate '+suffix, detail, tip)
    def support(name, contour, width):
        solid('Rear wing | '+name+' '+suffix, detail,
              [[(x,side*37+d,z) for x,z in contour] for d in (-width,width)], bevel=.33)
    support('plinth', [(-230,47),(-209,51),(-209,55),(-230,51)], 2.2)
    support('pylon', [(-228,50),(-226,50),(-235,69),(-238,69)], .92)
    support('brace', [(-212,53),(-209,54),(-226,68),(-230,68)], .84)
    support('saddle', [(-237,65),(-222,65),(-220,68),(-237,69)], 1.35)


# Follow the two body panels exactly. Clip triangles to two stripes, retaining
# their split normals and leaving the center pinstripe in the body color.
def stripe(ob, front):
    verts, normals, faces = [], [], []
    mesh = ob.data

    def clip(poly, distance):
        clipped = []
        for a, b in zip(poly, poly[1:]+poly[:1]):
            da, db = distance(a[0]), distance(b[0])
            if da >= 0:
                clipped.append(a)
            if (da >= 0) != (db >= 0):
                t = da/(da-db)
                clipped.append((a[0].lerp(b[0], t), a[1].lerp(b[1], t).normalized()))
        return clipped

    for face in mesh.polygons:
        if abs(face.center.y) > .5 or face.normal.z < .05:
            continue
        for side in [-1, 1]:
            poly = [(mesh.vertices[i].co, mesh.corner_normals[j].vector)
                    for i,j in zip(face.vertices,face.loop_indices)]
            poly = clip(poly, lambda p: side*p.y-.005)
            poly = clip(poly, lambda p: .106-side*p.y)
            poly = clip(poly, lambda p: p.z-(.061 if front else .48))
            if len(poly) >= 3:
                faces.append(list(range(len(verts),len(verts)+len(poly))))
                for pt,n in poly:
                    verts.append(pt+n*.0008)
                    normals.append(n)
    me = bpy.data.meshes.new('Center stripes')
    me.from_pydata(verts, [], faces)
    me.polygons.foreach_set('use_smooth', [True]*len(faces))
    me.normals_split_custom_set_from_vertices(normals)
    obj = bpy.data.objects.new(me.name, me)
    detail.objects.link(obj)
    finish(obj, 'Gunmetal')


stripe(parts['Paint5'], False)
stripe(parts['Paint7'], True)

# Rebadge the supplied Max and fit a dark show plate in the empty recess.
def lettering(text, center, width, height, material_name, rake=0):
    curve = bpy.data.curves.new(text, 'FONT')
    curve.body, curve.shear, curve.extrude = text, .22, .025
    curve.resolution_u = 4
    ob = bpy.data.objects.new(text, curve)
    detail.objects.link(ob)
    bpy.context.view_layer.update()
    me = bpy.data.meshes.new_from_object(ob.evaluated_get(bpy.context.evaluated_depsgraph_get()))
    mid = sum((Vector(v) for v in ob.bound_box), Vector())/8
    for v in me.vertices:
        dx, dz, depth = v.co-mid
        dy = -dx*width/ob.dimensions.x
        v.co = Vector(center)*.01 + Vector((rake*dy-.07*depth,dy,dz*height/ob.dimensions.y))*.01
    bpy.data.objects.remove(ob, do_unlink=True)
    obj = bpy.data.objects.new(text, me)
    detail.objects.link(obj)
    finish(obj, material_name)


lettering('Ultra', (-240.37,-47.7,18.56), 7.6, 2.45, 'Smoked', -.23)
solid('Rear number plate',detail,[
    [(x,y,z) for y,z in [(-23,-13.7),(23,-13.7),(23,-2),(-23,-2)]]
    for x in [-243.2,-241.6]], 'Smoked', .45)
lettering('SU7 Ultra', (-243.35,0,-7.85),31,5.4,'Ivory')

bpy.ops.outliner.orphans_purge(do_recursive=True)
(root/'Saved').mkdir(exist_ok=True)
bpy.ops.wm.save_as_mainfile(filepath=str(root/'Saved'/'SU7.blend'), compress=True)

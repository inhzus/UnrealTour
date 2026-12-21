"""Build the editable Summit Circuit from the UnrealTour.Track.Circuit export."""
import bpy
import numpy as np
import sys
from math import pi, cos, sin
from mathutils import Vector
from pathlib import Path

here = Path(__file__).resolve().parent
saved = here.parents[1] / "Saved"
sys.path.insert(0, str(here))
sys.dont_write_bytecode = True
from ExportTower import export
import Airfield

bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.unit_settings.system = 'METRIC'


def collection(name):
    col = bpy.data.collections.new(name)
    scene.collection.children.link(col)
    return col


def link(col, name, data):
    obj = bpy.data.objects.new(name, data)
    col.objects.link(obj)
    return obj


def material(name, rgb, rough=.56, metal=.05):
    mat = bpy.data.materials.new(name)
    mat.diffuse_color = (*rgb, 1)
    mat.use_nodes = True
    shader = mat.node_tree.nodes.get("Principled BSDF")
    shader.inputs['Base Color'].default_value = mat.diffuse_color
    shader.inputs['Roughness'].default_value = rough
    shader.inputs['Metallic'].default_value = metal
    return mat


building = collection("Race Control")
origin = (121.4, 67, 0)
pearl = material("Pearl aluminium", (.79, .785, .74), .3, .43)
dark = material("Graphite", (.022, .03, .043), .4, .46)
silver = material("Anodised alloy", (.43, .485, .53), .33, .6)
red = material("Vermilion", (.82, .027, .012), .31, .28)
gold = material("Signal amber", (.98, .38, .024))
glass = material("Glass • polar", (.028, .091, .131), .13, .55)
shadow = material("Glass • smoke", (.018, .05, .067), .15, .5)
navy = material("Atlantic blue", (.012, .06, .15))

# Stack rounded, tapered floor plates. Sloping spandrels and curtain wall
# mullions follow the same perimeter through every change of section.
def ring(x, y, z, radius, cx=0, cy=0):
    return [(cx + (x-radius)*sx + radius*cos(a), cy + (y-radius)*sy + radius*sin(a), z)
            for k, (sx, sy) in enumerate(((1,1), (-1,1), (-1,-1), (1,-1)))
            for a in np.linspace(k*pi/2, (k+1)*pi/2, 7)]


def make(name, verts, faces, mat):
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(verts, [], faces)
    mesh.materials.append(mat)
    color = mesh.color_attributes.new(name="Paint", type="FLOAT_COLOR", domain="POINT")
    color.data.foreach_set("color", np.tile(np.float32(mat.diffuse_color[:]), len(verts)))
    obj = link(building, name, mesh)
    obj.location = origin
    return obj


def section(name, a, b, mat):
    n = len(a)
    faces = [tuple(reversed(range(n))), tuple(range(n, 2*n))]
    faces += [(i, (i+1)%n, (i+1)%n+n, i+n) for i in range(n)]
    make(name, a+b, faces, mat)


def slab(name, x, y, z, h, r, mat, cx=0, cy=0, flare=0):
    section(name, ring(x,y,z,r,cx,cy), ring(x+flare,y+flare,z+h,r+flare,cx,cy), mat)


def beam(name, a, b, width, mat):
    d = (Vector(b) - Vector(a)).normalized()
    u = d.cross(Vector((0,1,0) if abs(d.y)<.95 else (1,0,0))).normalized() * (width/2)
    v = d.cross(u)
    def ends(p):
        p = Vector(p)
        return [p-u-v, p+u-v, p+u+v, p-u+v]
    section(name, ends(a), ends(b), mat)


def perimeter(x,y,r,z,flare,height,spacing,width,mat):
    a = ring(x,y,z,r)
    b = ring(x+flare,y+flare,z+height,r+flare)
    for i in range(len(a)):
        start = Vector(a[i-1])
        end = Vector(a[i])
        count = max(1, round((end-start).length/spacing))
        for j in range(count):
            t = j/count
            beam("Stanchion", start.lerp(end,t), Vector(b[i-1]).lerp(Vector(b[i]),t), width, mat)


slab("Podium", 8,7,0,1,.8,dark)
slab("Press centre", 7,6,1,10,1.6,shadow)
for z in (4.2,7.5,10.8):
    slab("Ribbon", 7.57,6.57,z,.36,2,pearl)
    slab("Drip edge", 7.63,6.63,z-.12,.12,2,red)
perimeter(7,6,1.6,1,0,10,1.6,.105,silver)
slab("Lift core", 4.2,4.7,0,24,1.4,navy,3,-1)
for side in (-1,1):
    for sign in (-1,1):
        beam("Splayed support", (side*2,sign*2,10), (side*8,sign*7,15.2), .86, pearl)
        beam("Tie rod", (side*6,sign*4,10), (side*8,sign*7,15.2), .19, silver)
for level, z in enumerate((15, 20.1, 25.2)):
    x, y = 8.6 + level*.44, 7.5 + level*.5
    slab("Soffit", x,y,z-.98,.82,3,dark,flare=1.55)
    slab("Terrace", x+1.55,y+1.55,z-.16,.48,4.55,pearl)
    slab("Racing stripe", x+1.58,y+1.58,z+.2,.16,4.58,red)
    slab("Timing suite",x,y,z+.32,3.84,3,glass if level!=1 else shadow,flare=.83)
    perimeter(x,y,3,z+.32,.83,3.84,1.8,.107,dark)
    slab("Transom",x+.68,y+.68,z+2.99,.09,3.68,silver)
    perimeter(x+1.39,y+1.39,4.39,z+.36,0,1.05,2.3,.061,silver)
    for h in (.79,1.41):
        path = ring(x+1.39,y+1.39,z+h,4.39)
        for i in range(len(path)):
            beam("Safety rail",path[i-1],path[i],.072,silver)
slab("Sun visor",10.32,9.34,29.36,.57,3.84,pearl,flare=1.6)
slab("Crown",11.92,10.94,29.93,.78,5.44,red)
slab("Roof",11.97,10.99,30.71,.21,5.49,pearl)
slab("Rooftop plant",5.2,4,30.92,1.63,1.2,dark)
for i in range(6):
    slab("Louvre",5.27,4.07,31.07+i*.25,.094,1.27,silver)
for x, height in ((3,38),(-2,42)):
    slab("Communications mast",.16,.16,32.55,height-32.55,.15,silver,x)
    for i in range(3):
        beam("Aerial",(x-.82,0,height-2-i*.63),(x+.82,0,height-2-i*.63),.094,dark)
    slab("Beacon",.22,.22,height,.42,.2,red,x)
# Vertical identity fin and exposed silver ribs facing the approach.
slab("Spine",.67,2.1,0,31.9,.43,navy,-10.34,0)
for i in range(3):
    slab("Fin",.62,.12,0,33.1-.44*i,.11,red if i!=2 else gold,-11.04,-1.55+i*.42)
for i in range(7):
    beam("Spine ribs",(-11.04,.04+i*.26,.1),(-11.04,.04+i*.26,31.58),.094,silver)
bpy.context.view_layer.update()
export(saved/'Tower.bin')

building = collection("Airfield")
origin = (0, 0, 0)
asphalt = material("Weathered concrete", (.145, .142, .136), .93, 0)
Airfield.build(section, beam, pearl, silver, dark, red, gold, glass, navy, asphalt)
bpy.context.view_layer.update()

route = collection("01 • Racing surface")
safety = collection("02 • Track safety")
venue = collection("03 • Pit lane and grandstands")
land = collection("04 • Aerodrome")
studio = collection("05 • Cameras and sun")
layers = [
    (route, "Asphalt, markings and kerbs"),
    (safety, "Armco"),
    (safety, "Tyre walls, ribbed barriers and marshals"),
    (route, "Turf and gravel traps"),
    (safety, "Debris fence"),
    (venue, "Stands, start lights, pits and bridge"),
    (venue, "Pit windows"),
    (land, "Pasture"),
    (land, "Shelterbelts")
]


def read(f, dtype, cols):
    count = int(np.fromfile(f, '<i4', 1)[0])
    return np.fromfile(f, dtype, count*cols).reshape(count, cols)


def positions(f):
    return np.float32(read(f, '<f8', 3)*[.01, -.01, .01])


with (saved/'Circuit.bin').open('rb') as f:
    line = positions(f)
    assert len(line)==1500
    export(saved/'Airfield.bin', 'Airfield', line)
    curve = bpy.data.curves.new("3000 m • racing centreline", 'CURVE')
    curve.dimensions = '3D'
    spline = curve.splines.new('POLY')
    spline.points.add(len(line)-1)
    spline.points.foreach_set("co", np.column_stack((line, np.ones(len(line), 'f'))).ravel())
    spline.use_cyclic_u = True
    link(route, curve.name, curve).hide_render = True
    for index, (col, label) in enumerate(layers):
        verts = positions(f)
        indices = read(f, '<i4', 1).ravel()
        rgb = np.float32(read(f, 'u1', 4)[:,[2,1,0,3]])/255.
        rgb[:,3] = 1
        mesh = bpy.data.meshes.new(label)
        mesh.vertices.add(len(verts))
        mesh.vertices.foreach_set("co", verts.ravel())
        mesh.loops.add(len(indices))
        mesh.loops.foreach_set("vertex_index", indices)
        mesh.polygons.add(len(indices)//3)
        mesh.polygons.foreach_set('loop_start', np.arange(0,len(indices),3,dtype='i'))
        mesh.update(calc_edges=True)
        mesh.color_attributes.new(name='Paint', type='FLOAT_COLOR', domain='POINT').data.foreach_set('color', rgb.ravel())
        for uvname in ('Metres', 'Auxiliary'):
            uv = np.float32(read(f, '<f8', 2))
            if len(uv):
                if index == 8:
                    uv[:,1] = 1-uv[:,1]
                mesh.uv_layers.new(name=uvname).data.foreach_set('uv', uv[indices].ravel())
        obj = link(col, label, mesh)
        mat = material(label, tuple(rgb[:,:3].mean(axis=0)), .14 if index==6 else .68, .48 if index==6 else .04)
        mesh.materials.append(mat)
        nodes = mat.node_tree.nodes
        wire = mat.node_tree.links.new
        shader = nodes.get("Principled BSDF")
        paint = nodes.new('ShaderNodeVertexColor')
        paint.layer_name = 'Paint'
        paint.location = (-680, 200)
        base = paint.outputs[0]
        if index == 4:
            shader.inputs['Alpha'].default_value = .105
        if index == 8:
            atlas = saved/'T_Grove.png'
            if atlas.exists():
                tex = nodes.new('ShaderNodeTexImage')
                tex.location = (-750, -80)
                tex.image = bpy.data.images.load(str(atlas))
                tex.image.pack()
                multiply = nodes.new('ShaderNodeMixRGB')
                multiply.location = (-400, 200)
                multiply.blend_type = 'MULTIPLY'
                multiply.inputs[0].default_value = 1
                wire(base, multiply.inputs[1])
                wire(tex.outputs['Color'], multiply.inputs[2])
                wire(tex.outputs['Alpha'], shader.inputs['Alpha'])
                base = multiply.outputs[0]
            else:
                obj.hide_render = True
        wire(base, shader.inputs['Base Color'])
        print(label, len(verts), len(indices)//3)
    assert not f.read(1)

def camera(name, origin, target, lens):
    obj = link(studio, name, bpy.data.cameras.new(name))
    obj.location = origin
    obj.rotation_euler = (Vector(target)-Vector(origin)).to_track_quat('-Z','Y').to_euler()
    obj.data.lens = lens
    obj.data.clip_end = 8000
    return obj


aerial = camera("Entire lap", (23,641,855), (0,-100,0), 36)
camera("Grid", (-32,99.5,2.2), (31,99,5), 38)
camera("Race Control • trackside", (65,115,9), (117,67,18), 29)
scene.camera = camera("Flight deck", (-126,111,11.5), (-33,79,8), 30)
sun = link(studio, "Low afternoon sun", bpy.data.lights.new("Paddock sun", 'SUN'))
sun.data.energy = 4.5
sun.data.angle = .04
sun.data.color = (1,.89,.73)
sun.rotation_euler = Vector((.5,-.7,-.84)).to_track_quat('-Z','Y').to_euler()
scene.world = bpy.data.worlds.new('Airfield sky')
scene.world.use_nodes = True
nodes = scene.world.node_tree.nodes
wire = scene.world.node_tree.links.new
sky = nodes.new("ShaderNodeTexCoord")
sky.location = (-900, 50)
split = nodes.new("ShaderNodeSeparateXYZ")
split.location = (-690, 50)
gradient = nodes.new("ShaderNodeValToRGB")
gradient.location = (-500, 50)
gradient.color_ramp.elements[0].color = (.86, 1.08, 1.37, 1)
gradient.color_ramp.elements[1].position = .57
gradient.color_ramp.elements[1].color = (.105, .29, .66, 1)
gradient.color_ramp.elements.new(.185).color = (.37, .64, 1.02, 1)
wire(sky.outputs["Generated"], split.inputs[0])
wire(split.outputs["Z"], gradient.inputs["Fac"])
wire(gradient.outputs[0], nodes["Background"].inputs["Color"])
scene.render.engine = 'CYCLES'
scene.cycles.samples = 9
scene.cycles.use_denoising = True
scene.cycles.max_bounces = 3
scene.cycles.transparent_max_bounces = 20
scene.render.resolution_x = 1440
scene.render.resolution_y = 900
scene.render.resolution_percentage = 100
scene.render.filepath = '//../../Saved/SummitCircuit.png'
scene.view_settings.look = 'AgX - Medium High Contrast'
for area in bpy.context.screen.areas:
    if area.type == 'VIEW_3D':
        view = area.spaces.active
        view.clip_end = 8000
        view.region_3d.view_perspective = 'CAMERA'
        view.region_3d.view_distance = 72
        view.region_3d.view_location = (115,70,16)
        view.shading.color_type = 'VERTEX'
        view.overlay.show_overlays = False
bpy.context.preferences.filepaths.save_version = 0
bpy.ops.wm.save_as_mainfile(filepath=str(here/'SummitCircuit.blend'), compress=True)
bpy.ops.render.render(write_still=True)

scene.camera = aerial
scene.render.filepath = "//../../Saved/SummitOverview.png"
bpy.ops.render.render(write_still=True)

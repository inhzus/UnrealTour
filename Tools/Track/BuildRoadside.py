"""Blender background script. Bake solid, metre-scaled roadside foliage for Nanite."""
from math import cos, sin, tau
from pathlib import Path
from random import Random

import bpy
from mathutils import Vector


out = Path(__file__).resolve().parents[2] / "Saved" / "Roadside"
out.mkdir(parents=True, exist_ok=True)
up = Vector((0, 0, 1))
rng = Random(9142)
rand = rng.uniform


def axis(angle):
    return Vector((cos(angle), sin(angle), 0))


class Plant:
    def __init__(self):
        self.points, self.faces, self.uv = [], [], []

    def volume(self, a, b, width, depth, tone, species, sides=7):
        # Tapered timber, or lobed solid sprays with a light-catching upper surface.
        stem = b-a
        x = stem.normalized().orthogonal().normalized()
        y = stem.normalized().cross(x)
        if abs(stem.normalized().z) < .9:
            x = up.cross(stem).normalized()
            y = stem.normalized().cross(x)
        rings = [(0,1.), (1,.34)] if not species else [(0,.08), (.32,1), (.70,.86), (1,.05)]
        start = len(self.points)
        for j,(t,r) in enumerate(rings):
            for k in range(sides):
                theta = tau*k/sides + .28*j
                rough = rand(.59,1.29) if species else 1.
                v = a + stem*t + (x*(width*cos(theta)) + y*(depth*sin(theta)))*rough*r
                self.points.append(v)
                # UV0 stores baked light and palette. FBX inverts V on import.
                light = tone*rand(.75,1.16)*(.60+.37*t+.17*sin(theta))
                self.uv.append((min(.99,light), 1.-(.08+.26*species)))
                if j:
                    i = start + (j-1)*sides + k
                    n = start + (j-1)*sides + (k+1)%sides
                    self.faces.append((i,n,n+sides,i+sides))
        self.faces.extend([tuple(reversed(range(start,start+sides))),
                           tuple(range(len(self.points)-sides,len(self.points)))])

    def fir(self):
        self.volume(-up*.45, up*9.95, .165, .165, .76, 0, 10)
        for j in range(84):
            h = j/84
            direction = axis(j*2.39996+rand(-.34,.34))
            length = (.16+2.18*(1-h)**.82)*rand(.61,1.18)
            root = up*(1.56+h*8.2)
            tip = root + direction*length + up*(.42-.24*length)
            self.volume(root,tip,.034,.035,.57,0,4)
            tone = (.52+.41*h)*rand(.80,1.18)
            self.volume(root-up*.24, tip+up*.21, .22*length+.1, .28, tone, 1)
            for k in range(6):
                p = root.lerp(tip,.19+.113*k)
                twig = (direction + direction.cross(up)*(.84 if k%2 else -.84)).normalized()
                self.volume(p, p+twig*(length*.38)+up*rand(.14,.46),
                            .10*length+.06, .15, tone*1.14, 1, 5)
        self.volume(up*8.8,up*10.1,.35,.32,.96,1)

    def broadleaf(self, shrub):
        if not shrub:
            self.volume(-up*.5, up*7, .24, .24, .92, 0, 10)
        for j in range(17 if shrub else 32):
            d = axis(j*2.39996)
            t = rand(.08,1.)
            a = -up*.4 if shrub else up*rand(1.8,4.8)
            tip = d*(t*(5.7 if shrub else 3.6)) + up*(8.8-4.7*t*t+rand(-1.,.55))
            joint = a.lerp(tip,.55) + d*rand(-.5,.65)
            self.volume(a,joint,.13,.13,.7,0,5)
            self.volume(joint,tip,.065,.065,.69,0,5)
            for k in range(10 if shrub else 16):
                delta = axis(k*2.4)*rand(.28,1.75) + up*rand(-1.3,1.52)
                base = tip + delta*.35
                radius = rand(.44,.95)
                self.volume(base-up*.58,tip+delta+up*.44,radius,radius*.85,
                            rand(.59,1.04)*(1+.15*delta.z),3 if shrub else 2)

    def export(self,name):
        mesh = bpy.data.meshes.new(name)
        mesh.from_pydata(self.points, [], self.faces, shade_flat=False)
        mesh.update()
        layer = mesh.uv_layers.new()
        for loop in mesh.loops:
            layer.data[loop.index].uv = self.uv[loop.vertex_index]
        obj = bpy.data.objects.new(name,mesh)
        bpy.context.scene.collection.objects.link(obj)
        bpy.ops.object.select_all(action='DESELECT')
        obj.select_set(True)
        bpy.context.view_layer.objects.active = obj
        bpy.ops.export_scene.fbx(filepath=str(out/(name+'.fbx')), use_selection=True,
                                 object_types={'MESH'}, mesh_smooth_type='FACE', bake_anim=False)


for name in ('SM_AlpineFir', 'SM_ValleyMaple', 'SM_VergeShrub'):
    plant = Plant()
    if name == 'SM_AlpineFir':
        plant.fir()
    else:
        plant.broadleaf(name == 'SM_VergeShrub')
    plant.export(name)

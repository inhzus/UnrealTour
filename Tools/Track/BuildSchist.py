"""Blender 5.3. Bake fractured, dipping schist beds in metres for Nanite."""
from math import sin
from pathlib import Path
from random import Random

import bpy
from mathutils import Vector, noise


def quarry(name, seed, beds):
    rng = Random(seed)
    uniform = rng.uniform
    points, faces = [], []
    dip = uniform(-.26, .26)

    def slab(center, half):
        # Sample the six faces on one shared lattice so even the chipped
        # corners are closed. Random clipping planes split the sharp edges.
        start = Vector((uniform(0, 50), uniform(0, 50), uniform(0, 50)))
        cuts = []
        for x in (-1, 1):
            for y in (-1, 1):
                for z in (-1, 1):
                    axis = Vector((x*uniform(.65,1.4), y, z*uniform(.43,1.1)))
                    cuts.append((axis, sum(map(abs, axis))*uniform(.65, .9)))
        lean = uniform(-.28,.28)
        throw = uniform(-.27,.27)
        dims = (18, 12, 7)
        verts = {}

        def vertex(ijk):
            if ijk in verts:
                return verts[ijk]
            p = Vector(2*t/n-1 for t,n in zip(ijk,dims))
            for axis, reach in cuts:
                excess = max(p.dot(axis)-reach,0.)
                p -= axis*excess/axis.length_squared
            q = Vector(p[i]*half[i] for i in range(3))
            fault = noise.noise(q*.86+start)
            splinter = noise.noise(q*4.4+start)
            q.x += q.z*lean
            q.y += q.z*throw
            q += p.normalized()*(.26*fault+.064*splinter+uniform(-.014,.014))
            q += Vector(center)
            q.z += dip*q.x + .13*sin(.87*q.x+.45*q.y)
            verts[ijk] = len(points)
            points.append(q)
            return verts[ijk]

        for k in range(3):
            u,v = (k+1)%3,(k+2)%3
            for w in (0,dims[k]):
                for i in range(dims[u]):
                    for j in range(dims[v]):
                        face = []
                        for a,b in ((0,0),(1,0),(1,1),(0,1)):
                            idx = [0,0,0]
                            idx[k],idx[u],idx[v] = w,i+a,j+b
                            face.append(vertex(tuple(idx)))
                        faces.append(face if w else face[::-1])

    for k in range(beds):
        h = 4./beds
        z = -2 + h*(k+.5)
        split = uniform(-1.9,1.9)
        for a,b in ((-4.,split),(split,4.)):
            slab(((a+b)*.5,uniform(-.35,.35),z), ((b-a)*.56,uniform(1.64,2.12),h*uniform(.51,.7)))
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(points, [], faces, shade_flat=False)
    mesh.update()
    obj = bpy.data.objects.new(name,mesh)
    bpy.context.scene.collection.objects.link(obj)
    bpy.ops.object.select_all(action='DESELECT')
    obj.select_set(True)
    bpy.context.view_layer.objects.active = obj
    bpy.ops.export_scene.fbx(filepath=str(out/(name+'.fbx')),use_selection=True,
                             object_types={'MESH'},mesh_smooth_type='FACE',bake_anim=False)


out = Path(__file__).resolve().parents[2]/'Saved'/'Schist'
out.mkdir(parents=True,exist_ok=True)
quarry('SM_SchistLedge', 4024, 3)
quarry('SM_SchistFold', 4515, 5)

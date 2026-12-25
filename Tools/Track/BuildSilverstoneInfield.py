"""Blender 5.3 background script: generate cohesive true-3D Silverstone infield
and venue architecture static meshes for UE5 Nanite instancing.

Run from the repository root:
  & 'C:\\Program Files\\Blender Foundation\\Blender 5.3\\blender.exe' `
      -b --factory-startup --python-exit-code 1 -P Tools/Track/BuildSilverstoneInfield.py

Outputs FBX meshes (metre scale, Z-up, ground pivot at Z=0) to Saved/SilverstoneInfield/:
  SM_InfieldPavilion.fbx   Modern motorsport hospitality / paddock pavilion
  SM_TeamGarage.fbx        Multi-bay support paddock garage block
  SM_RaceTransporter.fbx   Articulated F1/GT3 team race transporter truck & trailer
  SM_HospitalityTent.fbx   Twin-peak tension-membrane paddock marquee
  SM_TimingTower.fbx       Iconic 24 m motorsport timing & broadcast tower
  SM_BigScreen.fbx         Giant trackside broadcast LED jumbotron screen
  SM_SpectatorStand.fbx    Covered 14-tier motorsport spectator grandstand
  SM_MarshalPost.fbx       Trackside marshal observation shelter
  SM_LightMast.fbx         22 m paddock floodlight tower
"""
import math
from pathlib import Path

import bpy
import bmesh
from mathutils import Matrix, Vector

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "Saved" / "SilverstoneInfield"
OUT.mkdir(parents=True, exist_ok=True)

MAT_SLOTS = [
    "Cladding",   # 0: architectural light-slate aluminum/composite
    "DarkSteel",  # 1: structural graphite steel & frames
    "Glass",      # 2: dark reflective architectural glazing
    "Concrete",   # 3: architectural concrete plinths & terracing
    "Accent",     # 4: Silverstone motorsport red/amber fascia trim
    "Seating",    # 5: deep navy-blue seating & livery panels
    "Canopy",     # 6: tension-membrane white fabric
    "Rubber",     # 7: dark rubber wheels & shadow recesses
    "Screen",     # 8: subtle LED broadcast display panel
]


class Builder:
    def __init__(self, name):
        self.name = name
        self.bm = bmesh.new()

    def _assign_mat(self, faces, mat_idx):
        for f in faces:
            f.material_index = mat_idx

    def box(self, cx, cy, cz, sx, sy, sz, mat_idx, rot_x=0.0, rot_y=0.0, rot_z=0.0):
        mat = (
            Matrix.Translation((cx, cy, cz))
            @ Matrix.Rotation(math.radians(rot_z), 4, "Z")
            @ Matrix.Rotation(math.radians(rot_y), 4, "Y")
            @ Matrix.Rotation(math.radians(rot_x), 4, "X")
            @ Matrix.Diagonal((sx, sy, sz, 1.0))
        )
        res = bmesh.ops.create_cube(self.bm, size=1.0, matrix=mat)
        verts = set(res["verts"])
        faces = [f for f in self.bm.faces if all(v in verts for v in f.verts)]
        self._assign_mat(faces, mat_idx)

    def cylinder(self, cx, cy, cz, r1, r2, depth, segs, mat_idx, rot_x=0.0, rot_y=0.0, rot_z=0.0):
        mat = (
            Matrix.Translation((cx, cy, cz))
            @ Matrix.Rotation(math.radians(rot_z), 4, "Z")
            @ Matrix.Rotation(math.radians(rot_y), 4, "Y")
            @ Matrix.Rotation(math.radians(rot_x), 4, "X")
        )
        res = bmesh.ops.create_cone(
            self.bm,
            cap_ends=True,
            cap_tris=False,
            segments=segs,
            radius1=r1,
            radius2=r2,
            depth=depth,
            matrix=mat,
        )
        verts = set(res["verts"])
        faces = [f for f in self.bm.faces if all(v in verts for v in f.verts)]
        self._assign_mat(faces, mat_idx)

    def prism_quad(self, p0, p1, p2, p3, thickness, mat_idx):
        """Extrude an arbitrary 3D quad along its normal by thickness."""
        v0, v1, v2, v3 = Vector(p0), Vector(p1), Vector(p2), Vector(p3)
        n = (v1 - v0).cross(v3 - v0)
        if n.length < 1e-6:
            return
        n.normalize()
        off = n * thickness
        pts = [v0, v1, v2, v3, v0 + off, v1 + off, v2 + off, v3 + off]
        bv = [self.bm.verts.new(p) for p in pts]
        quads = [
            (0, 3, 2, 1), (4, 5, 6, 7),
            (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7),
        ]
        faces = []
        for q in quads:
            try:
                faces.append(self.bm.faces.new([bv[i] for i in q]))
            except ValueError:
                pass
        self._assign_mat(faces, mat_idx)

    def export(self):
        bpy.ops.wm.read_factory_settings(use_empty=True)
        bmesh.ops.recalc_face_normals(self.bm, faces=self.bm.faces)
        mesh = bpy.data.meshes.new(self.name)
        self.bm.to_mesh(mesh)
        self.bm.free()

        # Assign shared material slots
        for mname in MAT_SLOTS:
            mat = bpy.data.materials.new(mname)
            mesh.materials.append(mat)

        # Box-projected world-scale UVs (1 UV unit = 2 m) for crisp micro-detail tiling
        uv_layer = mesh.uv_layers.new(name="UVMap")
        for poly in mesh.polygons:
            n = poly.normal
            ax, ay, az = abs(n.x), abs(n.y), abs(n.z)
            for li in poly.loop_indices:
                co = mesh.vertices[mesh.loops[li].vertex_index].co
                if az >= ax and az >= ay:
                    u, v = co.x * 0.5, co.y * 0.5
                elif ax >= ay:
                    u, v = co.y * 0.5, co.z * 0.5
                else:
                    u, v = co.x * 0.5, co.z * 0.5
                uv_layer.data[li].uv = (u, v)

        obj = bpy.data.objects.new(self.name, mesh)
        bpy.context.scene.collection.objects.link(obj)
        bpy.ops.object.select_all(action="DESELECT")
        obj.select_set(True)
        bpy.context.view_layer.objects.active = obj
        dest = OUT / f"{self.name}.fbx"
        bpy.ops.export_scene.fbx(
            filepath=str(dest),
            use_selection=True,
            object_types={"MESH"},
            mesh_smooth_type="FACE",
            bake_anim=False,
        )
        mesh.calc_loop_triangles()
        print(f"Exported {self.name}: {len(mesh.loop_triangles)} tris -> {dest}")


def build_pavilion():
    """Modern two-story Silverstone Wing-inspired motorsport hospitality pavilion (38 x 16 x 9.5 m)."""
    b = Builder("SM_InfieldPavilion")
    # Concrete plinth & wide terrace steps
    b.box(0, 0, 0.25, 40.0, 18.0, 0.5, 3)
    b.box(0, 9.2, 0.12, 34.0, 1.8, 0.24, 3)
    # Main structural core (2 levels)
    b.box(0, -1.0, 4.3, 35.0, 12.0, 7.6, 0)
    # Full-height front & side architectural curtain-wall glazing
    b.box(0, 5.15, 4.3, 33.4, 0.35, 6.8, 2)
    b.box(-17.6, -1.0, 4.3, 0.3, 10.6, 6.6, 2)
    b.box(17.6, -1.0, 4.3, 0.3, 10.6, 6.6, 2)
    # Horizontal mid-floor balcony slab & glass railing
    b.box(0, 6.4, 4.15, 36.2, 3.0, 0.38, 1)
    b.box(0, 7.82, 4.85, 35.8, 0.12, 1.05, 2)
    b.box(0, 7.82, 5.40, 36.0, 0.18, 0.08, 1)
    # Structural vertical mullions across front glazing
    for i in range(-8, 9):
        x = i * 2.1
        b.box(x, 5.36, 4.3, 0.18, 0.24, 7.4, 1)
        if i % 2 == 0:
            b.box(x, 7.75, 2.2, 0.26, 0.26, 3.8, 1)
    # Dramatic cantilevered Wing-style swept roof canopy
    b.box(0, 1.4, 8.65, 41.6, 19.2, 0.55, 0, rot_x=3.5)
    b.box(0, 10.8, 8.15, 41.8, 0.55, 0.68, 4)  # Signature crimson fascia edge
    b.box(0, -8.0, 9.20, 41.6, 0.45, 0.55, 1)
    # Angled diagonal steel V-struts supporting front roof overhang
    for x in (-15.0, -5.0, 5.0, 15.0):
        b.box(x - 0.8, 7.9, 6.8, 0.22, 0.22, 3.4, 1, rot_y=22.0, rot_x=-14.0)
        b.box(x + 0.8, 7.9, 6.8, 0.22, 0.22, 3.4, 1, rot_y=-22.0, rot_x=-14.0)
    # Rooftop HVAC & telemetry equipment pods
    b.box(-8.0, -2.5, 9.6, 4.2, 2.6, 1.1, 1)
    b.box(7.5, -2.5, 9.6, 3.6, 2.4, 1.0, 1)
    b.box(0.0, -3.5, 9.45, 5.0, 2.0, 0.75, 0)
    b.export()


def build_team_garage():
    """Six-bay paddock support garage / scrutineering block (32 x 13 x 6.2 m)."""
    b = Builder("SM_TeamGarage")
    b.box(0, 0, 0.15, 33.4, 14.4, 0.3, 3)
    b.box(0, 0, 3.1, 32.0, 12.4, 5.6, 0)
    # Dark roof parapet & motorsport accent stripe
    b.box(0, 0, 6.05, 32.6, 13.0, 0.42, 1)
    b.box(0, 6.45, 5.45, 32.3, 0.18, 0.35, 4)
    # Cantilevered front pit-box awning
    b.box(0, 7.6, 4.95, 32.4, 2.8, 0.22, 1, rot_x=4.0)
    # 6 recessed garage roller-shutter bays
    for i in range(6):
        x = -12.5 + i * 5.0
        b.box(x, 6.22, 2.2, 3.9, 0.22, 3.8, 1)
        b.box(x, 6.34, 2.2, 3.5, 0.08, 3.5, 7)
        # Horizontal roller slats
        for s in range(5):
            b.box(x, 6.39, 0.8 + s * 0.68, 3.45, 0.06, 0.07, 1)
        # Bay pillar & overhead lamp box
        b.box(x - 2.45, 6.30, 2.5, 0.35, 0.32, 4.6, 1)
        b.box(x, 7.8, 4.82, 1.6, 0.25, 0.12, 8)
    b.box(15.0, 6.30, 2.5, 0.35, 0.32, 4.6, 1)
    # Rear upper clerestory strip windows & roof vents
    b.box(0, -6.24, 4.7, 29.0, 0.14, 0.9, 2)
    for x in (-10.0, -3.5, 3.5, 10.0):
        b.box(x, -1.5, 6.55, 1.8, 1.8, 0.7, 1)
    b.export()


def build_transporter():
    """Articulated European motorsport team race transporter truck & trailer (16.5 x 2.55 x 4.0 m)."""
    b = Builder("SM_RaceTransporter")
    # Trailer body (X: -8.2 .. +4.4)
    b.box(-1.9, 0, 2.45, 12.6, 2.54, 2.85, 0)
    # Lower aero side skirts & dark lockers
    b.box(-1.9, 0, 0.82, 12.2, 2.50, 0.62, 1)
    # Motorsport livery side stripe & navy lower band
    b.box(-1.9, 1.28, 1.55, 12.3, 0.04, 0.72, 5)
    b.box(-1.9, -1.28, 1.55, 12.3, 0.04, 0.72, 5)
    b.box(-1.9, 1.29, 2.02, 12.3, 0.05, 0.16, 4)
    b.box(-1.9, -1.29, 2.02, 12.3, 0.05, 0.16, 4)
    # Trailer roof AC & satellite pod
    b.box(2.5, 0, 4.02, 1.8, 1.5, 0.32, 1)
    b.box(-4.8, 0, 3.98, 2.2, 1.4, 0.24, 1)
    # Tractor cab (X: +4.9 .. +7.8)
    b.box(6.3, 0, 2.18, 2.75, 2.48, 2.65, 5)
    b.box(6.0, 0, 3.68, 2.2, 2.35, 0.52, 5, rot_y=-14.0)  # Roof aero fairing
    b.box(7.68, 0, 2.55, 0.12, 2.24, 0.96, 2)  # Windshield
    b.box(7.70, 0, 1.45, 0.14, 1.92, 0.82, 7)  # Front grille
    b.box(7.72, 0, 0.75, 0.24, 2.48, 0.44, 1)  # Front bumper
    b.box(6.4, 1.25, 2.55, 1.3, 0.08, 0.85, 2)  # Side windows
    b.box(6.4, -1.25, 2.55, 1.3, 0.08, 0.85, 2)
    # Chassis frame rail between cab and trailer
    b.box(4.6, 0, 0.92, 2.6, 1.1, 0.35, 1)
    # Wheels (2 tractor axles + 3 trailer axles)
    for wx in (-6.6, -5.25, -3.9, 4.6, 6.75):
        for wy in (-1.12, 1.12):
            b.cylinder(wx, wy, 0.52, 0.52, 0.52, 0.34, 16, 7, rot_x=90.0)
            b.cylinder(wx, wy + (0.04 if wy > 0 else -0.04), 0.52, 0.28, 0.28, 0.30, 12, 0, rot_x=90.0)
    b.export()


def build_hospitality_tent():
    """Twin-peak tension-membrane paddock hospitality marquee (12 x 12 x 5.2 m)."""
    b = Builder("SM_HospitalityTent")
    # Timber/concrete deck platform
    b.box(0, 0, 0.14, 12.6, 12.6, 0.28, 3)
    # Corner & mid perimeter steel posts
    for px in (-5.8, 0.0, 5.8):
        for py in (-5.8, 5.8):
            b.cylinder(px, py, 1.55, 0.09, 0.09, 2.85, 10, 1)
    for py in (-5.8, 0.0, 5.8):
        for px in (-5.8, 5.8):
            b.cylinder(px, py, 1.55, 0.09, 0.09, 2.85, 10, 1)
    # Perimeter eaves fascia & partial glazed side panels
    b.box(0, 5.8, 2.95, 11.8, 0.16, 0.34, 6)
    b.box(0, -5.8, 2.95, 11.8, 0.16, 0.34, 6)
    b.box(5.8, 0, 2.95, 0.16, 11.8, 0.34, 6)
    b.box(-5.8, 0, 2.95, 0.16, 11.8, 0.34, 6)
    b.box(-5.78, 0, 1.55, 0.10, 11.2, 2.6, 2)
    b.box(0, -5.78, 1.55, 11.2, 0.10, 2.6, 2)
    # Sculpted curved canopy pyramid (subdivided 8x8 tension membrane)
    n = 8
    verts = []
    for iy in range(n + 1):
        row = []
        v = (iy / n) * 2.0 - 1.0
        for ix in range(n + 1):
            u = (ix / n) * 2.0 - 1.0
            x = u * 6.05
            y = v * 6.05
            r = math.hypot(u, v)
            # Catenary swoop to central peak
            z = 2.95 + 2.35 * max(0.0, 1.0 - r * 0.72) ** 1.75
            # Slight corner uplift
            z += 0.12 * (u * u * v * v)
            row.append((x, y, z))
        verts.append(row)
    for iy in range(n):
        for ix in range(n):
            b.prism_quad(
                verts[iy][ix], verts[iy][ix + 1], verts[iy + 1][ix + 1], verts[iy + 1][ix],
                0.08, 6,
            )
    # Top finial mast
    b.cylinder(0, 0, 5.55, 0.06, 0.03, 0.9, 8, 1)
    b.export()


def build_timing_tower():
    """Iconic 24 m motorsport timing & broadcast tower with observation deck & LED strips."""
    b = Builder("SM_TimingTower")
    # Heavy concrete base plinth
    b.box(0, 0, 0.7, 6.4, 6.4, 1.4, 3)
    # Main tapered architectural shaft (dark steel + light cladding fins)
    b.box(0, 0, 11.5, 4.0, 4.0, 20.6, 1)
    b.box(0, 0, 11.5, 4.35, 1.2, 20.4, 0)
    b.box(0, 0, 11.5, 1.2, 4.35, 20.4, 0)
    # Vertical LED leaderboard display panels on all 4 sides
    for rot in (0.0, 90.0, 180.0, 270.0):
        ang = math.radians(rot)
        b.box(math.cos(ang) * 2.08, math.sin(ang) * 2.08, 11.2, 0.14, 1.85, 14.5, 8, rot_z=rot)
        b.box(math.cos(ang) * 2.12, math.sin(ang) * 2.12, 18.8, 0.18, 2.25, 0.55, 4, rot_z=rot)
    # Upper cantilevered Race Control / VIP glass observation deck
    b.box(0, 0, 20.2, 7.6, 7.6, 0.55, 1)
    b.box(0, 0, 21.8, 7.0, 7.0, 2.75, 2)
    for px in (-3.45, 0.0, 3.45):
        for py in (-3.45, 3.45):
            b.box(px, py, 21.8, 0.22, 0.22, 2.9, 1)
    b.box(0, 0, 23.45, 8.2, 8.2, 0.60, 0)
    b.box(0, 0, 23.45, 8.35, 8.35, 0.20, 4)
    # Broadcast comms antenna spire
    b.cylinder(0, 0, 26.2, 0.16, 0.04, 5.2, 10, 1)
    b.cylinder(1.5, 1.2, 24.4, 0.65, 0.10, 0.45, 12, 0, rot_x=35.0)
    b.export()


def build_big_screen():
    """Giant trackside broadcast LED jumbotron on twin steel truss pylons (11 x 2.5 x 10.5 m)."""
    b = Builder("SM_BigScreen")
    # Concrete base pads
    b.box(-3.6, 0, 0.35, 2.2, 2.6, 0.7, 3)
    b.box(3.6, 0, 0.35, 2.2, 2.6, 0.7, 3)
    # Twin vertical steel support columns + cross-bracing
    b.box(-3.6, 0, 4.4, 0.55, 0.55, 7.8, 1)
    b.box(3.6, 0, 4.4, 0.55, 0.55, 7.8, 1)
    b.box(0, 0, 2.8, 7.0, 0.28, 0.28, 1)
    b.box(0, 0, 4.8, 7.0, 0.28, 0.28, 1)
    b.box(-1.8, 0, 3.8, 0.18, 0.18, 4.0, 1, rot_y=60.0)
    b.box(1.8, 0, 3.8, 0.18, 0.18, 4.0, 1, rot_y=-60.0)
    # Heavy LED cabinet & weather hood
    b.box(0, 0.15, 7.8, 11.4, 1.15, 6.2, 1)
    b.box(0, 0.76, 7.8, 10.6, 0.12, 5.4, 8)  # Display screen surface
    b.box(0, 0.92, 10.95, 11.5, 0.75, 0.22, 4)  # Top crimson header trim
    b.box(0, 0.92, 4.65, 11.5, 0.55, 0.22, 0)   # Bottom silver trim
    b.export()


def build_spectator_stand():
    """Covered 14-tier motorsport spectator grandstand (36 x 13 x 11.5 m)."""
    b = Builder("SM_SpectatorStand")
    # Concrete foundation & rear concourse wall
    b.box(0, 0, 0.25, 36.8, 13.6, 0.5, 3)
    b.box(0, -6.2, 4.6, 36.2, 0.45, 8.4, 0)
    # 14 stepped seating tiers
    tiers = 14
    for i in range(tiers):
        y = 5.4 - i * 0.78
        z = 0.85 + i * 0.46
        # Concrete step
        b.box(0, y, z * 0.5 + 0.25, 36.0, 0.80, z, 3)
        # Navy seating bank split into 3 blocks with concrete aisles
        for bx in (-11.6, 0.0, 11.6):
            b.box(bx, y + 0.08, z + 0.30, 10.4, 0.45, 0.42, 5)
    # Front safety wall & handrail
    b.box(0, 6.1, 1.15, 36.2, 0.22, 1.4, 3)
    b.box(0, 6.1, 1.92, 36.2, 0.26, 0.14, 4)
    # Side windbreak cladding panels
    for sx in (-18.15, 18.15):
        b.box(sx, -1.0, 4.8, 0.30, 11.4, 8.6, 0)
    # Steel portal frame columns along back & cantilevered roof trusses
    for i in range(7):
        x = -17.4 + i * 5.8
        b.box(x, -6.35, 5.7, 0.42, 0.48, 11.0, 1)
        # Cantilever roof beam reaching over seating
        b.box(x, 0.4, 10.9, 0.32, 14.8, 0.52, 1, rot_x=-7.0)
    # Corrugated architectural steel canopy roof + fascia
    b.box(0, 0.6, 11.3, 37.6, 15.6, 0.28, 0, rot_x=-7.0)
    b.box(0, 8.2, 10.3, 37.8, 0.28, 0.55, 4)
    b.export()


def build_marshal_post():
    """Trackside marshal observation shelter & flag stand (3.6 x 2.4 x 3.2 m)."""
    b = Builder("SM_MarshalPost")
    b.box(0, 0, 0.12, 3.8, 2.6, 0.24, 3)
    b.box(0, -1.05, 1.45, 3.5, 0.16, 2.5, 0)
    b.box(-1.68, 0, 1.45, 0.16, 2.2, 2.5, 0)
    b.box(1.68, 0, 1.45, 0.16, 2.2, 2.5, 0)
    # Front safety waist barrier + orange accent bar
    b.box(0, 1.05, 0.65, 3.5, 0.16, 1.0, 1)
    b.box(0, 1.12, 1.18, 3.55, 0.20, 0.16, 4)
    # Pitched canopy roof
    b.box(0, 0.15, 2.85, 4.1, 3.0, 0.18, 1, rot_x=6.0)
    # Flagpole & marshal safety mast
    b.cylinder(1.85, 1.05, 2.4, 0.04, 0.025, 4.6, 8, 1)
    b.export()


def build_light_mast():
    """22 m paddock/pit floodlight tower."""
    b = Builder("SM_LightMast")
    b.box(0, 0, 0.45, 1.4, 1.4, 0.9, 3)
    b.cylinder(0, 0, 11.2, 0.34, 0.14, 21.4, 10, 1)
    # Top angled headframe with floodlight banks
    b.box(0, 0.5, 21.8, 3.6, 0.35, 1.35, 1, rot_x=22.0)
    for lx in (-1.2, -0.4, 0.4, 1.2):
        b.box(lx, 0.72, 22.1, 0.55, 0.22, 0.42, 8, rot_x=22.0)
        b.box(lx, 0.82, 21.45, 0.55, 0.22, 0.42, 8, rot_x=22.0)
    b.export()


def main():
    build_pavilion()
    build_team_garage()
    build_transporter()
    build_hospitality_tent()
    build_timing_tower()
    build_big_screen()
    build_spectator_stand()
    build_marshal_post()
    build_light_mast()
    print("All Silverstone infield 3D meshes built successfully.")


main()

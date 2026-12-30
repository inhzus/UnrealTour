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
    "Cladding",       # 0: architectural light-slate aluminum/composite
    "DarkSteel",      # 1: structural graphite steel & frames
    "Glass",          # 2: dark reflective architectural glazing
    "Concrete",       # 3: architectural concrete plinths & terracing
    "Accent",         # 4: Silverstone motorsport red/amber fascia trim
    "Seating",        # 5: deep navy-blue seating & livery panels
    "Canopy",         # 6: tension-membrane white fabric
    "Rubber",         # 7: dark rubber wheels & shadow recesses
    "Screen",         # 8: subtle LED broadcast display panel
    "TrimWeathered",  # 9: Track 3.1 2K TrimSheet v2 architectural fascia/soffit/louver bands
]


class Builder:
    def __init__(self, name):
        self.name = name
        self.bm = bmesh.new()

    def _assign_mat(self, faces, mat_idx):
        for f in faces:
            f.material_index = mat_idx

    def box(self, cx, cy, cz, sx, sy, sz, mat_idx, rot_x=0.0, rot_y=0.0, rot_z=0.0, bevel=0.0):
        mat = (
            Matrix.Translation((cx, cy, cz))
            @ Matrix.Rotation(math.radians(rot_z), 4, "Z")
            @ Matrix.Rotation(math.radians(rot_y), 4, "Y")
            @ Matrix.Rotation(math.radians(rot_x), 4, "X")
            @ Matrix.Diagonal((sx, sy, sz, 1.0))
        )
        res = bmesh.ops.create_cube(self.bm, size=1.0, matrix=mat)
        verts = set(res["verts"])
        if bevel > 0.0:
            edges = [e for e in self.bm.edges if all(v in verts for v in e.verts)]
            bv = min(bevel, min(sx, sy, sz) * 0.22)
            bres = bmesh.ops.bevel(
                self.bm, geom=edges, offset=bv, offset_type="OFFSET",
                segments=1, profile=0.5, affect="EDGES", clamp_overlap=True,
            )
            verts.update(bres.get("verts", []))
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

    def beam(self, a, b, radius, segs, mat_idx):
        """3D cylindrical steel strut/truss web from point a to point b."""
        va, vb = Vector(a), Vector(b)
        d = vb - va
        ln = d.length
        if ln < 1e-4:
            return
        mid = (va + vb) * 0.5
        quat = Vector((0.0, 0.0, 1.0)).rotation_difference(d.normalized())
        mat = Matrix.Translation(mid) @ quat.to_matrix().to_4x4()
        res = bmesh.ops.create_cone(
            self.bm, cap_ends=True, cap_tris=False, segments=segs,
            radius1=radius, radius2=radius, depth=ln, matrix=mat,
        )
        verts = set(res["verts"])
        faces = [f for f in self.bm.faces if all(v in verts for v in f.verts)]
        self._assign_mat(faces, mat_idx)

    def beveled_pillar(self, cx, cy, z0, z1, sx, sy, mat_idx):
        """Chamfered 8-sided architectural pillar with base shoe & capital flange."""
        h = z1 - z0
        cz = 0.5 * (z0 + z1)
        self.cylinder(cx, cy, cz, max(sx, sy) * 0.52, max(sx, sy) * 0.52, h, 8, mat_idx, rot_z=22.5)
        self.box(cx, cy, z0 + 0.14, sx * 1.24, sy * 1.24, 0.28, mat_idx)
        self.box(cx, cy, z1 - 0.12, sx * 1.20, sy * 1.20, 0.24, mat_idx)

    def handrail(self, a, b, height, mat_idx, post_step=1.8):
        va, vb = Vector(a), Vector(b)
        ln = (vb - va).length
        if ln < 0.1:
            return
        self.beam((va.x, va.y, va.z + height), (vb.x, vb.y, vb.z + height), 0.028, 6, mat_idx)
        self.beam((va.x, va.y, va.z + height * 0.52), (vb.x, vb.y, vb.z + height * 0.52), 0.020, 6, mat_idx)
        steps = max(1, int(round(ln / post_step)))
        for i in range(steps + 1):
            p = va.lerp(vb, i / float(steps))
            self.beam((p.x, p.y, p.z), (p.x, p.y, p.z + height), 0.022, 6, mat_idx)

    def hvac_unit(self, cx, cy, z_base, sx, sy, sz, body_mat, trim_mat):
        self.box(cx, cy, z_base + sz * 0.5, sx, sy, sz, body_mat)
        self.box(cx, cy, z_base + sz + 0.05, sx * 1.04, sy * 1.04, 0.08, trim_mat)
        # Dual top fan exhaust cowlings & side intake louver ribs
        for fx in (-sx * 0.24, sx * 0.24):
            self.cylinder(cx + fx, cy, z_base + sz + 0.18, min(sx, sy) * 0.20, min(sx, sy) * 0.18, 0.20, 12, trim_mat)
        for rz in (0.28, 0.52, 0.76):
            self.box(cx, cy + sy * 0.51, z_base + sz * rz, sx * 0.78, 0.05, 0.06, trim_mat)
            self.box(cx, cy - sy * 0.51, z_base + sz * rz, sx * 0.78, 0.05, 0.06, trim_mat)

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

        # Box-projected world-scale UVs (1 UV unit = 2 m), with TrimWeathered (slot 9) mapped
        # cleanly onto Track 3.1 TrimSheet v2 folded_aluminum (V=0.75..0.825) / acoustic_soffit (V=0.67..0.745)
        uv_layer = mesh.uv_layers.new(name="UVMap")
        for poly in mesh.polygons:
            n = poly.normal
            ax, ay, az = abs(n.x), abs(n.y), abs(n.z)
            if poly.material_index == 9:
                v_lo, v_hi = (0.675, 0.745) if az >= 0.7 else (0.755, 0.825)
                zs = [mesh.vertices[mesh.loops[li].vertex_index].co.z for li in poly.loop_indices]
                ys = [mesh.vertices[mesh.loops[li].vertex_index].co.y for li in poly.loop_indices]
                zmin, zmax = min(zs), max(zs)
                ymin, ymax = min(ys), max(ys)
                for li in poly.loop_indices:
                    co = mesh.vertices[mesh.loops[li].vertex_index].co
                    u = (co.x * 0.35) if ax < 0.7 else (co.y * 0.35)
                    t = ((co.y - ymin) / max(1e-4, ymax - ymin)) if az >= 0.7 else ((co.z - zmin) / max(1e-4, zmax - zmin))
                    uv_layer.data[li].uv = (u, v_lo + (v_hi - v_lo) * t)
                continue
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
    # Dramatic cantilevered Wing-style swept roof canopy (beveled + TrimSheet v2 fascia & acoustic soffit)
    b.box(0, 1.4, 8.65, 41.6, 19.2, 0.55, 0, rot_x=3.5, bevel=0.06)
    b.box(0, 10.8, 8.15, 41.8, 0.55, 0.68, 4, bevel=0.05)  # Signature crimson fascia edge
    b.box(0, 11.12, 8.58, 41.8, 0.14, 0.42, 9, bevel=0.03)  # TrimSheet v2 folded aluminum crown
    b.box(0, 5.2, 8.20, 41.2, 11.2, 0.08, 9, rot_x=3.5)     # TrimSheet v2 acoustic soffit underside
    b.box(0, -8.0, 9.20, 41.6, 0.45, 0.55, 1, bevel=0.04)
    # Angled diagonal steel V-struts supporting front roof overhang
    for x in (-15.0, -5.0, 5.0, 15.0):
        b.box(x - 0.8, 7.9, 6.8, 0.22, 0.22, 3.4, 1, rot_y=22.0, rot_x=-14.0)
        b.box(x + 0.8, 7.9, 6.8, 0.22, 0.22, 3.4, 1, rot_y=-22.0, rot_x=-14.0)
    # Rooftop HVAC chiller units, perimeter safety handrail & telemetry comms mast
    b.hvac_unit(-9.0, -2.5, 9.05, 4.4, 2.6, 1.15, 0, 1)
    b.hvac_unit( 8.0, -2.5, 9.05, 3.8, 2.4, 1.05, 0, 1)
    b.hvac_unit( 0.0, -3.5, 9.05, 4.6, 2.2, 0.85, 0, 1)
    b.handrail((-19.5, -7.2, 9.25), (+19.5, -7.2, 9.25), 1.05, 1, 2.4)
    b.cylinder(14.5, -5.2, 11.4, 0.07, 0.03, 4.4, 8, 1)
    b.cylinder(14.5, -5.2, 12.6, 0.48, 0.08, 0.35, 12, 0, rot_x=38.0)
    # Rear service facade: recessed doors, canopy awning & exterior steel fire-escape staircase
    for rx in (-12.0, -4.0, +4.0, +12.0):
        b.box(rx, -7.06, 1.9, 3.2, 0.24, 3.4, 1)
        b.box(rx, -7.14, 1.8, 2.8, 0.10, 3.1, 7)
    b.box(0, -8.2, 3.85, 33.5, 2.2, 0.18, 1, rot_x=-5.0)
    b.box(0, -7.12, 6.2, 31.5, 0.24, 2.1, 2)
    for mx in range(-7, 8):
        b.box(mx * 2.2, -7.24, 6.2, 0.14, 0.20, 2.2, 1)
    b.export()


def build_team_garage():
    """Six-bay paddock support garage / scrutineering block (32 x 13 x 6.2 m) — Wave 2B detailed."""
    b = Builder("SM_TeamGarage")
    b.box(0, 0, 0.15, 33.4, 14.4, 0.3, 3)
    b.box(0, -0.45, 3.1, 32.0, 11.5, 5.6, 0)
    # Dark roof parapet & motorsport accent stripe + TrimSheet v2 fascia + safety roof handrail
    b.box(0, 0, 6.05, 32.6, 13.0, 0.42, 1, bevel=0.05)
    b.box(0, 6.52, 6.05, 32.6, 0.10, 0.40, 9, bevel=0.02)
    b.box(0, 6.45, 5.45, 32.3, 0.18, 0.35, 4, bevel=0.03)
    b.handrail((-15.8, -6.1, 6.26), (+15.8, -6.1, 6.26), 1.0, 1, 2.4)
    # Cantilevered front pit-box awning with diagonal steel tie-rods
    b.box(0, 7.6, 4.95, 32.4, 2.8, 0.22, 1, rot_x=4.0)
    for sx in (-15.0, -10.0, -5.0, 0.0, 5.0, 10.0, 15.0):
        b.beam((sx, 6.2, 5.9), (sx, 8.6, 5.05), 0.045, 6, 1)
    # 6 deeper recessed garage roller-shutter bays with beveled divider piers
    for i in range(6):
        x = -12.5 + i * 5.0
        # Recessed inner shadow pocket (1.1 m deep) + lintel + roller slats
        b.box(x, 5.80, 2.2, 3.9, 0.95, 3.8, 1)
        b.box(x, 5.48, 2.1, 3.55, 0.14, 3.55, 7)
        for s in range(6):
            b.box(x, 5.56, 0.65 + s * 0.56, 3.50, 0.06, 0.07, 1)
        # Beveled concrete/steel bay pillar & overhead lamp box
        b.beveled_pillar(x - 2.45, 6.22, 0.3, 5.1, 0.44, 0.44, 1)
        b.box(x, 7.8, 4.82, 1.6, 0.25, 0.12, 8)
    b.beveled_pillar(15.0, 6.22, 0.3, 5.1, 0.44, 0.44, 1)
    # Rear upper clerestory strip windows with mullions, service doors & rooftop HVAC units
    b.box(0, -6.24, 4.7, 29.0, 0.18, 1.0, 2)
    for mx in range(-14, 15, 2):
        b.box(float(mx), -6.34, 4.7, 0.12, 0.16, 1.05, 1)
    for rx in (-10.0, 0.0, +10.0):
        b.box(rx, -6.24, 1.4, 2.2, 0.18, 2.4, 1)
        b.box(rx, -6.85, 2.75, 2.6, 1.2, 0.12, 1, rot_x=-6.0)
    for x in (-10.0, -3.5, 3.5, 10.0):
        b.hvac_unit(x, -1.5, 6.25, 2.0, 1.8, 0.80, 0, 1)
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
    # Upper cantilevered Race Control / VIP glass observation deck (beveled + TrimSheet v2 crown)
    b.box(0, 0, 20.2, 7.6, 7.6, 0.55, 1, bevel=0.06)
    b.box(0, 0, 21.8, 7.0, 7.0, 2.75, 2)
    for px in (-3.45, 0.0, 3.45):
        for py in (-3.45, 3.45):
            b.box(px, py, 21.8, 0.22, 0.22, 2.9, 1, bevel=0.03)
    b.box(0, 0, 23.45, 8.2, 8.2, 0.60, 0, bevel=0.06)
    b.box(0, 0, 23.45, 8.35, 8.35, 0.20, 4, bevel=0.03)
    b.box(0, 0, 23.80, 8.28, 8.28, 0.24, 9, bevel=0.03)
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
    """Covered 14-tier motorsport spectator grandstand (36 x 13 x 11.5 m) — Wave 2B detailed:
    beveled structural pillars, open diagonal steel roof truss webbing, stepped concrete aisle
    staircases, tubular safety handrails, under-canopy spotlights & rooftop comms."""
    b = Builder("SM_SpectatorStand")
    # Concrete foundation & rear concourse wall with rear access doors & clerestory glazing
    b.box(0, 0, 0.25, 36.8, 13.6, 0.5, 3)
    b.box(0, -6.2, 4.6, 36.2, 0.45, 8.4, 0)
    b.box(0, -6.48, 7.0, 33.4, 0.16, 1.5, 2)
    for rx in (-12.0, 0.0, +12.0):
        b.box(rx, -6.48, 1.5, 2.4, 0.16, 2.5, 1)
    # 14 stepped seating tiers + 2 stepped concrete aisle staircases (X = -5.8, +5.8)
    tiers = 14
    for i in range(tiers):
        y = 5.4 - i * 0.78
        z = 0.85 + i * 0.46
        # Concrete step
        b.box(0, y, z * 0.5 + 0.25, 36.0, 0.80, z, 3)
        # Stepped intermediate concrete stair treads in both aisles
        for ax in (-5.8, +5.8):
            b.box(ax, y + 0.20, z + 0.12, 1.35, 0.38, 0.22, 3)
            b.box(ax, y - 0.19, z + 0.34, 1.35, 0.38, 0.22, 3)
        # Navy seating banks with backrest ledges
        for bx in (-11.6, 0.0, 11.6):
            b.box(bx, y + 0.08, z + 0.22, 10.2, 0.42, 0.18, 5)
            b.box(bx, y - 0.14, z + 0.44, 10.2, 0.10, 0.34, 5)
    # Front safety wall & tubular handrail + center aisle handrails
    b.box(0, 6.1, 1.15, 36.2, 0.22, 1.4, 3)
    b.box(0, 6.1, 1.92, 36.2, 0.26, 0.14, 4)
    b.handrail((-18.0, 6.1, 1.98), (+18.0, 6.1, 1.98), 0.72, 1, 2.4)
    for ax in (-5.8, +5.8):
        b.handrail((ax, 5.5, 1.1), (ax, 5.4 - 13 * 0.78, 0.85 + 13 * 0.46 + 0.45), 0.92, 1, 2.0)
    # Side windbreak cladding panels with glazed upper corner vision panels
    for sx in (-18.15, 18.15):
        b.box(sx, -1.0, 4.8, 0.30, 11.4, 8.6, 0)
        b.box(sx, 2.8, 7.6, 0.12, 3.8, 2.6, 2)
    # Beveled steel portal columns along back & OPEN DIAGONAL STEEL ROOF TRUSS WEBBING!
    rad = math.radians(-7.0)
    for i in range(7):
        x = -17.4 + i * 5.8
        b.beveled_pillar(x, -6.35, 0.4, 11.2, 0.48, 0.52, 1)
        # Top & bottom chords of open Warren cantilevered roof truss (Y: -6.4 -> +7.8)
        y_start, y_end = -6.4, 7.8
        n_bays = 7
        for j in range(n_bays):
            t0 = j / float(n_bays)
            t1 = (j + 1) / float(n_bays)
            y0 = y_start + (y_end - y_start) * t0
            y1 = y_start + (y_end - y_start) * t1
            # Roof slopes slightly downward toward front (+Y) at -7 deg
            zt0 = 11.75 + (y0 - 0.6) * math.tan(rad)
            zt1 = 11.75 + (y1 - 0.6) * math.tan(rad)
            # Truss deepens at rear support and tapers gracefully toward front overhang
            d0 = 1.25 * (1.0 - 0.52 * t0)
            d1 = 1.25 * (1.0 - 0.52 * t1)
            zb0, zb1 = zt0 - d0, zt1 - d1
            b.beam((x, y0, zt0), (x, y1, zt1), 0.11, 6, 1)
            b.beam((x, y0, zb0), (x, y1, zb1), 0.10, 6, 1)
            b.beam((x, y0, zb0), (x, y0, zt0), 0.065, 6, 1)
            # Alternating diagonal steel web brace
            if j % 2 == 0:
                b.beam((x, y0, zb0), (x, y1, zt1), 0.065, 6, 1)
            else:
                b.beam((x, y0, zt0), (x, y1, zb1), 0.065, 6, 1)
        # Rear diagonal knee strut tying column to truss bottom chord
        b.beam((x, -6.35, 8.2), (x, -3.2, 10.85), 0.095, 6, 1)
        # Under-canopy stadium spotlight housing at front overhang
        b.box(x, 6.6, 9.75, 0.72, 0.36, 0.28, 1, rot_x=24.0)
        b.box(x, 6.72, 9.66, 0.58, 0.08, 0.18, 8, rot_x=24.0)
    # Longitudinal steel roof purlins tying truss bays together
    for py in (-4.2, -0.8, +2.6, +6.0):
        pz = 11.82 + (py - 0.6) * math.tan(rad)
        b.beam((-17.6, py, pz), (+17.6, py, pz), 0.07, 6, 1)
    # Corrugated architectural steel canopy roof + TrimSheet v2 fascia/soffit + rooftop comms/HVAC
    b.box(0, 0.6, 11.95, 37.6, 15.6, 0.26, 0, rot_x=-7.0, bevel=0.04)
    b.box(0, 0.6, 11.78, 37.2, 15.0, 0.08, 9, rot_x=-7.0)
    b.box(0, 8.2, 10.95, 37.8, 0.28, 0.55, 4, bevel=0.04)
    b.box(0, 8.38, 11.24, 37.8, 0.12, 0.34, 9, bevel=0.02)
    b.hvac_unit(-11.0, -5.2, 12.6, 2.8, 1.8, 0.85, 0, 1)
    b.hvac_unit(+11.0, -5.2, 12.6, 2.8, 1.8, 0.85, 0, 1)
    b.cylinder(0.0, -5.6, 14.5, 0.06, 0.025, 3.8, 8, 1)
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

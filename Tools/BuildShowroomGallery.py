"""Blender 5.3 background script: generate a luminous GT7 Brand Central / Porsche
Museum glass-atrium architectural gallery static mesh for the Vehicle Showroom.

Run from the repository root:
  & 'C:\\Program Files\\Blender Foundation\\Blender 5.3\\blender.exe' `
      -b --factory-startup --python-exit-code 1 -P Tools/BuildShowroomGallery.py

Outputs Saved/ShowroomGallery/SM_ShowroomGallery.fbx (metre scale, Z-up, floor at Z=0):
  Slot 0: GalleryFloor     Satin polished architectural concrete gallery floor (R = 26 m)
  Slot 1: ConcreteArch     Luminous warm pale-limestone architectural piers, low plinth & roof
  Slot 2: BrushedMetal     Anodized satin-aluminum mullions, ceiling rails & turntable ring
  Slot 3: SoftboxLight     Suspended overhead linear automotive studio softbox light banks
  Slot 4: FrostedGlass     Luminous recessed architectural cove & upper frosted frieze
"""
import math
from pathlib import Path

import bpy
import bmesh
from mathutils import Matrix

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "Saved" / "ShowroomGallery"
OUT.mkdir(parents=True, exist_ok=True)

MAT_SLOTS = [
    "GalleryFloor",   # 0: satin polished architectural concrete floor
    "ConcreteArch",   # 1: luminous warm pale-limestone architectural concrete
    "BrushedMetal",   # 2: satin brushed aluminum trim, mullions & turntable ring
    "SoftboxLight",   # 3: glowing overhead linear automotive studio light banks
    "FrostedGlass",   # 4: luminous recessed cove strip & architectural frosted frieze
]


class GalleryBuilder:
    def __init__(self):
        self.bm = bmesh.new()

    def _assign(self, res, mat_idx):
        verts = set(res["verts"])
        for f in self.bm.faces:
            if all(v in verts for v in f.verts):
                f.material_index = mat_idx

    def box(self, cx, cy, cz, sx, sy, sz, mat_idx, rx=0.0, ry=0.0, rz=0.0):
        mat = (
            Matrix.Translation((cx, cy, cz))
            @ Matrix.Rotation(math.radians(rz), 4, "Z")
            @ Matrix.Rotation(math.radians(ry), 4, "Y")
            @ Matrix.Rotation(math.radians(rx), 4, "X")
            @ Matrix.Diagonal((sx, sy, sz, 1.0))
        )
        res = bmesh.ops.create_cube(self.bm, size=1.0, matrix=mat)
        self._assign(res, mat_idx)

    def cylinder(self, cx, cy, cz, r1, r2, depth, segs, mat_idx):
        mat = Matrix.Translation((cx, cy, cz))
        res = bmesh.ops.create_cone(
            self.bm, cap_ends=True, cap_tris=False, segments=segs,
            radius1=r1, radius2=r2, depth=depth, matrix=mat,
        )
        self._assign(res, mat_idx)

    def ring_wall(self, r_inner, r_outer, z0, z1, segs, mat_idx, a_start=0.0, a_end=360.0):
        """Creates a clean curved architectural annular wall / ring segment."""
        closed = abs((a_end - a_start) - 360.0) < 1e-3
        steps = segs
        ring_v = []
        count = steps if closed else steps + 1
        for i in range(count):
            a = math.radians(a_start + (a_end - a_start) * i / steps)
            ca, sa = math.cos(a), math.sin(a)
            p_in_lo = self.bm.verts.new((ca * r_inner, sa * r_inner, z0))
            p_out_lo = self.bm.verts.new((ca * r_outer, sa * r_outer, z0))
            p_out_hi = self.bm.verts.new((ca * r_outer, sa * r_outer, z1))
            p_in_hi = self.bm.verts.new((ca * r_inner, sa * r_inner, z1))
            ring_v.append((p_in_lo, p_out_lo, p_out_hi, p_in_hi))
        n = len(ring_v)
        seg_count = n if closed else n - 1
        for i in range(seg_count):
            a = ring_v[i]
            b = ring_v[(i + 1) % n]
            for q in (
                (a[0], b[0], b[3], a[3]),  # inner face
                (b[1], a[1], a[2], b[2]),  # outer face
                (a[3], b[3], b[2], a[2]),  # top face
                (b[0], a[0], a[1], b[1]),  # bottom face
            ):
                try:
                    f = self.bm.faces.new(q)
                    f.material_index = mat_idx
                except ValueError:
                    pass
        if not closed and n >= 2:
            for q in ((ring_v[0][0], ring_v[0][3], ring_v[0][2], ring_v[0][1]),
                      (ring_v[-1][1], ring_v[-1][2], ring_v[-1][3], ring_v[-1][0])):
                try:
                    f = self.bm.faces.new(q)
                    f.material_index = mat_idx
                except ValueError:
                    pass

    def build_and_export(self):
        bpy.ops.wm.read_factory_settings(use_empty=True)

        # 1) Expansive satin polished architectural concrete floor (R = 26 m, top at Z = 0.0)
        self.cylinder(0, 0, -0.25, 26.0, 26.0, 0.50, 96, 0)
        # Ultra-clean flush brushed-aluminum turntable trim ring (R = 3.25 m)
        self.ring_wall(3.22, 3.29, -0.01, 0.008, 96, 2)
        # Outer sunlit architectural stone terrace extending cleanly toward the horizon
        # (low flush curb, NO tall dark parapet blocking the sky/horizon behind the car!)
        self.ring_wall(16.2, 30.0, -0.25, 0.14, 96, 1)
        self.ring_wall(29.2, 29.8, 0.14, 0.36, 96, 1)

        # 2) Airy GT7 Brand Central / Porsche Museum Glass-Atrium Colonnade (R = 15.8 m)
        # Low, sleek knee-high pale-stone perimeter plinth (Z = 0.0..0.38 m) so it NEVER
        # cuts across the car's rear wing or roofline, topped with a recessed warm-luminous
        # architectural LED cove strip that softly lifts the gallery horizon!
        self.ring_wall(15.45, 16.25, 0.0, 0.34, 96, 1)
        self.ring_wall(15.42, 16.28, 0.34, 0.40, 96, 2)
        # Soft luminous floor-wash cove strip tucked cleanly along the inner plinth toe
        self.ring_wall(15.38, 15.46, 0.04, 0.24, 96, 4)

        # Wide, serene panoramic gallery bays: 12 graceful pale-limestone architectural
        # columns spaced 30 degrees apart (over 8 m wide open panoramic glass bays!) so
        # the backdrop feels monumental, bright, and calm — NEVER busy jail-bar stripes!
        num_piers = 12
        for i in range(num_piers):
            # Offset by +15 deg so a wide panoramic sunlit bay sits cleanly behind the car
            ang = i * (360.0 / num_piers) + 15.0
            rad = math.radians(ang)
            r = 15.85
            px, py = math.cos(rad) * r, math.sin(rad) * r
            # Slender sculptural light-limestone architectural column (0.72 m deep x 0.42 m wide)
            self.box(px, py, 3.45, 0.72, 0.42, 6.20, 1, rz=ang)
            # Subtle brushed-aluminum base collar & capital reveal
            self.box(px, py, 0.46, 0.78, 0.48, 0.12, 2, rz=ang)
            self.box(px, py, 6.32, 0.78, 0.48, 0.12, 2, rz=ang)

            # Single whisper-thin satin-aluminum glass mullion centered in each wide bay
            mid_ang = ang + (180.0 / num_piers)
            mid_rad = math.radians(mid_ang)
            mx, my = math.cos(mid_rad) * 15.85, math.sin(mid_rad) * 15.85
            self.box(mx, my, 3.45, 0.06, 0.06, 5.95, 2, rz=mid_ang)

        # Clean horizontal satin-aluminum glazing transoms high above the car (Z = 4.95 m, 6.42 m)
        self.ring_wall(15.78, 15.92, 4.92, 5.02, 96, 2)
        self.ring_wall(15.55, 16.15, 6.38, 6.52, 96, 2)

        # Luminous frosted architectural clerestory frieze along upper crown (Z = 5.04..6.36 m)
        self.ring_wall(15.82, 15.90, 5.04, 6.36, 96, 4)

        # 3) Wide-Open Daylight Atrium Cantilevered Perimeter Roof Canopy (R = 12.6..17.6 m)
        # Opening the central skylight to 25.2 m diameter allows golden afternoon sun to pour
        # cleanly across the car, the satin concrete floor, and the pale limestone columns!
        self.ring_wall(12.6, 17.6, 6.52, 7.16, 96, 1)
        self.ring_wall(12.48, 12.68, 6.44, 7.22, 96, 2)  # Inner skylight brushed-aluminum curb
        self.ring_wall(17.52, 17.75, 6.46, 7.22, 96, 2)  # Outer fascia trim

        # 4) Iconic GT7 / Porsche Studio Suspended Overhead Linear Softbox Light Rig (Z = 4.95 m)
        # Above the 30-deg telephoto camera frustum so it stays cleanly out of frame while
        # painting crisp elongated studio highlight ribbons down the hood, roof, glass & doors!
        rig_z = 4.95
        self.box(0.0, 0.0, rig_z + 0.24, 9.6, 0.12, 0.12, 2)
        for sx in (-3.8, 0.0, 3.8):
            self.box(sx, 0.0, rig_z + 0.24, 0.12, 5.4, 0.12, 2)
        # 5 parallel glowing linear studio softbox diffusers spanning over the car
        for sy in (-2.4, -1.2, 0.0, 1.2, 2.4):
            self.box(0.0, sy, rig_z + 0.11, 8.8, 0.48, 0.12, 2)
            self.box(0.0, sy, rig_z + 0.01, 8.6, 0.42, 0.05, 3)

        # High-mounted angled flank linear reflection strips (Z = 4.25 m, R = 8.4 m) — outside
        # the telephoto backdrop view while drawing silky horizontal light ribbons across the
        # curved metallic side doors and rear haunches!
        for ang_deg in (0.0, 90.0, 180.0, 270.0):
            rad = math.radians(ang_deg)
            rx, ry = math.cos(rad) * 8.4, math.sin(rad) * 8.4
            self.box(rx, ry, 4.30, 0.16, 6.6, 0.62, 2, ry=32.0, rz=ang_deg)
            self.box(rx * 0.985, ry * 0.985, 4.26, 0.07, 6.3, 0.50, 3, ry=32.0, rz=ang_deg)

        bmesh.ops.recalc_face_normals(self.bm, faces=self.bm.faces)
        mesh = bpy.data.meshes.new("SM_ShowroomGallery")
        self.bm.to_mesh(mesh)
        self.bm.free()

        for mname in MAT_SLOTS:
            mesh.materials.append(bpy.data.materials.new(mname))

        # World-scale box-projected UVs (1 UV unit = 2.4 m so concrete tile joints align cleanly!)
        uv_layer = mesh.uv_layers.new(name="UVMap")
        for poly in mesh.polygons:
            n = poly.normal
            ax, ay, az = abs(n.x), abs(n.y), abs(n.z)
            for li in poly.loop_indices:
                co = mesh.vertices[mesh.loops[li].vertex_index].co
                if az >= ax and az >= ay:
                    u, v = co.x / 2.4, co.y / 2.4
                elif ax >= ay:
                    u, v = co.y / 2.4, co.z / 2.4
                else:
                    u, v = co.x / 2.4, co.z / 2.4
                uv_layer.data[li].uv = (u, v)

        obj = bpy.data.objects.new("SM_ShowroomGallery", mesh)
        bpy.context.scene.collection.objects.link(obj)
        bpy.ops.object.select_all(action="DESELECT")
        obj.select_set(True)
        bpy.context.view_layer.objects.active = obj
        dest = OUT / "SM_ShowroomGallery.fbx"
        bpy.ops.export_scene.fbx(
            filepath=str(dest),
            use_selection=True,
            object_types={"MESH"},
            mesh_smooth_type="FACE",
            bake_anim=False,
        )
        mesh.calc_loop_triangles()
        print(f"Exported SM_ShowroomGallery: {len(mesh.loop_triangles)} tris -> {dest}")


GalleryBuilder().build_and_export()

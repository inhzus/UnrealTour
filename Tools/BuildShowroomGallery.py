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

        # 1) Expansive satin honed architectural basalt-concrete floor (R = 26 m, top at Z = 0.0)
        self.cylinder(0, 0, -0.25, 26.0, 26.0, 0.50, 96, 0)
        # Ultra-clean flush brushed-aluminum turntable trim ring (R = 3.25 m)
        self.ring_wall(3.22, 3.29, -0.01, 0.008, 96, 2)
        # Outer architectural stone terrace extending cleanly to the perimeter horizon wall
        self.ring_wall(16.2, 23.0, -0.25, 0.12, 96, 0)

        # Calm museum-grade outer architectural horizon wall (R = 22.0..22.8 m, Z = 0.0..2.35 m)
        # Sits cleanly behind the sunlit glass colonnade so the horizon line behind the car is
        # serene architectural stone (eliminating void/cloud-bottom horizon banding) while
        # keeping the upper panoramic sky & clouds wide open above Z = 2.35 m!
        self.ring_wall(22.0, 22.8, 0.0, 2.35, 96, 1)
        self.ring_wall(21.95, 22.85, 2.35, 2.43, 96, 2)  # Crisp anodized coping rail
        # Subtle warm architectural wall-wash cove at the base of the outer horizon wall
        # so dark paints (Obsidian Black) and carbon wings separate cleanly from the backdrop!
        self.ring_wall(21.90, 22.00, 0.12, 0.28, 96, 4)

        # 2) Airy GT7 Brand Central / Porsche Museum Glass-Atrium Colonnade (R = 15.8 m)
        # Low, sleek knee-high perimeter plinth (Z = 0.0..0.38 m) topped with a subtle recessed
        # warm architectural LED toe-wash cove that softly grounds the gallery perimeter.
        self.ring_wall(15.45, 16.25, 0.0, 0.34, 96, 1)
        self.ring_wall(15.42, 16.28, 0.34, 0.40, 96, 2)
        # Subtle warm floor-wash cove strip tucked cleanly along the inner plinth toe
        self.ring_wall(15.38, 15.46, 0.04, 0.16, 96, 4)

        # Wide, serene panoramic gallery bays: 12 graceful architectural concrete columns
        # spaced 30 degrees apart (over 8 m wide open panoramic glass bays!)
        num_piers = 12
        for i in range(num_piers):
            ang = i * (360.0 / num_piers) + 15.0
            rad = math.radians(ang)
            r = 15.85
            px, py = math.cos(rad) * r, math.sin(rad) * r
            # Slender sculptural architectural column (0.72 m deep x 0.42 m wide)
            self.box(px, py, 3.45, 0.72, 0.42, 6.20, 1, rz=ang)
            # Subtle anodized aluminum base collar & capital reveal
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

        # Subtle frosted architectural clerestory frieze along upper crown (Z = 5.04..6.36 m)
        self.ring_wall(15.82, 15.90, 5.04, 6.36, 96, 4)

        # 3) Wide-Open Daylight Atrium Cantilevered Perimeter Roof Canopy (R = 12.8..17.8 m)
        # Opening the central skylight to 25.6 m diameter lets golden afternoon sun rake cleanly
        # across the car, casting crisp grounding shadows on the dark basalt floor.
        self.ring_wall(12.8, 17.8, 6.52, 7.16, 96, 1)
        self.ring_wall(12.68, 12.88, 6.44, 7.22, 96, 2)  # Inner skylight brushed-aluminum curb
        self.ring_wall(17.72, 17.95, 6.46, 7.22, 96, 2)  # Outer fascia trim

        # 4) Iconic GT7 / Porsche Studio Continuous Overhead Automotive Softbox Canopy (Z = 4.65 m)
        # One seamless, smoothly-feathered diffuser bank (9.4 m x 3.6 m) instead of choppy narrow
        # slats: paints a single silky, uninterrupted highlight ribbon down the hood, windscreen,
        # roof, and fender crowns with ZERO harsh zebra-stripe reflections!
        rig_z = 4.65
        # Recessed dark-anodized outer bezel framing the seamless diffuser panel
        self.box(0.0, 0.0, rig_z + 0.14, 9.64, 3.84, 0.16, 2)
        # Continuous glowing softbox diffuser face (bottom sits at rig_z + 0.02)
        self.box(0.0, 0.0, rig_z + 0.04, 9.36, 3.56, 0.05, 3)

        bmesh.ops.recalc_face_normals(self.bm, faces=self.bm.faces)
        mesh = bpy.data.meshes.new("SM_ShowroomGallery")
        self.bm.to_mesh(mesh)
        self.bm.free()

        for mname in MAT_SLOTS:
            mesh.materials.append(bpy.data.materials.new(mname))

        # World-scale box-projected UVs (1 UV unit = 2.4 m so concrete tile joints align cleanly!),
        # except SoftboxLight (slot 3) which gets normalized [0..1] x [0..1] UVs for smooth edge feathering.
        uv_layer = mesh.uv_layers.new(name="UVMap")
        for poly in mesh.polygons:
            if poly.material_index == 3:
                for li in poly.loop_indices:
                    co = mesh.vertices[mesh.loops[li].vertex_index].co
                    u = (co.x / 9.36) + 0.5
                    v = (co.y / 3.56) + 0.5
                    uv_layer.data[li].uv = (u, v)
                continue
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

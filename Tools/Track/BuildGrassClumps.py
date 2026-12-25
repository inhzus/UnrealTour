"""Blender 5.3 headless script: build authentic closely-mown Silverstone Northamptonshire 3D grass swards.

Strictly respects real-world FIA Silverstone GP turf proportions:
- Closely-mown infield/trackside grass swards: 3.5-8.5 cm tall, dense fine curved blades (~95 blades/patch)
- Slightly taller untrimmed verge/barrier/gravel-border fescue: 7.5-14.5 cm tall (~85 fine blades + low stalks)
- Ground-hugging British white clover & fine meadow grass patches: 3.5-9.0 cm tall
ZERO 2D cardboard crosses or alpha billboards; all opaque 3D Nanite geometry with soft upward normals.

Run:
    & 'C:\\Program Files\\Blender Foundation\\Blender 5.3\\blender.exe' -b --factory-startup --python-exit-code 1 -P Tools/Track/BuildGrassClumps.py
"""
from math import cos, sin, tau
from pathlib import Path
from random import Random

import bpy
from mathutils import Vector


OUT_DIR = Path(__file__).resolve().parents[2] / "Saved" / "GrassClumps"
OUT_DIR.mkdir(parents=True, exist_ok=True)
UP = Vector((0.0, 0.0, 1.0))


class FoliageMesh:
    def __init__(self, seed):
        self.rng = Random(seed)
        self.verts = []
        self.faces = []
        self.uvs = []
        self.normals = []

    def add_blade(self, root_xy, yaw, height, base_width, arch, twist, palette):
        """Compact 3-tri fine curved 3D grass blade (1 quad + pointed tip = 3 tris, high blade density)."""
        dx, dy = cos(yaw), sin(yaw)
        fwd = Vector((dx, dy, 0.0))
        root = Vector((root_xy[0], root_xy[1], -0.010))

        steps = [
            (0.00, 1.00, 0.00),
            (0.54, 0.62, 0.36),
            (1.00, 0.00, 1.00),
        ]
        ring_ids = []
        for idx, (t, w_scale, bend) in enumerate(steps):
            ang = yaw + twist * t
            s_vec = Vector((-sin(ang), cos(ang), 0.0))
            out_dist = arch * bend
            z = height * (t - 0.14 * (bend * bend) * min(arch / max(height, 0.04), 1.5))
            center = root + fwd * out_dist + UP * z
            # Smooth upward-biased normal blends blades into closely-mown turf lighting without black shadows.
            n_dir = (fwd * (0.18 + 0.14 * t) + UP * (0.98 - 0.06 * t)).normalized()
            if idx == len(steps) - 1:
                tip_idx = len(self.verts)
                self.verts.append(center)
                self.uvs.append((1.0, palette))
                self.normals.append(n_dir)
                ring_ids.append((tip_idx,))
            else:
                half_w = 0.5 * base_width * w_scale
                v_l = center - s_vec * half_w
                v_r = center + s_vec * half_w
                i_l = len(self.verts)
                self.verts.append(v_l)
                self.uvs.append((t, palette))
                self.normals.append(n_dir)
                i_r = len(self.verts)
                self.verts.append(v_r)
                self.uvs.append((t, palette))
                self.normals.append(n_dir)
                ring_ids.append((i_l, i_r))

        l0, r0 = ring_ids[0]
        l1, r1 = ring_ids[1]
        (tip,) = ring_ids[2]
        self.faces.append((l0, r0, r1, l1))
        self.faces.append((l1, r1, tip))

    def add_clover_cluster(self, center_xy, height, radius, yaw, has_floret=False):
        """Low 3D British white clover trefoil cluster."""
        base = Vector((center_xy[0], center_xy[1], height))
        for k in range(3):
            a = yaw + k * (tau / 3.0) + self.rng.uniform(-0.18, 0.18)
            fwd = Vector((cos(a), sin(a), 0.0))
            side = Vector((-sin(a), cos(a), 0.0))
            tilt = self.rng.uniform(0.06, 0.18)
            r = radius * self.rng.uniform(0.82, 1.15)
            p0 = base + fwd * (0.08 * r)
            p1 = base + fwd * (0.58 * r) - side * (0.46 * r) + UP * (tilt * r * 0.5)
            p2 = base + fwd * (1.08 * r) + UP * (tilt * r * 0.25)
            p3 = base + fwd * (0.58 * r) + side * (0.46 * r) + UP * (tilt * r * 0.5)
            n = (fwd * 0.14 + UP * 0.99).normalized()
            pal = self.rng.uniform(0.14, 0.28)
            start = len(self.verts)
            for p, u_h in ((p0, 0.45), (p1, 0.72), (p2, 0.88), (p3, 0.72)):
                self.verts.append(p)
                self.uvs.append((u_h, pal))
                self.normals.append(n)
            self.faces.append((start, start + 1, start + 2, start + 3))

        if has_floret:
            top = base + UP * self.rng.uniform(0.015, 0.032)
            fr = self.rng.uniform(0.011, 0.016)
            idx0 = len(self.verts)
            for k in range(4):
                a = yaw + k * (tau / 4.0)
                p = top + Vector((cos(a) * fr, sin(a) * fr, 0.0))
                self.verts.append(p)
                self.uvs.append((0.94, 0.96))
                self.normals.append(UP)
            apex = len(self.verts)
            self.verts.append(top + UP * (fr * 0.65))
            self.uvs.append((1.0, 0.98))
            self.normals.append(UP)
            for k in range(4):
                self.faces.append((idx0 + k, idx0 + (k + 1) % 4, apex))

    def build_short_tuft(self):
        """Dense closely-mown Silverstone infield turf sward (~1.38 m diameter, 4.0-8.4 cm tall, 60 fine blades)."""
        for j in range(60):
            frac = (j + 0.5) / 60.0
            rad = 0.68 * (frac ** 0.52) + self.rng.uniform(-0.04, 0.04)
            ang = j * 2.3999632 + self.rng.uniform(-0.25, 0.25)
            px = cos(ang) * max(0.0, rad)
            py = sin(ang) * max(0.0, rad)
            yaw = self.rng.uniform(0.0, tau)
            height = self.rng.uniform(0.042, 0.086)
            width = self.rng.uniform(0.016, 0.025)
            arch = height * self.rng.uniform(0.70, 1.35)
            twist = self.rng.uniform(-0.35, 0.35)
            pal = self.rng.uniform(0.06, 0.84)
            self.add_blade((px, py), yaw, height, width, arch, twist, pal)

    def build_verge_tuft(self):
        """Authentic untrimmed Silverstone verge / gravel-border / barrier grass (~1.15 m diameter, 7.5-14.5 cm tall, 56 fine blades)."""
        for j in range(56):
            frac = (j + 0.5) / 56.0
            rad = 0.56 * (frac ** 0.52) + self.rng.uniform(-0.035, 0.035)
            ang = j * 2.3999632 + self.rng.uniform(-0.28, 0.28)
            px = cos(ang) * max(0.0, rad)
            py = sin(ang) * max(0.0, rad)
            yaw = self.rng.uniform(0.0, tau)
            height = self.rng.uniform(0.074, 0.145)
            width = self.rng.uniform(0.017, 0.026)
            arch = height * self.rng.uniform(0.68, 1.30)
            twist = self.rng.uniform(-0.40, 0.40)
            pal = self.rng.uniform(0.08, 0.88)
            self.add_blade((px, py), yaw, height, width, arch, twist, pal)

    def build_clover_patch(self):
        """Low British meadow clover & dense fine grass sward (~1.20 m diameter, 4.2-9.5 cm tall)."""
        for j in range(44):
            frac = (j + 0.5) / 44.0
            rad = 0.58 * (frac ** 0.52) + self.rng.uniform(-0.04, 0.04)
            ang = j * 2.3999632 + self.rng.uniform(-0.28, 0.28)
            px = cos(ang) * max(0.0, rad)
            py = sin(ang) * max(0.0, rad)
            h = self.rng.uniform(0.044, 0.095)
            self.add_blade(
                (px, py),
                self.rng.uniform(0.0, tau),
                h,
                self.rng.uniform(0.016, 0.024),
                h * self.rng.uniform(0.70, 1.30),
                self.rng.uniform(-0.35, 0.35),
                self.rng.uniform(0.06, 0.82),
            )
        for j in range(8):
            frac = (j + 0.5) / 8.0
            r = 0.46 * (frac ** 0.55)
            a = j * 2.3999632 + 0.5
            self.add_clover_cluster(
                (cos(a) * r, sin(a) * r),
                self.rng.uniform(0.020, 0.045),
                self.rng.uniform(0.038, 0.058),
                self.rng.uniform(0.0, tau),
                has_floret=(j in (2, 6)),
            )

    def export(self, name):
        mesh = bpy.data.meshes.new(name)
        mesh.from_pydata(self.verts, [], self.faces)
        mesh.update()
        uv_layer = mesh.uv_layers.new(name="UVMap")
        for loop in mesh.loops:
            uv_layer.data[loop.index].uv = self.uvs[loop.vertex_index]
        loop_normals = [self.normals[loop.vertex_index] for loop in mesh.loops]
        mesh.normals_split_custom_set(loop_normals)
        obj = bpy.data.objects.new(name, mesh)
        bpy.context.scene.collection.objects.link(obj)
        bpy.ops.object.select_all(action="DESELECT")
        obj.select_set(True)
        bpy.context.view_layer.objects.active = obj
        out_path = OUT_DIR / f"{name}.fbx"
        bpy.ops.export_scene.fbx(
            filepath=str(out_path),
            use_selection=True,
            object_types={"MESH"},
            mesh_smooth_type="FACE",
            bake_anim=False,
        )
        tris = sum(len(f) - 2 for f in self.faces)
        print(f"Exported {name}: verts={len(self.verts)} tris={tris} -> {out_path}")
        bpy.data.objects.remove(obj, do_unlink=True)
        bpy.data.meshes.remove(mesh, do_unlink=True)


def main():
    bpy.ops.object.select_all(action="SELECT")
    bpy.ops.object.delete(use_global=False)

    m_short = FoliageMesh(4101)
    m_short.build_short_tuft()
    m_short.export("SM_GrassTuftShort")

    m_verge = FoliageMesh(4102)
    m_verge.build_verge_tuft()
    m_verge.export("SM_GrassTuftVerge")

    m_clover = FoliageMesh(4103)
    m_clover.build_clover_patch()
    m_clover.export("SM_CloverWeedPatch")


if __name__ == "__main__":
    main()

"""Blender 5.3 headless script: build 3 dense opaque 3D Nanite grass & verge clumps (Wave 1).

Archetypes (compact footprint, 4x higher visual density, zero alpha overdraw):
  1. SM_GrassSwardDense   (0.75 m dia, 160 curved blades + 40 low thatch blades, 5-11 cm tall)
  2. SM_VergeTussockWild  (0.85 m dia, 180 arched fescue blades + 12 seed stalks, 12-24 cm tall)
  3. SM_WeedCloverCluster (0.65 m dia, 60 fine shoots + 30 broad dock/clover leaves, 8-18 cm tall)

Every vertex carries:
  - Radial-blended normal (65% upward terrain + 35% outward radial blade normal)
  - Root-to-tip vertex color gradient (R = 0.36..1.00 root AO, G = palette seed, B = leaf/stalk tag)
  - UV0 = (height t in [0..1], palette seed in [0..1])

Run:
    & 'C:\\Program Files\\Blender Foundation\\Blender 5.3\\blender.exe' -b --factory-startup --python-exit-code 1 -P Tools/Track/BuildGrassClumps.py
"""
from math import atan2, cos, sin, sqrt, tau
from pathlib import Path
from random import Random

import bpy
from mathutils import Vector


OUT_DIR = Path(__file__).resolve().parents[2] / "Saved" / "GrassClumps"
OUT_DIR.mkdir(parents=True, exist_ok=True)
UP = Vector((0.0, 0.0, 1.0))


class FoliageMesh:
    def __init__(self, seed: int):
        self.rng = Random(seed)
        self.verts: list[Vector] = []
        self.faces: list[tuple[int, ...]] = []
        self.uvs: list[tuple[float, float]] = []
        self.normals: list[Vector] = []
        self.vcols: list[tuple[float, float, float, float]] = []

    def _blended_normal(self, pos_xy: tuple[float, float], fwd: Vector, t: float) -> Vector:
        """Blend 65% upward terrain normal with 35% outward radial/blade normal for dimensional sunlit shading."""
        rx, ry = pos_xy
        rlen = sqrt(rx * rx + ry * ry)
        if rlen > 1e-4:
            rad = Vector((rx / rlen, ry / rlen, 0.0))
        else:
            rad = fwd
        outward = (rad * 0.60 + fwd * 0.40).normalized()
        radial_w = 0.30 + 0.10 * t
        return (UP * (1.0 - radial_w) + outward * radial_w).normalized()

    @staticmethod
    def _root_ao_vc(t: float) -> float:
        """Encode 0.36 -> 1.00 root-to-tip AO directly into vertex color R."""
        return max(0.0, min(1.0, 0.36 + 0.64 * (max(0.0, t) ** 0.55)))

    def add_blade(
        self,
        root_xy: tuple[float, float],
        yaw: float,
        height: float,
        base_width: float,
        arch: float,
        twist: float,
        palette: float,
        kind_tag: float = 0.0,
    ) -> None:
        """Compact 3-tri curved opaque 3D grass blade (1.2-2.4 cm base tapering smoothly to tip)."""
        dx, dy = cos(yaw), sin(yaw)
        fwd = Vector((dx, dy, 0.0))
        root = Vector((root_xy[0], root_xy[1], -0.012))

        steps = [
            (0.00, 1.00, 0.00),
            (0.55, 0.56, 0.38),
            (1.00, 0.00, 1.00),
        ]
        ring_ids = []
        for idx, (t, w_scale, bend) in enumerate(steps):
            ang = yaw + twist * t
            s_vec = Vector((-sin(ang), cos(ang), 0.0))
            out_dist = arch * bend
            z = height * (t - 0.16 * (bend * bend) * min(arch / max(height, 0.04), 1.6))
            center = root + fwd * out_dist + UP * z
            n_dir = self._blended_normal((center.x, center.y), fwd, t)
            vc = (self._root_ao_vc(t), palette, kind_tag, 1.0)
            if idx == len(steps) - 1:
                tip_idx = len(self.verts)
                self.verts.append(center)
                self.uvs.append((1.0, palette))
                self.normals.append(n_dir)
                self.vcols.append(vc)
                ring_ids.append((tip_idx,))
            else:
                half_w = 0.5 * base_width * w_scale
                i_l = len(self.verts)
                self.verts.append(center - s_vec * half_w)
                self.uvs.append((t, palette))
                self.normals.append(n_dir)
                self.vcols.append(vc)

                i_r = len(self.verts)
                self.verts.append(center + s_vec * half_w)
                self.uvs.append((t, palette))
                self.normals.append(n_dir)
                self.vcols.append(vc)
                ring_ids.append((i_l, i_r))

        l0, r0 = ring_ids[0]
        l1, r1 = ring_ids[1]
        (tip,) = ring_ids[2]
        self.faces.append((l0, r0, r1, l1))
        self.faces.append((l1, r1, tip))

    def add_seed_stalk(
        self,
        root_xy: tuple[float, float],
        yaw: float,
        height: float,
        arch: float,
        palette: float,
    ) -> None:
        """Slender tall verge fescue seed stalk with widened golden panicle head (5 tris)."""
        dx, dy = cos(yaw), sin(yaw)
        fwd = Vector((dx, dy, 0.0))
        side = Vector((-dy, dx, 0.0))
        root = Vector((root_xy[0], root_xy[1], -0.012))

        # Stem: base -> mid -> panicle base -> panicle mid (widened) -> tip
        rings = [
            (0.00, 0.0055, 0.00),
            (0.62, 0.0040, 0.36),
            (0.84, 0.0110, 0.72),
            (1.00, 0.0000, 1.00),
        ]
        ring_ids = []
        for idx, (t, half_w, bend) in enumerate(rings):
            out_dist = arch * bend
            z = height * (t - 0.14 * bend * bend)
            center = root + fwd * out_dist + UP * z
            n_dir = self._blended_normal((center.x, center.y), fwd, t)
            vc = (self._root_ao_vc(t), palette, 1.0, 1.0)
            if idx == len(rings) - 1:
                tip_idx = len(self.verts)
                self.verts.append(center)
                self.uvs.append((1.0, palette))
                self.normals.append(n_dir)
                self.vcols.append(vc)
                ring_ids.append((tip_idx,))
            else:
                i_l = len(self.verts)
                self.verts.append(center - side * half_w)
                self.uvs.append((t, palette))
                self.normals.append(n_dir)
                self.vcols.append(vc)
                i_r = len(self.verts)
                self.verts.append(center + side * half_w)
                self.uvs.append((t, palette))
                self.normals.append(n_dir)
                self.vcols.append(vc)
                ring_ids.append((i_l, i_r))

        l0, r0 = ring_ids[0]
        l1, r1 = ring_ids[1]
        l2, r2 = ring_ids[2]
        (tip,) = ring_ids[3]
        self.faces.append((l0, r0, r1, l1))
        self.faces.append((l1, r1, r2, l2))
        self.faces.append((l2, r2, tip))

    def add_broad_leaf(
        self,
        root_xy: tuple[float, float],
        yaw: float,
        length: float,
        width: float,
        height: float,
        palette: float,
    ) -> None:
        """Broad dock / plantain / clover weed leaf arching outward from a rosette (4 tris)."""
        dx, dy = cos(yaw), sin(yaw)
        fwd = Vector((dx, dy, 0.0))
        side = Vector((-dy, dx, 0.0))
        root = Vector((root_xy[0], root_xy[1], -0.008))

        p0 = root
        p1 = root + fwd * (0.42 * length) + UP * (0.72 * height)
        p2 = root + fwd * (0.78 * length) + UP * (1.00 * height)
        p3 = root + fwd * (1.08 * length) + UP * (0.78 * height)

        pts_meta = [
            (p0 - side * (0.14 * width), 0.08),
            (p0 + side * (0.14 * width), 0.08),
            (p1 - side * (0.50 * width), 0.50),
            (p1 + side * (0.50 * width), 0.50),
            (p2 - side * (0.42 * width), 0.84),
            (p2 + side * (0.42 * width), 0.84),
            (p3, 1.00),
        ]
        base_idx = len(self.verts)
        for p, t in pts_meta:
            self.verts.append(p)
            self.uvs.append((t, palette))
            self.normals.append(self._blended_normal((p.x, p.y), fwd, t))
            self.vcols.append((self._root_ao_vc(t), palette, 0.5, 1.0))

        self.faces.append((base_idx + 0, base_idx + 1, base_idx + 3, base_idx + 2))
        self.faces.append((base_idx + 2, base_idx + 3, base_idx + 5, base_idx + 4))
        self.faces.append((base_idx + 4, base_idx + 5, base_idx + 6))

    # ------------------------------------------------------------------ 1. SM_GrassSwardDense
    def build_sward_dense(self) -> None:
        """0.75 m dia, 160 curved ryegrass blades + 40 low thatch blades, 5-11 cm tall."""
        # 160 primary dense sward blades fanning organically from sub-tuft centers
        sub_centers = [
            (0.0, 0.0), (0.17, 0.11), (-0.16, 0.14), (0.14, -0.17), (-0.18, -0.12),
            (0.02, 0.24), (-0.04, -0.24), (0.25, -0.02), (-0.25, 0.03),
        ]
        for j in range(160):
            frac = (j + 0.5) / 160.0
            cx, cy = sub_centers[j % len(sub_centers)]
            rad = 0.14 * (self.rng.random() ** 0.55)
            ang = j * 2.3999632 + self.rng.uniform(-0.35, 0.35)
            px = cx + cos(ang) * rad
            py = cy + sin(ang) * rad
            # Clamp softly within 0.375 m radius (0.75 m diameter)
            dist = sqrt(px * px + py * py)
            if dist > 0.365:
                s = 0.365 / dist
                px *= s
                py *= s
            radial_yaw = atan2(py - cy, px - cx)
            yaw = radial_yaw + self.rng.uniform(-1.05, 1.05)
            # Slightly taller in clump interior, tapering softly at outer perimeter
            edge_taper = 1.0 - 0.28 * (dist / 0.375)
            height = self.rng.uniform(0.052, 0.112) * edge_taper
            width = self.rng.uniform(0.013, 0.022)
            arch = height * self.rng.uniform(0.65, 1.25)
            twist = self.rng.uniform(-0.42, 0.42)
            pal = self.rng.uniform(0.04, 0.84)
            self.add_blade((px, py), yaw, height, width, arch, twist, pal, kind_tag=0.0)

        # 40 low dry-thatch / underlayer blades (3.5-6.5 cm) filling root volume
        for j in range(40):
            frac = (j + 0.5) / 40.0
            rad = 0.34 * (frac ** 0.55)
            ang = j * 2.3999632 + 0.7
            px = cos(ang) * rad
            py = sin(ang) * rad
            h = self.rng.uniform(0.035, 0.065)
            self.add_blade(
                (px, py),
                self.rng.uniform(0.0, tau),
                h,
                self.rng.uniform(0.014, 0.022),
                h * self.rng.uniform(0.85, 1.45),
                self.rng.uniform(-0.40, 0.40),
                self.rng.uniform(0.74, 0.96),
                kind_tag=0.0,
            )

    # ------------------------------------------------------------------ 2. SM_VergeTussockWild
    def build_verge_tussock(self) -> None:
        """0.85 m dia, 180 arched fescue blades + 12 tall seed stalks, 12-24 cm tall."""
        sub_centers = [
            (0.0, 0.0), (0.19, 0.12), (-0.18, 0.15), (0.15, -0.19), (-0.20, -0.14),
            (0.0, 0.26), (0.0, -0.26), (0.27, 0.0), (-0.27, 0.0),
        ]
        for j in range(180):
            cx, cy = sub_centers[j % len(sub_centers)]
            rad = 0.16 * (self.rng.random() ** 0.55)
            ang = j * 2.3999632 + self.rng.uniform(-0.35, 0.35)
            px = cx + cos(ang) * rad
            py = cy + sin(ang) * rad
            dist = sqrt(px * px + py * py)
            if dist > 0.415:
                s = 0.415 / dist
                px *= s
                py *= s
            radial_yaw = atan2(py - cy, px - cx)
            yaw = radial_yaw + self.rng.uniform(-0.85, 0.85)
            edge_taper = 1.0 - 0.30 * (dist / 0.425)
            height = self.rng.uniform(0.115, 0.225) * edge_taper
            width = self.rng.uniform(0.013, 0.023)
            arch = height * self.rng.uniform(0.68, 1.32)
            twist = self.rng.uniform(-0.45, 0.45)
            pal = self.rng.uniform(0.06, 0.90)
            self.add_blade((px, py), yaw, height, width, arch, twist, pal, kind_tag=0.0)

        # 12 golden fescue seed stalks rising gently above the tussock crown (18-24.5 cm)
        for j in range(12):
            rad = 0.24 * ((j + 0.5) / 12.0) ** 0.55
            ang = j * 2.3999632 + 1.1
            px = cos(ang) * rad
            py = sin(ang) * rad
            h = self.rng.uniform(0.185, 0.245)
            self.add_seed_stalk(
                (px, py),
                ang + self.rng.uniform(-0.6, 0.6),
                h,
                h * self.rng.uniform(0.45, 0.80),
                self.rng.uniform(0.84, 0.98),
            )

    # ------------------------------------------------------------------ 3. SM_WeedCloverCluster
    def build_weed_clover(self) -> None:
        """0.65 m dia, 80 fine meadow/dry-grass shoots + 30 delicate dock/clover leaves, 8-18 cm tall."""
        for j in range(80):
            frac = (j + 0.5) / 80.0
            rad = 0.31 * (frac ** 0.54)
            ang = j * 2.3999632 + self.rng.uniform(-0.30, 0.30)
            px = cos(ang) * rad
            py = sin(ang) * rad
            h = self.rng.uniform(0.070, 0.160) * (1.0 - 0.24 * (rad / 0.325))
            self.add_blade(
                (px, py),
                ang + self.rng.uniform(-0.95, 0.95),
                h,
                self.rng.uniform(0.012, 0.020),
                h * self.rng.uniform(0.70, 1.30),
                self.rng.uniform(-0.38, 0.38),
                self.rng.uniform(0.08, 0.92),
                kind_tag=0.0,
            )

        # 30 delicate natural dock/clover leaves arranged in 5 organic rosettes (6 leaves per rosette)
        rosettes = [
            (0.0, 0.0), (0.14, 0.10), (-0.13, 0.11), (0.11, -0.13), (-0.13, -0.10),
        ]
        for r_idx, (rx, ry) in enumerate(rosettes):
            base_yaw = r_idx * 1.25 + self.rng.uniform(0.0, 0.6)
            for k in range(6):
                yaw = base_yaw + k * (tau / 6.0) + self.rng.uniform(-0.22, 0.22)
                length = self.rng.uniform(0.068, 0.125)
                width = self.rng.uniform(0.016, 0.028)
                height = self.rng.uniform(0.065, 0.140)
                pal = self.rng.uniform(0.10, 0.36)
                self.add_broad_leaf((rx, ry), yaw, length, width, height, pal)

    def export(self, name: str) -> None:
        mesh = bpy.data.meshes.new(name)
        mesh.from_pydata(self.verts, [], self.faces)
        mesh.update()

        uv_layer = mesh.uv_layers.new(name="UVMap")
        col_attr = mesh.color_attributes.new(name="Col", type="BYTE_COLOR", domain="CORNER")
        for loop in mesh.loops:
            vi = loop.vertex_index
            uv_layer.data[loop.index].uv = self.uvs[vi]
            col_attr.data[loop.index].color = self.vcols[vi]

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
            colors_type="LINEAR",
            bake_anim=False,
        )
        tris = sum(len(f) - 2 for f in self.faces)
        print(f"Exported {name}: verts={len(self.verts)} tris={tris} -> {out_path}", flush=True)
        bpy.data.objects.remove(obj, do_unlink=True)
        bpy.data.meshes.remove(mesh, do_unlink=True)


def main() -> None:
    bpy.ops.object.select_all(action="SELECT")
    bpy.ops.object.delete(use_global=False)

    m_sward = FoliageMesh(5101)
    m_sward.build_sward_dense()
    m_sward.export("SM_GrassSwardDense")

    m_tussock = FoliageMesh(5102)
    m_tussock.build_verge_tussock()
    m_tussock.export("SM_VergeTussockWild")

    m_clover = FoliageMesh(5103)
    m_clover.build_weed_clover()
    m_clover.export("SM_WeedCloverCluster")


if __name__ == "__main__":
    main()

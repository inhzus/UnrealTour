"""Blender 5.3 headless script: build Track 3.0 Wave 2 Japanese Moso Bamboo Grove cluster
for Suzuka's Mie Prefecture hillside slopes (Degner, Hairpin, Spoon).

Strictly 100% OPAQUE Nanite geometry (zero alpha-test overdraw, zero WPO, bCastShadow=false):
  - 9 slender gently-arching segmented bamboo culms (5.5-9.8 m tall) with subtle nodal rings
  - Layered opaque lance-shaped bamboo leaf sprays clustered in the upper 55% canopy
  - Vertex color convention matches M_TrackUnderstory (R=AO, G=variation, B=kind: 0.85 culm, 0.25 bamboo leaves)

Output: Saved/Wave3Understory/SM_ArchKit_Suzuka_BambooCluster.fbx

Run via:
    & 'C:\\Program Files\\Blender Foundation\\Blender 5.3\\blender.exe' -b --factory-startup --python-exit-code 1 -P Tools/Track/BuildWave3Bamboo.py
"""

from __future__ import annotations

import math
from pathlib import Path
from random import Random
import bpy
from mathutils import Vector

OUT_DIR = Path(__file__).resolve().parents[2] / "Saved" / "Wave3Understory"
OUT_DIR.mkdir(parents=True, exist_ok=True)
UP = Vector((0.0, 0.0, 1.0))


class BambooBuilder:
    def __init__(self, seed: int = 5807):
        self.rng = Random(seed)
        self.verts: list[Vector] = []
        self.faces: list[tuple[int, ...]] = []
        self.uvs: list[tuple[float, float]] = []
        self.normals: list[Vector] = []
        self.vcols: list[tuple[float, float, float, float]] = []

    def _push(self, p: Vector, uv: tuple[float, float], n: Vector, vc: tuple[float, float, float, float]) -> int:
        idx = len(self.verts)
        self.verts.append(p)
        self.uvs.append(uv)
        self.normals.append(n)
        self.vcols.append(vc)
        return idx

    def _add_culm(self, root_xy: tuple[float, float], height: float, lean_ang: float, lean_dist: float, r_base: float, pal: float) -> None:
        segs = 6
        nodes = 10
        dx, dy = math.cos(lean_ang), math.sin(lean_ang)
        lean_dir = Vector((dx, dy, 0.0))
        rings: list[list[int]] = []

        for ni in range(nodes + 1):
            t = ni / float(nodes)
            # Smooth bamboo arch curving gracefully outward near upper crown
            bend = lean_dist * (t ** 1.85)
            z = -0.35 + (height + 0.35) * t
            c = Vector((root_xy[0], root_xy[1], z)) + lean_dir * bend
            # Slight nodal bulge every segment
            rad = r_base * (1.0 - 0.68 * t) * (1.08 if ni % 2 == 1 else 1.0)
            ao = 0.42 + 0.56 * (t ** 0.65)
            ring = []
            for si in range(segs):
                a = 2.0 * math.pi * si / segs
                radial = Vector((math.cos(a), math.sin(a), 0.0))
                pos = c + radial * rad
                n = (radial * 0.88 + UP * 0.12).normalized()
                # B = 0.08 -> distinct fresh olive-green bamboo culm shade via FernColorA/B blend in MI!
                vc = (ao, pal, 0.05, 1.0)
                ring.append(self._push(pos, (t, pal), n, vc))
            rings.append(ring)

            # Attach delicate opaque bamboo leaf sprays on upper 55% of culm
            if t >= 0.42 and ni < nodes:
                n_sprays = 3 if t < 0.78 else 4
                for sp in range(n_sprays):
                    s_ang = lean_ang + (sp * 2.1 + ni * 1.3 + self.rng.uniform(-0.4, 0.4))
                    self._add_leaf_spray(c, s_ang, 0.68 + 0.45 * (1.0 - abs(t - 0.72)), pal, ao)

        for ni in range(nodes):
            ra, rb = rings[ni], rings[ni + 1]
            for si in range(segs):
                sn = (si + 1) % segs
                self.faces.append((ra[si], ra[sn], rb[sn], rb[si]))

    def _add_leaf_spray(self, origin: Vector, yaw: float, span: float, pal: float, base_ao: float) -> None:
        fwd = Vector((math.cos(yaw), math.sin(yaw), 0.0))
        side = Vector((-fwd.y, fwd.x, 0.0))
        # Fine lateral twig + 5 elongated lance-shaped bamboo leaves (solid opaque geometry!)
        for li in range(5):
            lt = (li + 0.5) / 5.0
            la = yaw + (li - 2) * 0.34 + self.rng.uniform(-0.12, 0.12)
            ldir = Vector((math.cos(la), math.sin(la), -0.18 - 0.25 * lt)).normalized()
            lside = Vector((-ldir.y, ldir.x, 0.0)).normalized()
            llen = span * self.rng.uniform(0.52, 0.78)
            lwid = 0.075 * self.rng.uniform(0.85, 1.25)
            p0 = origin + fwd * (span * 0.28 * lt) + UP * (0.04 * (1.0 - lt))
            p1 = p0 + ldir * (llen * 0.42) + UP * 0.035
            p2 = p0 + ldir * llen - UP * 0.055
            n = (UP * 0.76 + ldir * 0.24).normalized()
            lpal = max(0.02, min(0.98, pal + self.rng.uniform(-0.16, 0.16)))
            vc0 = (base_ao * 0.78, lpal, 0.45, 1.0)
            vc1 = (min(1.0, base_ao * 0.94), lpal, 0.45, 1.0)
            vc2 = (min(1.0, base_ao * 1.02), lpal, 0.45, 1.0)
            i0 = self._push(p0, (0.0, lpal), n, vc0)
            i1l = self._push(p1 - lside * lwid, (0.45, lpal), n, vc1)
            i1r = self._push(p1 + lside * lwid, (0.45, lpal), n, vc1)
            i2 = self._push(p2, (1.0, lpal), n, vc2)
            self.faces.append((i0, i1l, i2, i1r))

    def build_grove(self) -> None:
        # 9 gracefully arching Moso bamboo stalks forming a 3.4 m diameter natural grove clump
        culm_count = 9
        for i in range(culm_count):
            ang = i * 2.3999632 + self.rng.uniform(-0.25, 0.25)
            rad = 0.18 + 1.15 * math.sqrt((i + 0.5) / culm_count)
            rx = math.cos(ang) * rad
            ry = math.sin(ang) * rad
            height = self.rng.uniform(5.8, 9.6)
            lean_ang = ang + self.rng.uniform(-0.55, 0.55)
            lean_dist = self.rng.uniform(0.75, 1.85)
            r_base = self.rng.uniform(0.048, 0.072)
            pal = self.rng.uniform(0.10, 0.92)
            self._add_culm((rx, ry), height, lean_ang, lean_dist, r_base, pal)


def main() -> None:
    bpy.ops.wm.read_factory_settings(use_empty=True)
    b = BambooBuilder(seed=5807)
    b.build_grove()

    name = "SM_ArchKit_Suzuka_BambooCluster"
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata([(v.x, v.y, v.z) for v in b.verts], [], b.faces)
    mesh.update()

    uv_layer = mesh.uv_layers.new(name="UVMap")
    for poly in mesh.polygons:
        for li in poly.loop_indices:
            vi = mesh.loops[li].vertex_index
            uv_layer.data[li].uv = b.uvs[vi]

    col_attr = mesh.color_attributes.new(name="Col", type="BYTE_COLOR", domain="CORNER")
    for poly in mesh.polygons:
        for li in poly.loop_indices:
            vi = mesh.loops[li].vertex_index
            col_attr.data[li].color = b.vcols[vi]

    mesh.polygons.foreach_set("use_smooth", [True] * len(mesh.polygons))
    loop_normals = [b.normals[loop.vertex_index] for loop in mesh.loops]
    mesh.normals_split_custom_set(loop_normals)

    obj = bpy.data.objects.new(name, mesh)
    bpy.context.collection.objects.link(obj)
    bpy.context.view_layer.objects.active = obj
    obj.select_set(True)

    mat = bpy.data.materials.new(name="M_TrackUnderstory")
    mesh.materials.append(mat)

    out_fbx = OUT_DIR / f"{name}.fbx"
    bpy.ops.export_scene.fbx(
        filepath=str(out_fbx),
        use_selection=True,
        global_scale=1.0,
        apply_unit_scale=True,
        apply_scale_options="FBX_SCALE_ALL",
        axis_forward="X",
        axis_up="Z",
        mesh_smooth_type="FACE",
        use_mesh_modifiers=False,
        add_leaf_bones=False,
        bake_anim=False,
        colors_type="SRGB",
    )
    print(f"Exported {out_fbx.name}: {len(b.verts)} verts, {len(b.faces)} faces")


if __name__ == "__main__":
    main()

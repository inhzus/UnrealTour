"""Blender 5.3 headless script: build 4 photorealistic opaque Nanite far-woodland tree crowns
for Silverstone (T2.6 FPS Optimization — Item 292 Option B).

Replaces masked M_ParklandLeaf programmable rasterization on Silverstone's ~2,915 distant
(>135 m) FarBeeches, FarOldOaks, FarFirs, and FarBirches with 100% opaque closed-volume
high-frequency leafy spray clusters that run on Nanite's Fixed-Function Rasterizer with
ZERO alpha-mask overhead and ZERO cartoon/blobby lollipop silhouette regression.

Each mesh is normalized to 10.0 m tall (root embedded -0.35 m so hillside placement never floats)
with 2 material slots:
  0: Bark  (reuses Wave 2C calibrated MI_*_Bark)
  1: Crown (uses 100% opaque M_ParklandFarCrown / MI_FarCrown_*)

Vertex Color encoding (LINEAR BYTE_COLOR):
  R = Internal Canopy Cavity AO (0.36 deep interior -> 1.00 outer sunlit tips)
  G = Height / Sky Exposure     (0.50 underside -> 1.00 upper crown crest)
  B = Per-Spray Tone Seed       (0.00..1.00 organic cluster-to-cluster variation)

Run:
    & 'C:\\Program Files\\Blender Foundation\\Blender 5.3\\blender.exe' `
        -b --factory-startup --python-exit-code 1 -P Tools/Track/BuildSilverstoneFarCrowns.py
"""

from math import cos, pi, sin, sqrt, tau
from pathlib import Path
from random import Random

import bpy
from mathutils import Vector

OUT_DIR = Path(__file__).resolve().parents[2] / "Saved" / "SilverstoneFarCrowns"
OUT_DIR.mkdir(parents=True, exist_ok=True)
UP = Vector((0.0, 0.0, 1.0))

# Unit icosahedron (12 vertices, 20 triangles) used as base for craggy jagged 3D leaf-spray clusters.
_PHI = (1.0 + sqrt(5.0)) * 0.5
_ICO_RAW = [
    (-1, _PHI, 0), (1, _PHI, 0), (-1, -_PHI, 0), (1, -_PHI, 0),
    (0, -1, _PHI), (0, 1, _PHI), (0, -1, -_PHI), (0, 1, -_PHI),
    (_PHI, 0, -1), (_PHI, 0, 1), (-_PHI, 0, -1), (-_PHI, 0, 1),
]
ICO_VERTS = [Vector(v).normalized() for v in _ICO_RAW]
ICO_FACES = [
    (0, 11, 5), (0, 5, 1), (0, 1, 7), (0, 7, 10), (0, 10, 11),
    (1, 5, 9), (5, 11, 4), (11, 10, 2), (10, 7, 6), (7, 1, 8),
    (3, 9, 4), (3, 4, 2), (3, 2, 6), (3, 6, 8), (3, 8, 9),
    (4, 9, 5), (2, 4, 11), (6, 2, 10), (8, 6, 7), (9, 8, 1),
]


def _clamp01(v: float) -> float:
    return 0.0 if v < 0.0 else (1.0 if v > 1.0 else v)


class FarCrownBuilder:
    def __init__(self, seed: int, crown_center_z: float):
        self.rng = Random(seed)
        self.crown_center = Vector((0.0, 0.0, crown_center_z))
        self.verts: list[Vector] = []
        self.faces: list[tuple[int, ...]] = []
        self.face_mats: list[int] = []  # 0 = Bark, 1 = Crown
        self.uvs: list[tuple[float, float]] = []
        self.vcols: list[tuple[float, float, float, float]] = []
        self.normals: list[Vector] = []

    def add_tube(self, pts: list[Vector], radii: list[float], sides: int = 6) -> None:
        """Tapered multi-segment woody trunk or primary bough (material slot 0 = Bark)."""
        assert len(pts) == len(radii) and len(pts) >= 2
        rings: list[list[int]] = []
        accum_len = 0.0
        for idx, (p, rad) in enumerate(zip(pts, radii)):
            if idx > 0:
                accum_len += (p - pts[idx - 1]).length
            if idx == 0:
                tangent = (pts[1] - pts[0]).normalized()
            elif idx == len(pts) - 1:
                tangent = (pts[-1] - pts[-2]).normalized()
            else:
                tangent = (pts[idx + 1] - pts[idx - 1]).normalized()
            ref = Vector((1.0, 0.0, 0.0)) if abs(tangent.x) < 0.85 else Vector((0.0, 1.0, 0.0))
            bx = tangent.cross(ref).normalized()
            by = tangent.cross(bx).normalized()
            ring = []
            for k in range(sides):
                ang = tau * k / sides
                radial = bx * cos(ang) + by * sin(ang)
                pos = p + radial * rad
                vi = len(self.verts)
                self.verts.append(pos)
                self.uvs.append((k / float(sides), accum_len * 0.45))
                self.vcols.append((1.0, 1.0, 0.5, 1.0))
                self.normals.append(radial)
                ring.append(vi)
            rings.append(ring)

        for r_idx in range(len(rings) - 1):
            r0 = rings[r_idx]
            r1 = rings[r_idx + 1]
            for k in range(sides):
                kn = (k + 1) % sides
                self.faces.append((r0[k], r0[kn], r1[kn], r1[k]))
                self.face_mats.append(0)
        # Close top cap
        self.faces.append(tuple(rings[-1]))
        self.face_mats.append(0)

    def add_leaf_spray(
        self,
        center: Vector,
        rx: float,
        ry: float,
        rz: float,
        dir_vec: Vector,
        cavity_ao: float,
        height_ao: float,
        tone_seed: float,
        jaggedness: float = 0.34,
    ) -> None:
        """Compact, craggy, asymmetric 3D leaf-spray cluster (20 tris, closed volume, slot 1 = Crown).
        Blends geometric micro-facet normal with spherical upward-biased canopy normal so distant
        crowns read with crisp leafy texture and soft macro form (zero smooth-ball cartoon look).
        """
        fwd = dir_vec.normalized() if dir_vec.length > 1e-4 else Vector((1.0, 0.0, 0.0))
        right = fwd.cross(UP)
        if right.length < 1e-4:
            right = Vector((1.0, 0.0, 0.0))
        else:
            right.normalize()
        up_local = right.cross(fwd).normalized()

        base_idx = len(self.verts)
        for v_dir in ICO_VERTS:
            # Craggy jagged leaf-sprig displacement so sprays never look like smooth spheres
            jag = 1.0 + self.rng.uniform(-jaggedness, jaggedness * 1.15)
            # Slightly flatten undersides and feather outer tips
            lx = v_dir.x * rx * jag
            ly = v_dir.y * ry * jag
            lz = v_dir.z * rz * jag
            if lz < 0.0:
                lz *= 0.72
            local_off = fwd * lx + right * ly + up_local * lz
            world_p = center + local_off

            # Per-vertex micro-cavity: vertices facing away from macro crown center are brighter tips;
            # vertices facing inward toward the dark trunk core carry stronger shadow AO.
            macro_out = world_p - self.crown_center
            macro_dir = macro_out.normalized() if macro_out.length > 1e-3 else UP
            local_n = local_off.normalized() if local_off.length > 1e-4 else UP
            tip_dot = max(0.0, local_n.dot(macro_dir))
            up_dot = max(0.0, local_n.z)

            v_ao = _clamp01(cavity_ao * (0.76 + 0.32 * tip_dot) + 0.08 * up_dot)
            v_h = _clamp01(height_ao * (0.84 + 0.22 * up_dot))

            # Spherical upward-biased canopy normal blended with local craggy spray normal
            canopy_n = (macro_dir + Vector((0.0, 0.0, 0.42))).normalized()
            blended_n = (local_n * 0.56 + canopy_n * 0.44).normalized()

            self.verts.append(world_p)
            self.uvs.append((0.5 + 0.5 * v_dir.x, 0.5 + 0.5 * v_dir.z))
            self.vcols.append((v_ao, v_h, tone_seed, 1.0))
            self.normals.append(blended_n)

        for a, b, c in ICO_FACES:
            self.faces.append((base_idx + a, base_idx + b, base_idx + c))
            self.face_mats.append(1)

    # ------------------------------------------------------------------ 1. English Beech
    def build_english_beech(self) -> None:
        """Broad domed British parkland beech (~7.8 m wide x 10.0 m tall, layered asymmetric boughs)."""
        # Trunk with slight natural lean & taper
        trunk_pts = [
            Vector((0.0, 0.0, -0.35)),
            Vector((0.04, -0.03, 1.4)),
            Vector((-0.05, 0.04, 3.0)),
            Vector((0.02, 0.06, 4.8)),
            Vector((-0.04, -0.02, 6.8)),
        ]
        self.add_tube(trunk_pts, [0.34, 0.26, 0.22, 0.15, 0.07], sides=6)

        # 8 primary ascending limbs + 9 distinct asymmetric sub-crown lobes (with organic air gaps)
        lobes = [
            # (x, y, z, radius_xy, radius_z, spray_count)
            (0.0,   0.0,  8.55, 2.25, 1.35, 58),  # upper dome crown
            (2.15,  0.65, 6.40, 2.05, 1.55, 50),
            (-2.05, 0.95, 6.75, 2.00, 1.50, 48),
            (0.55, -2.10, 6.10, 1.95, 1.45, 46),
            (-1.20,-1.85, 5.55, 1.90, 1.40, 44),
            (1.65,  1.85, 4.95, 1.85, 1.30, 42),
            (-2.35,-0.55, 4.65, 1.80, 1.25, 40),
            (2.20, -1.25, 4.25, 1.65, 1.15, 36),
            (-0.45, 2.25, 5.45, 1.75, 1.25, 38),
        ]
        for l_idx, (lx, ly, lz, lrx, lrz, count) in enumerate(lobes):
            lobe_c = Vector((lx, ly, lz))
            if l_idx > 0:
                start_z = max(2.4, min(5.4, lz - 1.8))
                mid = Vector((lx * 0.52, ly * 0.52, 0.5 * (start_z + lz) + 0.25))
                end = Vector((lx * 0.85, ly * 0.85, lz - 0.25))
                self.add_tube([Vector((0.0, 0.0, start_z)), mid, end], [0.13, 0.085, 0.04], sides=5)

            for s in range(count):
                # Bias sprays toward lobe shell + layered interior core for dark depth
                u = self.rng.uniform(0.0, tau)
                v = self.rng.uniform(-0.85, 0.95)
                r_frac = self.rng.uniform(0.28, 1.0) ** 0.62
                h_xy = sqrt(max(0.0, 1.0 - v * v))
                sp = lobe_c + Vector((cos(u) * h_xy * lrx * r_frac,
                                      sin(u) * h_xy * lrx * r_frac,
                                      v * lrz * r_frac))
                # Keep crown cleanly below 10.0 m and above 2.1 m
                sp.z = max(2.15, min(9.65, sp.z))
                radial_dist = sqrt(sp.x * sp.x + sp.y * sp.y)
                core_norm = _clamp01(sqrt((radial_dist / 3.9) ** 2 + ((sp.z - 5.9) / 3.8) ** 2))
                cavity_ao = 0.36 + 0.64 * (0.45 * r_frac + 0.55 * core_norm)
                height_ao = 0.48 + 0.52 * _clamp01((sp.z - 2.1) / 7.6)
                out_dir = (sp - Vector((0.0, 0.0, sp.z * 0.85))).normalized()
                sr = self.rng.uniform(0.46, 0.78)
                self.add_leaf_spray(
                    sp,
                    rx=sr * self.rng.uniform(1.05, 1.35),
                    ry=sr * self.rng.uniform(0.85, 1.15),
                    rz=sr * self.rng.uniform(0.62, 0.88),
                    dir_vec=out_dir,
                    cavity_ao=cavity_ao,
                    height_ao=height_ao,
                    tone_seed=self.rng.random(),
                    jaggedness=0.35,
                )

    # ------------------------------------------------------------------ 2. Old Oak
    def build_old_oak(self) -> None:
        """Wide gnarled spreading ancient English Oak (~9.2 m wide x 10.0 m tall, deep bough gaps)."""
        trunk_pts = [
            Vector((0.0, 0.0, -0.35)),
            Vector((-0.08, 0.05, 1.2)),
            Vector((0.06, -0.06, 2.6)),
            Vector((-0.04, 0.04, 4.5)),
            Vector((0.05, 0.02, 6.2)),
        ]
        self.add_tube(trunk_pts, [0.46, 0.36, 0.30, 0.20, 0.09], sides=6)

        # Wide heavy horizontal spreading oak boughs & gnarled multi-tier crown lobes
        lobes = [
            (0.0,   0.0,  8.55, 2.45, 1.35, 56),
            (2.85,  0.40, 5.45, 2.25, 1.45, 52),
            (-2.75, 0.85, 5.85, 2.20, 1.45, 50),
            (0.85, -2.75, 5.20, 2.15, 1.35, 48),
            (-1.55,-2.35, 4.70, 2.05, 1.30, 44),
            (1.95,  2.35, 6.45, 2.05, 1.40, 46),
            (-2.40,-1.20, 6.95, 1.95, 1.35, 42),
            (2.55, -1.55, 6.65, 1.90, 1.30, 40),
            (-0.65, 2.65, 4.85, 2.00, 1.25, 42),
        ]
        for l_idx, (lx, ly, lz, lrx, lrz, count) in enumerate(lobes):
            lobe_c = Vector((lx, ly, lz))
            if l_idx > 0:
                start_z = max(2.1, min(4.8, lz - 1.9))
                elbow = Vector((lx * 0.55 + self.rng.uniform(-0.3, 0.3),
                                ly * 0.55 + self.rng.uniform(-0.3, 0.3),
                                start_z + (lz - start_z) * 0.45))
                end = Vector((lx * 0.88, ly * 0.88, lz - 0.30))
                self.add_tube([Vector((0.0, 0.0, start_z)), elbow, end], [0.18, 0.11, 0.05], sides=5)

            for _ in range(count):
                u = self.rng.uniform(0.0, tau)
                v = self.rng.uniform(-0.82, 0.92)
                r_frac = self.rng.uniform(0.25, 1.0) ** 0.60
                h_xy = sqrt(max(0.0, 1.0 - v * v))
                sp = lobe_c + Vector((cos(u) * h_xy * lrx * r_frac,
                                      sin(u) * h_xy * lrx * r_frac,
                                      v * lrz * r_frac))
                sp.z = max(2.00, min(9.65, sp.z))
                radial_dist = sqrt(sp.x * sp.x + sp.y * sp.y)
                core_norm = _clamp01(sqrt((radial_dist / 4.6) ** 2 + ((sp.z - 5.6) / 3.9) ** 2))
                cavity_ao = 0.34 + 0.66 * (0.45 * r_frac + 0.55 * core_norm)
                height_ao = 0.46 + 0.54 * _clamp01((sp.z - 1.9) / 7.8)
                out_dir = (sp - Vector((0.0, 0.0, sp.z * 0.82))).normalized()
                sr = self.rng.uniform(0.50, 0.86)
                self.add_leaf_spray(
                    sp,
                    rx=sr * self.rng.uniform(1.10, 1.40),
                    ry=sr * self.rng.uniform(0.88, 1.18),
                    rz=sr * self.rng.uniform(0.58, 0.82),
                    dir_vec=out_dir,
                    cavity_ao=cavity_ao,
                    height_ao=height_ao,
                    tone_seed=self.rng.random(),
                    jaggedness=0.38,
                )

    # ------------------------------------------------------------------ 3. Norway Spruce
    def build_spruce(self) -> None:
        """Full-skirted tiered conical Norway Spruce (~5.6 m wide x 10.0 m tall, drooping bough whorls)."""
        trunk_pts = [
            Vector((0.0, 0.0, -0.35)),
            Vector((0.02, -0.02, 2.5)),
            Vector((-0.02, 0.02, 5.5)),
            Vector((0.01, 0.0, 8.2)),
            Vector((0.0, 0.0, 9.85)),
        ]
        self.add_tube(trunk_pts, [0.24, 0.18, 0.12, 0.06, 0.02], sides=6)

        # 16 staggered drooping bough whorls from Z=1.15 m up to the tapered spire at Z=9.85 m
        num_tiers = 16
        for t_idx in range(num_tiers):
            frac = t_idx / float(num_tiers - 1)  # 0 = lowest wide skirt, 1 = spire tip
            z_base = 1.25 + frac * 8.35
            # Natural full-skirted Norway Spruce taper with slight organic irregularity
            max_r = (2.75 * ((1.0 - frac * 0.92) ** 0.78) + 0.18) * self.rng.uniform(0.88, 1.12)
            branches = max(3, int(round(8 - frac * 4.5)))
            phase = t_idx * 2.39996 + self.rng.uniform(-0.25, 0.25)

            for b in range(branches):
                ang = phase + b * (tau / branches) + self.rng.uniform(-0.22, 0.22)
                b_len = max_r * self.rng.uniform(0.76, 1.12)
                droop = -0.32 * (1.0 - frac * 0.7) * (b_len / 2.6)
                b_dir = Vector((cos(ang), sin(ang), droop * 0.25)).normalized()

                # Place 3..4 overlapping feathered needle-bough sprays along each drooping whorl branch
                segs = 4 if b_len > 1.35 else (3 if b_len > 0.65 else 2)
                for s in range(segs):
                    st = (s + 0.55) / float(segs)
                    r_here = b_len * st
                    z_here = z_base + droop * (st ** 1.35) + self.rng.uniform(-0.14, 0.16)
                    sp = Vector((cos(ang) * r_here, sin(ang) * r_here, z_here))
                    # Spruce interior near trunk is very dark shadow; outer drooping skirt tips catch sun
                    cavity_ao = 0.34 + 0.66 * (0.72 * st + 0.28 * frac)
                    height_ao = 0.44 + 0.56 * _clamp01((z_here - 1.0) / 8.8)
                    sr = (0.36 + 0.26 * (1.0 - frac * 0.62)) * (0.72 + 0.36 * (1.0 - 0.35 * st))
                    self.add_leaf_spray(
                        sp,
                        rx=sr * self.rng.uniform(1.20, 1.55),
                        ry=sr * self.rng.uniform(0.88, 1.15),
                        rz=sr * self.rng.uniform(0.42, 0.62),
                        dir_vec=b_dir,
                        cavity_ao=cavity_ao,
                        height_ao=height_ao,
                        tone_seed=self.rng.random(),
                        jaggedness=0.40,
                    )

        # Tapered spire crown tip
        self.add_leaf_spray(
            Vector((0.0, 0.0, 9.72)),
            rx=0.26, ry=0.26, rz=0.52,
            dir_vec=UP, cavity_ao=0.96, height_ao=1.0,
            tone_seed=self.rng.random(), jaggedness=0.34,
        )

    # ------------------------------------------------------------------ 4. Silver Birch
    def build_silver_birch(self) -> None:
        """Tall airy graceful Silver Birch (~6.6 m wide x 10.0 m tall, visible slender lower trunk)."""
        # Graceful slightly curving slender birch trunk (clearly visible from Z=0..3.6 m)
        trunk_pts = [
            Vector((0.0, 0.0, -0.35)),
            Vector((0.06, 0.04, 1.8)),
            Vector((0.10, -0.05, 3.8)),
            Vector((0.04, -0.08, 6.0)),
            Vector((-0.03, 0.02, 8.2)),
        ]
        self.add_tube(trunk_pts, [0.22, 0.17, 0.13, 0.08, 0.035], sides=6)

        # Airy, slightly weeping, multi-tiered delicate crown lobes (higher start Z ~3.0 m)
        lobes = [
            (0.0,   0.0,  8.80, 1.80, 1.25, 46),
            (1.65,  0.55, 7.25, 1.65, 1.35, 42),
            (-1.55, 0.85, 7.50, 1.60, 1.30, 40),
            (0.45, -1.75, 6.75, 1.60, 1.35, 38),
            (-1.25,-1.45, 6.10, 1.55, 1.30, 36),
            (1.90, -0.95, 5.55, 1.50, 1.25, 34),
            (-1.85, 0.25, 5.20, 1.45, 1.20, 32),
            (0.85,  1.85, 5.75, 1.50, 1.25, 34),
            (-0.35,-1.95, 4.55, 1.35, 1.10, 28),
        ]
        for l_idx, (lx, ly, lz, lrx, lrz, count) in enumerate(lobes):
            lobe_c = Vector((lx, ly, lz))
            if l_idx > 0:
                start_z = max(2.8, min(6.2, lz - 2.1))
                mid = Vector((lx * 0.45, ly * 0.45, 0.55 * start_z + 0.45 * lz + 0.35))
                end = Vector((lx * 0.82, ly * 0.82, lz - 0.15))
                self.add_tube([Vector((0.05, -0.02, start_z)), mid, end], [0.085, 0.05, 0.025], sides=5)

            for _ in range(count):
                u = self.rng.uniform(0.0, tau)
                v = self.rng.uniform(-0.85, 0.90)
                r_frac = self.rng.uniform(0.32, 1.0) ** 0.58
                h_xy = sqrt(max(0.0, 1.0 - v * v))
                sp = lobe_c + Vector((cos(u) * h_xy * lrx * r_frac,
                                      sin(u) * h_xy * lrx * r_frac,
                                      v * lrz * r_frac))
                sp.z = max(2.85, min(9.75, sp.z))
                radial_dist = sqrt(sp.x * sp.x + sp.y * sp.y)
                core_norm = _clamp01(sqrt((radial_dist / 3.3) ** 2 + ((sp.z - 6.5) / 3.4) ** 2))
                cavity_ao = 0.40 + 0.60 * (0.45 * r_frac + 0.55 * core_norm)
                height_ao = 0.52 + 0.48 * _clamp01((sp.z - 2.8) / 7.0)
                out_dir = (sp - Vector((0.0, 0.0, sp.z * 0.92))).normalized()
                sr = self.rng.uniform(0.38, 0.64)
                self.add_leaf_spray(
                    sp,
                    rx=sr * self.rng.uniform(0.95, 1.25),
                    ry=sr * self.rng.uniform(0.85, 1.10),
                    rz=sr * self.rng.uniform(0.80, 1.15),  # slightly pendant birch leaf clusters
                    dir_vec=out_dir,
                    cavity_ao=cavity_ao,
                    height_ao=height_ao,
                    tone_seed=self.rng.random(),
                    jaggedness=0.38,
                )

    def export(self, name: str) -> None:
        mesh = bpy.data.meshes.new(name)
        mesh.from_pydata(self.verts, [], self.faces)
        mesh.update()

        mat_bark = bpy.data.materials.new("Bark")
        mat_crown = bpy.data.materials.new("Crown")
        mesh.materials.append(mat_bark)
        mesh.materials.append(mat_crown)
        for poly, m_idx in zip(mesh.polygons, self.face_mats):
            poly.material_index = m_idx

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
        pts = [v.co for v in mesh.vertices]
        bounds_cm = [
            round(min(p.x for p in pts) * 100), round(max(p.x for p in pts) * 100),
            round(min(p.y for p in pts) * 100), round(max(p.y for p in pts) * 100),
            round(min(p.z for p in pts) * 100), round(max(p.z for p in pts) * 100),
        ]
        tris = sum(len(f) - 2 for f in self.faces)
        print(f"Exported {name}: verts={len(self.verts)} tris={tris} bounds_cm={bounds_cm}", flush=True)
        bpy.data.objects.remove(obj, do_unlink=True)
        bpy.data.meshes.remove(mesh, do_unlink=True)
        bpy.data.materials.remove(mat_bark)
        bpy.data.materials.remove(mat_crown)


def main() -> None:
    bpy.ops.wm.read_factory_settings(use_empty=True)

    b_beech = FarCrownBuilder(seed=7201, crown_center_z=5.6)
    b_beech.build_english_beech()
    b_beech.export("SM_FarCrown_EnglishBeech")

    b_oak = FarCrownBuilder(seed=7202, crown_center_z=5.4)
    b_oak.build_old_oak()
    b_oak.export("SM_FarCrown_OldOak")

    b_spruce = FarCrownBuilder(seed=7203, crown_center_z=4.6)
    b_spruce.build_spruce()
    b_spruce.export("SM_FarCrown_Spruce")

    b_birch = FarCrownBuilder(seed=7204, crown_center_z=6.2)
    b_birch.build_silver_birch()
    b_birch.export("SM_FarCrown_SilverBirch")


if __name__ == "__main__":
    main()

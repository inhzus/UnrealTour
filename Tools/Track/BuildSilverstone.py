"""Build the GP survey and runtime geometry from the supplied Blender GLB.
Run with Python 3, NumPy, SciPy and Pillow. See README.md and CREDITS.md.
This is a data reader for one known export, not a general glTF importer.
"""

import hashlib
import io
import json
import struct
import sys
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.interpolate import CubicSpline
from scipy.ndimage import gaussian_filter1d as blur
from scipy.signal import find_peaks
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

# Only parse the reviewed asset. The nodes share a +90 degree rotation
# around X. Accessor XY is already the map in clockwise screen space.
with open(sys.argv[1], "rb") as f:
    if (
        hashlib.sha256(f.read()).hexdigest()
        != "2dcf28cbe7a3f7831bb0331db7a6f6965bc990e0d3768c620252d0dbf6141a9e"
    ):
        raise ValueError(
            "Expected Silverstone Circuit 2024 layout, Blender glTF export v4.4.56"
        )
    f.seek(12)
    length, tag = struct.unpack("<II", f.read(8))
    j = json.loads(f.read(length))
    f.read(8)
    raw = f.read()


def read(i):
    a = j["accessors"][i]
    v = j["bufferViews"][a["bufferView"]]
    return np.frombuffer(
        raw,
        dtype={5126: "f", 5123: "H", 5125: "I", 5121: "B"}[a["componentType"]],
        offset=v.get("byteOffset", 0) + a.get("byteOffset", 0),
        count=a["count"] * dict(VEC3=3, VEC2=2, SCALAR=1, VEC4=4)[a["type"]],
    ).reshape(a["count"], -1)


pr = {p["material"]: p for m in j["meshes"] for p in m["primitives"]}


def mesh(i):
    p = pr[i]
    a = p["attributes"]
    return (
        read(a["POSITION"]),
        read(p["indices"]).reshape(-1, 3),
        read(a["TEXCOORD_0"]) if "TEXCOORD_0" in a else None,
    )


# Weld UV seams at centimetre precision. Connected edges with constant
# longitudinal texture coordinates form a cross-section of the asphalt.
# The longest chord supplies its midpoint and width.
v, t, u = mesh(55)
e = np.concatenate([t[:, [0, 1]], t[:, [1, 2]], t[:, [0, 2]]])
e = e[abs(u[e[:, 0], 1] - u[e[:, 1], 1]) < 0.0001]
points, index = np.unique(v.round(2), axis=0, return_inverse=True)
e = index[e]
nc, ids = connected_components(
    coo_matrix((np.ones(len(e)), e.T), shape=(len(points),) * 2), directed=False
)
rows = []
for i in range(nc):
    p = points[ids == i]
    if len(p) > 1:
        n = np.linalg.norm(p[:, None, :2] - p[None, :, :2], axis=-1)
        a, b = np.unravel_index(n.argmax(), n.shape)
        rows.append([*((p[a] + p[b]) / 2), n.max()])
r = np.array(rows)

# Ordering guide in source XY, excluding the national and international links.
guide = np.array(
    [
        [-370, 220],
        [-240, 38],
        [-213, 9],
        [-178, -5],
        [-115, -7],
        [-20, 3],
        [35, -8],
        [95, -44],
        [200, -140],
        [222, -151],
        [247, -138],
        [270, -55],
        [284, -34],
        [307, -31],
        [325, -44],
        [352, -142],
        [353, -195],
        [337, -232],
        [-145, -640],
        [-180, -655],
        [-220, -650],
        [-246, -620],
        [-252, -543],
        [-274, -511],
        [-311, -501],
        [-348, -518],
        [-360, -560],
        [-343, -610],
        [-292, -708],
        [-221, -782],
        [-165, -812],
        [-91, -828],
        [250, -865],
        [308, -855],
        [356, -817],
        [384, -753],
        [414, -612],
        [429, -390],
        [471, -285],
        [479, -250],
        [451, -137],
        [459, -82],
        [503, -11],
        [504, 34],
        [487, 65],
        [384, 150],
        [354, 205],
        [127, 662],
        [40, 800],
        [-5, 841],
        [-64, 855],
        [-117, 836],
        [-155, 790],
        [-202, 700],
        [-350, 541],
        [-365, 530],
        [-381, 533],
        [-413, 561],
        [-443, 564],
        [-474, 544],
        [-509, 470],
        [-514, 421],
        [-495, 390],
        [-370, 220],
    ]
)


def arc(xy):
    return np.r_[0, np.cumsum(np.linalg.norm(np.diff(xy[:, :2], axis=0), axis=1))]


g = arc(guide)
grid = np.arange(0, g[-1], 0.1)


def fit(reference, tolerance, smoothing):
    dist, idx = cKDTree(reference).query(rows[:, :2])
    # Omit a spur inside the Abbey pit merge and narrow painted drains.
    x, y, _, widths = rows.T
    spur = (x < -190) & (x > -213) & (y > 3) & (y < 13)
    keep = ~spur & (dist < tolerance) & (widths > 11.6) & (widths < 17.9)
    r = rows[keep][np.argsort(idx[keep])].astype(float)
    r = r[np.r_[True, np.linalg.norm(np.diff(r[:, :2], axis=0), axis=1) > 0.4]]
    r = np.vstack([r, r[0]])
    d = arc(r)
    grid = np.linspace(0, d[-1], 24000, endpoint=False)
    curve = CubicSpline(d, r, bc_type="periodic")(grid)
    curve[:, 3] = np.interp(grid, d, r[:, 3])
    return blur(curve, smoothing, axis=0, mode="wrap")


# The second pass recovers long straights and rejects branch roads.
rows = r
guide_xy = CubicSpline(g, guide, bc_type="periodic")(grid)
fine = fit(guide_xy, 9, 34)
fine = fit(fine[:, :2], 3.5, 32)
# The bridge and timing gantry straddle station zero.
fine = np.roll(
    fine, -np.linalg.norm(fine[:, :2] - [-370, 220], axis=1).argmin(), axis=0
)
fine = np.vstack([fine, fine[0]])
d = arc(fine)
print("fitted length", d[-1])
N = 2946
samples = CubicSpline(d, fine, bc_type="periodic")(
    np.linspace(0, d[-1], N, endpoint=False)
)
forward = samples[1, :2] - samples[-1, :2]
a, b = forward / np.linalg.norm(forward)
rot = np.array([[a, -b], [b, a]]) * (5891 / d[-1])


def transform(v):
    return (v[:, :2] - samples[0, :2]) @ rot + [0, -100]


xy = transform(samples)
delta = np.roll(xy, -1, axis=0) - np.roll(xy, 1, axis=0)
ang = np.unwrap(np.arctan2(delta[:, 1], delta[:, 0]))
k = blur(np.diff(ang, append=ang[0] + 2 * np.pi) / 2, 5, mode="wrap")
print("curvature peaks (station,radius,x,y)")
for i in find_peaks(abs(k), distance=28, height=0.0015)[0]:
    print(i * 2, round(1 / k[i]), samples[i, :2].round())
print("bounds", xy.min(0), xy.max(0))


# Source surfaces are in metres, Z down. Flatten relative to the
# local surveyed ground so walls and stands follow the physics plane.
root = Path(__file__).resolve().parents[2]
dest = root / "Content" / "Silverstone"
dest.mkdir(parents=True, exist_ok=True)
textures = root / "Saved" / "SilverstoneImport"
textures.mkdir(parents=True, exist_ok=True)
ground = np.unique(np.vstack([mesh(i)[0] for i in [55, 52, 32, 58, 59]]), axis=0)
terrain = cKDTree(ground[:, :2])
route = cKDTree(samples[:, :2])
rails = np.vstack([mesh(i)[0] for i in (0, 1, 2, 13, 31, 34)])
walls = cKDTree(rails[:, :2])
side = np.c_[-delta[:, 1], delta[:, 0]] @ rot.T
side /= np.linalg.norm(side, axis=1)[:, None]
width = samples[:, 3] * 0.5 * 5891 / d[-1]
clearance = []
for sign in (-1, 1):
    distance, idx = walls.query(samples[:, :2] + sign * side * 6)
    clearance.append(np.clip(blur(distance + 6, 2, mode="wrap"), width + 1, 65))
with (root / "Source/UnrealTour/Track/Silverstone.inl").open("w", newline="\n") as out:
    print("// Generated by BuildSilverstone.py. CC BY 4.0, see CREDITS.md.", file=out)
    for row in np.c_[xy, width, *clearance]:
        print("{" + ",".join(f"{x*100:.3f}" for x in row) + "},", file=out)
print(
    "width range",
    2 * width.min(),
    2 * width.max(),
    "minimum wall distance",
    walls.query(samples[:, :2])[0].min(),
)
# Game-side texture parameter uses the source material index for lookup.
layers = [
    0,
    1,
    2,
    3,
    8,
    13,
    16,
    17,
    18,
    19,
    20,
    21,
    23,
    24,
    25,
    26,
    27,
    29,
    31,
    32,
    33,
    34,
    35,
    36,
    37,
    38,
    39,
    40,
    41,
    42,
    44,
    46,
    49,
    50,
    51,
    52,
    55,
    56,
    59,
    67,
    68,
]
flat = {32: -2, 52: -1, 55: -3, 44: -0.6, 56: -0.5, 59: -3.5}
with (dest / "Venue.bin").open("wb") as out:
    out.write(struct.pack("<II", 2024, len(layers)))
    for i in layers:
        v, tri, uv = mesh(i)
        mat = j["materials"][i]
        ix = mat["pbrMetallicRoughness"]["baseColorTexture"]["index"]
        img = j["images"][j["textures"][ix]["source"]]
        bv = j["bufferViews"][img["bufferView"]]
        o = bv["byteOffset"]
        tex = Image.open(io.BytesIO(raw[o : o + bv["byteLength"]])).convert("RGBA")
        # The asphalt atlas also contains a pit-lane graphic. Only tile the
        # clean asphalt swatch under the world-mapped runoff and access roads.
        if i == 55:
            tex = tex.crop((20, 0, 148, 512))
        if i not in [8, 17, 67, 68]:
            tex.putalpha(255)
        tex.save(textures / f"T_SS_{i}.png")
        if i in flat:
            h = np.full(len(v), flat[i])
        else:
            ds, ix = terrain.query(v[:, :2], k=8)
            weights = 1 / (1 + ds**2)
            h = (
                np.sum(ground[ix, 2] * weights, axis=1) / weights.sum(axis=1) - v[:, 2]
            ) * 100
        n = read(pr[i]["attributes"]["NORMAL"])
        norm = np.c_[n[:, :2] @ rot, -n[:, 2]]
        if i in flat:
            norm[:] = [0, 0, 1]
        # Indexed, split-normal geometry. Preserve original texture seams.
        data = np.c_[transform(v) * 100, h, uv].astype("<f4")
        normals = np.clip(norm * 127, -127, 127).astype("i1")
        out.write(struct.pack("<III", i, len(v), tri.size))
        out.write(data.tobytes())
        out.write(normals.tobytes())
        out.write(tri.astype("<i4").tobytes())
    # Sample the source tree belts without importing flat billboard geometry.
    trees = np.unique(np.round(mesh(66)[0][:, :2] / 8), axis=0) * 8
    stands = cKDTree(
        np.vstack([mesh(i)[0] for i in (16, 17, 23, 36, 39, 46, 68)])[:, :2]
    )
    trees = trees[
        (stands.query(trees)[0] > 12)
        & (route.query(trees)[0] > 45)
        & (walls.query(trees)[0] > 9)
    ]
    out.write(struct.pack("<I", len(trees)))
    out.write((transform(trees) * 100).astype("<f4").tobytes())
    print(len(trees), "tree sites")

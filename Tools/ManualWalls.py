"""Intersect the six rendered Armco layers with a 50 cm horizontal plane.
Outputs shortest edge-to-wall distances per centreline station in metres.
Requires NumPy and SciPy. Only used for offline geometry review.
"""
from pathlib import Path
import struct
import numpy as np
from scipy.spatial import cKDTree

root = Path(__file__).resolve().parents[1]


def sections():
    with (root/'Content/Silverstone/Venue.bin').open('rb') as file:
        assert struct.unpack('<ii', file.read(8)) == (2024, 41)
        for _ in range(41):
            layer, count, size = struct.unpack('<iii', file.read(12))
            if layer not in (0, 1, 2, 13, 31, 34):
                file.seek(23*count+4*size, 1)
                continue
            xyz = np.fromfile(file, '<f4', count*5).reshape(-1, 5)[:, :3]/100
            file.seek(3*count, 1)
            tri = xyz[np.fromfile(file, '<i4', size)].reshape(-1, 3, 3)
            nxt = np.roll(tri, -1, axis=1)
            crosses = (tri[:, :, 2] < .5) != (nxt[:, :, 2] < .5)
            a = tri[crosses]
            d = nxt[crosses]-a
            yield (a[:, :2]+d[:, :2]*((.5-a[:, 2])/d[:, 2])[:, None]).reshape(-1, 2, 2)


def measure():
    survey = root/'Source/UnrealTour/Track/Silverstone.inl'
    road = np.array([list(map(float, line.strip('{},').split(',')))
                     for line in survey.read_text().splitlines() if line.startswith('{')])/100
    centre = road[:, :2]
    right = (np.roll(centre, -1, axis=0)-np.roll(centre, 1, axis=0))[:, ::-1]*[-1, 1]
    right /= np.linalg.norm(right, axis=1)[:, None]
    half = right*road[:, 2:3]
    samples = np.vstack([centre-half, centre+half, centre])
    segments = np.vstack(list(sections()))
    mid = segments.mean(axis=1)
    radius = np.linalg.norm(segments[:, 1]-mid, axis=1).max()
    tree = cKDTree(mid)
    result = []
    for pos, nearest in zip(samples, tree.query(samples)[0]):
        # A segment closer than this midpoint cannot have a more distant
        # midpoint than nearest + the longest half segment.
        a, b = segments[tree.query_ball_point(pos, nearest+radius+.001)].transpose(1, 0, 2)
        d = b-a
        t = ((pos-a)*d).sum(axis=1)/np.maximum(1.e-12, (d*d).sum(axis=1))
        result.append(np.linalg.norm(pos-a-d*t.clip(0, 1)[:, None], axis=1).min())
    return np.array(result).reshape(3, -1).T


if __name__ == '__main__':
    gaps = measure()
    print('Min left, right, centre', gaps.min(axis=0), 'at rows', gaps.argmin(axis=0))
    np.savetxt(root/'Saved/Manual/walls.csv', gaps, delimiter=',', fmt='%.3f')

# SPDX-License-Identifier: GPL-3.0-only
"""Check mesh topology and sampled rigid contacts. Dimensions in mm."""
from pathlib import Path
import trimesh as tm
import numpy as np
from itertools import product, combinations
from trimesh.transformations import translation_matrix as move, rotation_matrix


def rotate(degrees, axis):
    return rotation_matrix(np.deg2rad(degrees), axis)


parts = {}
for name in ('carrier', 'carrier_mirror', 'deck', 'thigh', 'shin', 'coupon'):
    mesh = tm.load_mesh(Path('print') / (name + '.stl'))
    assert mesh.is_volume and mesh.body_count == 1, name
    print(name, round(mesh.volume/1000, 1), 'cm³')
    parts[name] = mesh


def case():
    return tm.creation.box([19.7, 37.9, 40.7]).apply_translation([0, -23.95, -9.85])


# Left side, front and rear. Right is a reflection. Horn screws, harness,
# electronics and servo ears are excluded. Check non-mating groups.
for end, a, h, k in product([1,-1], [-13,-5.0112,7], [6,29.36,46], [20,57.244,88]):
    mirror = np.diag([end, 1, 1, 1])
    roll = move([0,58,0]) @ rotate(a,[1,0,0]) @ move([0,-58,0])
    hip = roll @ move([166*end,95,0])
    thigh = hip @ rotate(h,[0,1,0])
    knee = thigh @ move([0,47.4,-124])
    items = [
        parts['deck'], case().apply_transform(mirror @ move([130,58,0]) @ rotate(-90,[0,0,1])),
        parts['carrier'].copy().apply_transform(roll @ mirror), case().apply_transform(hip),
        parts['thigh'].copy().apply_transform(thigh), case().apply_transform(knee),
        parts['shin'].copy().apply_transform(knee @ rotate(-k,[0,1,0]))]
    for (i,m),(j,n) in combinations(enumerate(items),2):
        overlap = np.minimum(m.bounds[1],n.bounds[1])-np.maximum(m.bounds[0],n.bounds[0])
        if min(overlap) > 0.01:
            v = m.intersection(n, engine='manifold').volume
            assert v < 0.1, (end,a,h,k,i,j,v)
print('54 sampled leg poses passed')

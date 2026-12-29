# -*- coding: utf-8 -*-
"""Binary STL reading and the derived data the 3-D view draws (no Qt here)."""
from __future__ import annotations

from typing import Tuple

import numpy as np

_STL_DTYPE = np.dtype([('normal', '<f4', (3,)), ('v', '<f4', (3, 3)), ('attr', '<u2')])
# One GPU vertex: position (m) + unit normal scaled to int16 (4th component pads to 20 B)
GPU_VERTEX = np.dtype([('p', '<f4', (3,)), ('n', '<i2', (4,))])


def read_stl(path: str) -> np.ndarray:
    """All triangles of a binary STL, (N, 3, 3) float32, exactly as stored."""
    with open(path, 'rb') as fp:
        raw = fp.read()
    if len(raw) < 84:
        raise ValueError('not a binary STL: %s' % path)
    count = int(np.frombuffer(raw, dtype='<u4', count=1, offset=80)[0])
    if len(raw) < 84 + count * _STL_DTYPE.itemsize:
        raise ValueError('truncated STL: %s' % path)
    return np.array(np.frombuffer(raw, dtype=_STL_DTYPE, offset=84, count=count)['v'])


def _pack(a: np.ndarray) -> np.ndarray:
    """(N, 3) non-negative integers < 2**21 -> one sortable int64 per row."""
    return (a[:, 0] << 42) | (a[:, 1] << 21) | a[:, 2]


def corner_normals(tris: np.ndarray, crease_deg: float = 30.0) -> np.ndarray:
    """Per-corner normals, (N, 3, 3): curved faces shade smoothly, edges stay sharp.

    Each corner averages the area-weighted normals of the triangles that touch the
    same point and are within ``crease_deg`` of its own triangle.
    """
    if tris.shape[0] == 0:
        return np.zeros((0, 3, 3), dtype=np.float32)
    weighted = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    unit = weighted / np.maximum(np.linalg.norm(weighted, axis=1), 1e-30)[:, None]

    # Corners on the same micrometre are the same point (21 bits per axis: up to 2 m)
    verts = tris.reshape(-1, 3)
    grid = np.rint((verts - verts.min(axis=0)).astype(np.float64) * 1e6).astype(np.int64)
    key = _pack(grid)
    order = np.argsort(key)
    key = key[order]
    face = order // 3
    unit, weighted = unit[face], weighted[face]
    total = weighted.copy()

    ends = np.append(np.flatnonzero(key[1:] != key[:-1]) + 1, key.size)
    sizes = np.diff(np.append(0, ends))
    after = np.repeat(ends, sizes) - np.arange(key.size) - 1   # corners left in the group
    cos_crease = np.cos(np.radians(crease_deg))
    step = 1
    i = np.flatnonzero(after >= step)
    while i.size:                       # compare every corner with the step-th next one
        near = np.einsum('ij,ij->i', unit[i], unit[i + step]) > cos_crease
        a = i[near]
        b = a + step
        total[a] += weighted[b]
        total[b] += weighted[a]
        step += 1
        i = i[after[i] >= step]

    out = np.empty_like(total)
    out[order] = total / np.maximum(np.linalg.norm(total, axis=1), 1e-30)[:, None]
    return out.reshape(-1, 3, 3)


def gpu_vertices(path: str) -> np.ndarray:
    """Every triangle of the file as ``GPU_VERTEX`` records, three per triangle."""
    tris = read_stl(path)
    out = np.zeros(tris.shape[0] * 3, dtype=GPU_VERTEX)
    out['p'] = tris.reshape(-1, 3)
    out['n'][:, :3] = np.rint(corner_normals(tris).reshape(-1, 3) * 32767.0)
    return out


def simplified(path: str, max_tris: int) -> Tuple[np.ndarray, np.ndarray]:
    """At most about ``max_tris`` triangles + unit face normals.

    Only for the QPainter fallback used on computers without GPU acceleration.
    """
    tris = read_stl(path)
    if tris.shape[0] > max_tris > 0:
        # Fast deterministic spatial clustering
        vmin = tris.min(axis=(0, 1))
        vmax = tris.max(axis=(0, 1))
        diag = max(float(np.linalg.norm(vmax - vmin)), 1e-5)
        verts = tris.reshape(-1, 3).astype(np.float64)
        orig_fn = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])

        lo, hi = diag * 0.004, diag * 0.085
        best = tris
        for _ in range(7):
            eps = 0.5 * (lo + hi)
            q = np.floor((verts - vmin) / eps).astype(np.int64)
            _, inv = np.unique(_pack(q), return_inverse=True)
            nc = int(inv.max()) + 1
            cnt = np.bincount(inv, minlength=nc).astype(np.float64)
            rep = np.column_stack([
                np.bincount(inv, weights=verts[:, ax], minlength=nc) / cnt
                for ax in range(3)
            ])
            f_idx = inv.reshape(-1, 3)
            ok = ((f_idx[:, 0] != f_idx[:, 1]) & (f_idx[:, 1] != f_idx[:, 2])
                  & (f_idx[:, 2] != f_idx[:, 0]))
            f_sub = f_idx[ok]
            o_sub = orig_fn[ok]
            _, uidx = np.unique(_pack(np.sort(f_sub, axis=1)), return_index=True)
            uidx.sort()
            f_sub = f_sub[uidx]
            o_sub = o_sub[uidx]
            cand = rep[f_sub]
            nfn = np.cross(cand[:, 1] - cand[:, 0], cand[:, 2] - cand[:, 0])
            keep = np.linalg.norm(nfn, axis=1) > 1e-12
            cand, nfn, o_sub = cand[keep], nfn[keep], o_sub[keep]
            flip = np.einsum('ij,ij->i', nfn, o_sub) < 0.0
            if np.any(flip):
                cand[flip] = cand[flip][:, [0, 2, 1], :]
            best = cand.astype(np.float32)
            if best.shape[0] > max_tris:
                lo = eps
            else:
                hi = eps
        tris = best

    fn = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    nrm = np.linalg.norm(fn, axis=1, keepdims=True)
    valid = nrm[:, 0] > 1e-12
    return tris[valid], (fn[valid] / nrm[valid]).astype(np.float32)

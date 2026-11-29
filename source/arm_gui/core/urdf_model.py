# -*- coding: utf-8 -*-
"""Lightweight XML URDF & binary STL loader + 3D forward-kinematics evaluator.

Used by the built-in 3D URDF Preview dialog and external integrations so switching
between ``'none'`` (No Gripper) and ``'ps_cafr'`` (PS-CAFR 3-Finger Metamaterial Gripper)
loads and evaluates the exact corresponding ``.urdf`` model.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
import os
import struct
from typing import Dict, List, Optional, Sequence, Tuple
import xml.etree.ElementTree as ET

import numpy as np

from .apppaths import res_path
from . import kinematics_chain as _chain


URDF_FILENAME_BY_MODE: Dict[str, str] = {
    _chain.GRIPPER_MODE_NONE: 'daran_4dof_no_gripper.urdf',
    _chain.GRIPPER_MODE_PS_CAFR: 'daran_4dof_ps_cafr.urdf',
}


def get_urdf_path(mode: Optional[str] = None) -> str:
    """Resolve the absolute path of the URDF file for ``mode``."""
    norm = _chain.normalize_gripper_mode(mode)
    return res_path('urdf', URDF_FILENAME_BY_MODE[norm])


@dataclass
class UrdfJoint:
    name: str
    jtype: str
    parent: str
    child: str
    xyz: Tuple[float, float, float]
    rpy: Tuple[float, float, float]
    axis: np.ndarray
    lower: float = 0.0
    upper: float = 0.0
    mimic_joint: Optional[str] = None
    mimic_multiplier: float = 1.0
    mimic_offset: float = 0.0


@dataclass
class UrdfMeshVisual:
    link_name: str
    tris_m: np.ndarray          # (N, 3, 3) float32 in link-local metres
    normals: np.ndarray         # (N, 3) float32 unit face normals
    rgba: Tuple[float, float, float, float]


@dataclass
class UrdfRobotModel:
    name: str
    urdf_path: str
    root_links: List[str]
    all_links: List[str]
    children_map: Dict[str, List[UrdfJoint]]
    visuals: Dict[str, UrdfMeshVisual]
    joint_limits_rad: Dict[str, Tuple[float, float]]

    def compute_link_transforms(
        self,
        motor_deg: Sequence[float],
        gripper_motor_deg: float = 405.0,
    ) -> Dict[str, np.ndarray]:
        """Evaluate 4x4 link transforms (metres, in ``world`` frame) for GUI motor angles."""
        q_map: Dict[str, float] = {
            f'joint{i + 1}': math.radians(float(motor_deg[i]))
            for i in range(min(4, len(motor_deg)))
        }
        g_clamped = max(0.0, min(810.0, float(gripper_motor_deg)))
        q_map['gripper_scroll_joint'] = math.radians(g_clamped / 3.0)

        transforms: Dict[str, np.ndarray] = {
            r: np.eye(4, dtype=np.float64) for r in self.root_links
        }
        queue = list(self.root_links)
        while queue:
            parent = queue.pop(0)
            t_parent = transforms[parent]
            for j in self.children_map.get(parent, ()):
                t_org = np.eye(4, dtype=np.float64)
                t_org[:3, :3] = _rpy_to_mat(*j.rpy)
                t_org[:3, 3] = j.xyz

                if j.mimic_joint is not None and j.name not in q_map:
                    q_val = q_map.get(j.mimic_joint, 0.0) * j.mimic_multiplier + j.mimic_offset
                else:
                    q_val = q_map.get(j.name, 0.0)

                t_mot = np.eye(4, dtype=np.float64)
                if j.jtype in ('revolute', 'continuous'):
                    t_mot[:3, :3] = _axis_angle_mat(j.axis, q_val)
                elif j.jtype == 'prismatic':
                    t_mot[:3, 3] = j.axis * q_val

                transforms[j.child] = t_parent @ t_org @ t_mot
                queue.append(j.child)
        return transforms


_MODEL_CACHE: Dict[Tuple[str, int], UrdfRobotModel] = {}


def _rpy_to_mat(r: float, p: float, y: float) -> np.ndarray:
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp,     cp * sr,                cp * cr],
    ], dtype=np.float64)


def _axis_angle_mat(axis: np.ndarray, q: float) -> np.ndarray:
    ux, uy, uz = float(axis[0]), float(axis[1]), float(axis[2])
    c, s = math.cos(q), math.sin(q)
    oc = 1.0 - c
    return np.array([
        [c + ux * ux * oc,      ux * uy * oc - uz * s, ux * uz * oc + uy * s],
        [uy * ux * oc + uz * s, c + uy * uy * oc,      uy * uz * oc - ux * s],
        [uz * ux * oc - uy * s, uz * uy * oc + ux * s, c + uz * uz * oc],
    ], dtype=np.float64)


def _read_and_decimate_stl(stl_path: str, max_tris: int) -> Tuple[np.ndarray, np.ndarray]:
    with open(stl_path, 'rb') as fp:
        raw = fp.read()
    if len(raw) < 84:
        return np.zeros((0, 3, 3), dtype=np.float32), np.zeros((0, 3), dtype=np.float32)
    n_tri = struct.unpack_from('<I', raw, 80)[0]
    dt = np.dtype([('normal', '<f4', (3,)), ('v', '<f4', (3, 3)), ('attr', '<u2')])
    arr = np.frombuffer(raw, dtype=dt, offset=84, count=n_tri)
    tris = np.array(arr['v'], dtype=np.float32)

    if tris.shape[0] > max_tris > 0:
        # Fast deterministic spatial clustering for smooth 60 FPS QPainter rendering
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
            _, inv = np.unique(q, axis=0, return_inverse=True)
            nc = int(inv.max()) + 1
            cnt = np.bincount(inv, minlength=nc).astype(np.float64)
            rep = np.column_stack([
                np.bincount(inv, weights=verts[:, ax], minlength=nc) / cnt
                for ax in range(3)
            ])
            f_idx = inv.reshape(-1, 3)
            ok = (f_idx[:, 0] != f_idx[:, 1]) & (f_idx[:, 1] != f_idx[:, 2]) & (f_idx[:, 2] != f_idx[:, 0])
            f_sub = f_idx[ok]
            o_sub = orig_fn[ok]
            _, uidx = np.unique(np.sort(f_sub, axis=1), axis=0, return_index=True)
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
    tris = tris[valid]
    normals = (fn[valid] / nrm[valid]).astype(np.float32)
    return tris, normals


def load_urdf_model(mode: Optional[str] = None, max_tris_per_link: int = 1200) -> UrdfRobotModel:
    """Load and cache the ``UrdfRobotModel`` for ``'none'`` or ``'ps_cafr'``."""
    urdf_path = os.path.abspath(get_urdf_path(mode))
    cache_key = (urdf_path, int(max_tris_per_link))
    cached = _MODEL_CACHE.get(cache_key)
    if cached is not None:
        return cached

    if not os.path.exists(urdf_path):
        raise FileNotFoundError(f'URDF file not found: {urdf_path}')

    base_dir = os.path.dirname(urdf_path)
    root = ET.parse(urdf_path).getroot()
    robot_name = root.attrib.get('name', 'daran_4dof')

    materials: Dict[str, Tuple[float, float, float, float]] = {}
    for mat_el in root.findall('material'):
        mname = mat_el.attrib.get('name', '')
        col_el = mat_el.find('color')
        if mname and col_el is not None:
            vals = [float(x) for x in col_el.attrib.get('rgba', '0.75 0.78 0.82 1.0').split()]
            while len(vals) < 4:
                vals.append(1.0)
            materials[mname] = (vals[0], vals[1], vals[2], vals[3])

    all_links: List[str] = []
    visuals: Dict[str, UrdfMeshVisual] = {}
    stl_lod_cache: Dict[str, Tuple[np.ndarray, np.ndarray]] = {}

    for lnk_el in root.findall('link'):
        lname = lnk_el.attrib['name']
        all_links.append(lname)
        vis_el = lnk_el.find('visual')
        if vis_el is None:
            continue
        mesh_el = vis_el.find('geometry/mesh')
        if mesh_el is None:
            continue
        rel_file = mesh_el.attrib.get('filename', '')
        mesh_abs = os.path.normpath(os.path.join(base_dir, rel_file))
        if not os.path.exists(mesh_abs):
            continue
        if mesh_abs not in stl_lod_cache:
            stl_lod_cache[mesh_abs] = _read_and_decimate_stl(mesh_abs, max_tris_per_link)
        tris_m, normals = stl_lod_cache[mesh_abs]

        rgba = (0.75, 0.78, 0.82, 1.0)
        vmat = vis_el.find('material')
        if vmat is not None:
            vcol = vmat.find('color')
            if vcol is not None:
                vals = [float(x) for x in vcol.attrib.get('rgba', '0.75 0.78 0.82 1.0').split()]
                rgba = (vals[0], vals[1], vals[2], vals[3] if len(vals) > 3 else 1.0)
            elif vmat.attrib.get('name') in materials:
                rgba = materials[vmat.attrib['name']]

        visuals[lname] = UrdfMeshVisual(
            link_name=lname,
            tris_m=tris_m,
            normals=normals,
            rgba=rgba,
        )

    children_map: Dict[str, List[UrdfJoint]] = {}
    child_set = set()
    joint_limits_rad: Dict[str, Tuple[float, float]] = {}

    for j_el in root.findall('joint'):
        jname = j_el.attrib['name']
        jtype = j_el.attrib['type']
        parent = j_el.find('parent').attrib['link']
        child = j_el.find('child').attrib['link']
        child_set.add(child)

        org_el = j_el.find('origin')
        xyz = tuple(float(x) for x in org_el.attrib.get('xyz', '0 0 0').split()) if org_el is not None else (0.0, 0.0, 0.0)
        rpy = tuple(float(x) for x in org_el.attrib.get('rpy', '0 0 0').split()) if org_el is not None else (0.0, 0.0, 0.0)

        ax_el = j_el.find('axis')
        ax_raw = np.array([float(x) for x in ax_el.attrib.get('xyz', '0 0 1').split()], dtype=np.float64) if ax_el is not None else np.array([0.0, 0.0, 1.0])
        ax_norm = np.linalg.norm(ax_raw)
        axis = ax_raw / (ax_norm if ax_norm > 1e-12 else 1.0)

        lim_el = j_el.find('limit')
        lo, hi = 0.0, 0.0
        if lim_el is not None:
            lo = float(lim_el.attrib.get('lower', '0.0'))
            hi = float(lim_el.attrib.get('upper', '0.0'))
            joint_limits_rad[jname] = (lo, hi)

        mim_el = j_el.find('mimic')
        m_joint = mim_el.attrib.get('joint') if mim_el is not None else None
        m_mult = float(mim_el.attrib.get('multiplier', '1.0')) if mim_el is not None else 1.0
        m_off = float(mim_el.attrib.get('offset', '0.0')) if mim_el is not None else 0.0

        uj = UrdfJoint(
            name=jname,
            jtype=jtype,
            parent=parent,
            child=child,
            xyz=(xyz[0], xyz[1], xyz[2]),
            rpy=(rpy[0], rpy[1], rpy[2]),
            axis=axis,
            lower=lo,
            upper=hi,
            mimic_joint=m_joint,
            mimic_multiplier=m_mult,
            mimic_offset=m_off,
        )
        children_map.setdefault(parent, []).append(uj)

    root_links = [lnk for lnk in all_links if lnk not in child_set]
    model = UrdfRobotModel(
        name=robot_name,
        urdf_path=urdf_path,
        root_links=root_links,
        all_links=all_links,
        children_map=children_map,
        visuals=visuals,
        joint_limits_rad=joint_limits_rad,
    )
    _MODEL_CACHE[cache_key] = model
    return model

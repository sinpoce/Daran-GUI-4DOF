# -*- coding: utf-8 -*-
"""3-D viewport of the URDF preview: shared scene, mesh loading, QPainter fallback.

``create_canvas`` returns the OpenGL view (:mod:`.urdf_canvas_gl`), which draws every
triangle of the mesh files.  Without GPU acceleration it returns ``SoftCanvas``, which
draws a simplified model and says so on screen.
"""
from __future__ import annotations

import math
import os
import queue
import threading
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
from PySide6.QtCore import QObject, QPointF, Qt, Signal
from PySide6.QtGui import QBrush, QColor, QPainter, QPen
from PySide6.QtWidgets import QWidget

from ..core import stl_mesh
from ..core.urdf_model import UrdfMeshVisual, UrdfRobotModel
from ..i18n import register, tr
from .style import mono_font

# Pose status -> (badge text, colour); see MainWindow._current_urdf_pose_source
_STATUS_BADGE = {
    'live': ('LIVE', QColor(74, 222, 128)),
    'warn': ('NOT FULLY LIVE', QColor(251, 191, 36)),
    'offline': ('OFFLINE PREVIEW', QColor(148, 163, 184)),
}

MeshKey = Tuple[str, int]       # (file, triangle budget); budget 0 = complete GPU mesh


class _MeshStore(QObject):
    """Reads mesh files on one background thread and keeps them for the session."""

    ready = Signal()

    def __init__(self):
        super().__init__()
        self._data: Dict[MeshKey, object] = {}
        self._requested: set = set()
        self._queue: queue.SimpleQueue = queue.SimpleQueue()
        threading.Thread(target=self._run, name='mesh-loader', daemon=True).start()

    def request(self, key: MeshKey) -> None:
        if key not in self._requested:
            self._requested.add(key)
            self._queue.put(key)

    def get(self, key: MeshKey):
        """Mesh data, the exception if reading failed, or None while loading."""
        return self._data.get(key)

    def _run(self) -> None:
        while True:
            path, budget = key = self._queue.get()
            try:
                self._data[key] = (stl_mesh.simplified(path, budget) if budget
                                   else stl_mesh.gpu_vertices(path))
            except Exception as e:      # shown on screen; the other parts still load
                self._data[key] = e
            try:
                self.ready.emit()
            except RuntimeError:        # application is shutting down
                return


_STORE: Optional[_MeshStore] = None


def _store() -> _MeshStore:
    global _STORE
    if _STORE is None:
        _STORE = _MeshStore()
    return _STORE


class SceneMixin:
    """Camera, mouse control and everything but the robot body.

    Mixed into a QWidget; the subclass draws the meshes in ``_paint_model``.
    """

    SIMPLIFIED = False

    def _init_scene(self) -> None:
        self.setMinimumSize(640, 500)
        self.setMouseTracking(True)

        self._model: Optional[UrdfRobotModel] = None
        self._motor_deg: List[float] = [0.0, 0.0, 0.0, 0.0]
        self._grip_deg: float = 405.0
        self._show_frames: bool = True
        self._xray: bool = False
        self._collision_warn: bool = False
        self._status: str = 'offline'

        # Orbit camera parameters (metres, Z-up world frame)
        self._azim: float = -0.68
        self._elev: float = 0.34
        self._dist: float = 1.62
        self._target = np.array([0.04, -0.03, 0.43], dtype=np.float64)
        self._drag_mode: Optional[str] = None
        self._drag_last = QPointF()
        _store().ready.connect(self._on_mesh_ready)

    def set_model(self, model: UrdfRobotModel) -> None:
        self._model = model
        for vis in model.visuals:
            _store().request(self._mesh_key(vis))
        self.update()

    def _on_mesh_ready(self) -> None:
        self.update()

    def set_pose(
        self,
        motor_deg: Sequence[float],
        grip_deg: float,
        collision_warn: bool = False,
    ) -> None:
        pose = ([float(x) for x in motor_deg[:4]], float(grip_deg), bool(collision_warn))
        if pose == (self._motor_deg, self._grip_deg, self._collision_warn):
            return                  # arm standing still: nothing to repaint
        self._motor_deg, self._grip_deg, self._collision_warn = pose
        self.update()

    def set_status(self, status: str) -> None:
        if status != self._status:
            self._status = status
            self.update()

    def set_display_flags(self, show_frames: bool, xray: bool) -> None:
        self._show_frames = bool(show_frames)
        self._xray = bool(xray)
        self.update()

    def set_view_preset(self, preset: str) -> None:
        if preset == 'iso':
            self._azim, self._elev, self._dist = -0.68, 0.34, 1.62
            self._target = np.array([0.04, -0.03, 0.43], dtype=np.float64)
        elif preset == 'front':
            self._azim, self._elev, self._dist = 0.0, 0.06, 1.60
            self._target = np.array([0.02, -0.03, 0.43], dtype=np.float64)
        elif preset == 'side':
            self._azim, self._elev, self._dist = -math.pi / 2.0, 0.06, 1.60
            self._target = np.array([0.05, 0.00, 0.43], dtype=np.float64)
        elif preset == 'top':
            self._azim, self._elev, self._dist = -math.pi / 2.0, 1.46, 1.55
            self._target = np.array([0.05, -0.03, 0.30], dtype=np.float64)
        self.update()

    # ---- Camera math ----
    def _camera_basis(self):
        ce = math.cos(self._elev)
        se = math.sin(self._elev)
        ca = math.cos(self._azim)
        sa = math.sin(self._azim)
        # Eye relative to target: looks from (+X/-Y/+Z) front-right isometric quadrant
        offset = np.array([
            self._dist * ce * math.cos(self._azim),
            self._dist * ce * math.sin(self._azim),
            self._dist * se,
        ], dtype=np.float64)
        # Place default azim=-0.68 in (+X, -Y, +Z) viewing toward origin
        eye = self._target + np.array([
            self._dist * ce * math.cos(self._azim),
            self._dist * ce * math.sin(self._azim),
            self._dist * se,
        ], dtype=np.float64)
        fwd = self._target - eye
        fwd /= max(np.linalg.norm(fwd), 1e-12)
        up_ref = np.array([0.0, 0.0, 1.0], dtype=np.float64)
        right = np.cross(fwd, up_ref)
        rn = np.linalg.norm(right)
        if rn < 1e-6:
            right = np.array([1.0, 0.0, 0.0], dtype=np.float64)
        else:
            right /= rn
        up = np.cross(right, fwd)
        return eye, right, up, fwd

    def _project_pts(self, pts_world: np.ndarray, eye, right, up, fwd, w: float, h: float):
        rel = pts_world - eye
        cx = rel @ right
        cy = rel @ up
        cz = rel @ fwd
        focal = 0.5 * min(w, h) / math.tan(math.radians(21.0))
        valid = cz > 0.04
        cz_safe = np.where(valid, cz, 0.04)
        sx = 0.5 * w + (cx / cz_safe) * focal
        sy = 0.5 * h - (cy / cz_safe) * focal
        return sx, sy, cz, valid

    # ---- Mouse interaction ----
    def mousePressEvent(self, event) -> None:  # noqa: N802
        if event.button() == Qt.MouseButton.LeftButton:
            self._drag_mode = 'orbit'
        elif event.button() in (Qt.MouseButton.RightButton, Qt.MouseButton.MiddleButton):
            self._drag_mode = 'pan'
        self._drag_last = event.position()

    def mouseMoveEvent(self, event) -> None:  # noqa: N802
        if self._drag_mode is None:
            return
        pos = event.position()
        dx = float(pos.x() - self._drag_last.x())
        dy = float(pos.y() - self._drag_last.y())
        self._drag_last = pos

        if self._drag_mode == 'orbit':
            self._azim -= dx * 0.008
            self._elev = max(-1.45, min(1.48, self._elev + dy * 0.008))
            self.update()
        elif self._drag_mode == 'pan':
            _, right, up, _ = self._camera_basis()
            scale = self._dist * 0.0014
            self._target = self._target - right * (dx * scale) + up * (dy * scale)
            self.update()

    def mouseReleaseEvent(self, _event) -> None:  # noqa: N802
        self._drag_mode = None

    def wheelEvent(self, event) -> None:  # noqa: N802
        delta = event.angleDelta().y()
        factor = 0.90 if delta > 0 else 1.11
        self._dist = max(0.35, min(3.20, self._dist * factor))
        self.update()

    # ---- Rendering ----
    def _mesh_key(self, vis: UrdfMeshVisual) -> MeshKey:
        raise NotImplementedError

    def _paint_model(self, p: QPainter, t_map, eye, right, up, fwd, w: float, h: float) -> None:
        raise NotImplementedError

    def _paint_scene(self, p: QPainter) -> None:
        p.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        w = float(self.width())
        h = float(self.height())

        # Industrial dark viewport background
        p.fillRect(self.rect(), QColor(14, 19, 28))

        eye, right, up, fwd = self._camera_basis()

        # 1. Draw table grid (Z_world = 0) & shoulder dead-zone circle (r = 59.4 mm)
        self._draw_floor_grid(p, eye, right, up, fwd, w, h)
        if self._model is None:
            return

        # 2. Robot meshes (those that have finished loading)
        t_map = self._model.compute_link_transforms(self._motor_deg, self._grip_deg)
        self._paint_model(p, t_map, eye, right, up, fwd, w, h)

        # 3. Draw coordinate frames & TCP marker
        if self._show_frames:
            self._draw_frames_and_tcp(p, t_map, eye, right, up, fwd, w, h)

        # 4. Top-left viewport HUD overlay
        p.setFont(mono_font(9))
        p.setPen(QColor(180, 194, 212))
        urdf_file = os.path.basename(self._model.urdf_path)
        p.drawText(14, 24, f'URDF: {urdf_file}')
        p.setPen(QColor(125, 142, 165))
        p.drawText(14, 42, tr('Left-drag: Orbit  |  Right-drag: Pan  |  Wheel: Zoom'))
        badge, badge_col = _STATUS_BADGE[self._status]
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(QBrush(badge_col))
        p.drawEllipse(QPointF(19.0, 58.0), 4.5, 4.5)
        p.setPen(badge_col)
        p.drawText(30, 62, tr(badge))
        if self._collision_warn:
            p.setPen(QColor(248, 113, 113))
            p.drawText(14, 82, tr('WARNING: Coupled J3/J4 gripper-to-arm collision zone!'))

        # Bottom-left: is this the complete model?
        done, count, failed = self._load_progress()
        note = ''
        if done < count:
            note = tr('Loading model… %d/%d') % (done, count)
        elif failed:
            note = tr('Mesh file could not be read: %s') % ', '.join(failed)
        elif self.SIMPLIFIED:
            note = tr('No GPU acceleration: simplified model')
        if note:
            p.setPen(QColor(251, 191, 36))
            p.drawText(14, int(h) - 14, note)

    def _load_progress(self) -> Tuple[int, int, List[str]]:
        keys = {self._mesh_key(v) for v in self._model.visuals}
        data = {k: _store().get(k) for k in keys}
        return (sum(d is not None for d in data.values()), len(keys),
                sorted(os.path.basename(k[0]) for k, d in data.items()
                       if isinstance(d, Exception)))

    def _draw_floor_grid(self, p: QPainter, eye, right, up, fwd, w: float, h: float) -> None:
        segs = []
        cols = []
        for k in range(-6, 7):
            v = k * 0.10
            col = QColor(64, 82, 108, 170) if k == 0 else QColor(36, 47, 64, 135)
            segs.append(([v, -0.6, 0.0], [v, 0.6, 0.0]))
            cols.append(col)
            segs.append(([-0.6, v, 0.0], [0.6, v, 0.0]))
            cols.append(col)

        # Lateral shoulder dead-zone circle r = 59.4 mm on Z_world = 0
        n_ring = 48
        r_dead = 0.0594
        for i in range(n_ring):
            a0 = 2.0 * math.pi * i / n_ring
            a1 = 2.0 * math.pi * (i + 1) / n_ring
            segs.append(([r_dead * math.cos(a0), r_dead * math.sin(a0), 0.001],
                         [r_dead * math.cos(a1), r_dead * math.sin(a1), 0.001]))
            cols.append(QColor(220, 88, 88, 175))

        pts = np.array([pt for seg in segs for pt in seg], dtype=np.float64)
        sx, sy, _, valid = self._project_pts(pts, eye, right, up, fwd, w, h)
        for idx, col in enumerate(cols):
            i0, i1 = 2 * idx, 2 * idx + 1
            if valid[i0] and valid[i1]:
                p.setPen(QPen(col, 1.2))
                p.drawLine(QPointF(float(sx[i0]), float(sy[i0])),
                           QPointF(float(sx[i1]), float(sy[i1])))

    def _draw_frames_and_tcp(self, p: QPainter, t_map: Dict[str, np.ndarray],
                             eye, right, up, fwd, w: float, h: float) -> None:
        frame_items = [
            ('base_link', 'Base', 0.050),
            ('link2', 'J2', 0.042),
            ('link3', 'J3', 0.042),
            ('link4', 'J4', 0.040),
            ('flange_link', 'Flange', 0.040),
            ('tcp_link', 'TCP', 0.058),
        ]
        axis_cols = (QColor(248, 113, 113), QColor(74, 222, 128), QColor(96, 165, 250))
        p.setFont(mono_font(8, bold=True))

        for link_key, label, axis_len in frame_items:
            tf = t_map.get(link_key)
            if tf is None:
                continue
            p0 = tf[:3, 3]
            pts = np.vstack([
                p0,
                p0 + tf[:3, 0] * axis_len,
                p0 + tf[:3, 1] * axis_len,
                p0 + tf[:3, 2] * axis_len,
            ])
            sx, sy, _, valid = self._project_pts(pts, eye, right, up, fwd, w, h)
            if not valid[0]:
                continue
            c0 = QPointF(float(sx[0]), float(sy[0]))
            for ax in range(3):
                if valid[ax + 1]:
                    p.setPen(QPen(axis_cols[ax], 2.2 if link_key == 'tcp_link' else 1.6))
                    p.drawLine(c0, QPointF(float(sx[ax + 1]), float(sy[ax + 1])))

            if link_key == 'tcp_link':
                p.setPen(QPen(QColor(15, 23, 42), 1.5))
                p.setBrush(QBrush(QColor(250, 204, 21)))
                p.drawEllipse(c0, 5.5, 5.5)

            p.setPen(QColor(226, 232, 240))
            p.drawText(QPointF(c0.x() + 6.0, c0.y() - 5.0), label)


class SoftCanvas(SceneMixin, QWidget):
    """QPainter fallback: limited to about 1200 triangles per link to stay responsive."""

    SIMPLIFIED = True
    _TRIS_PER_LINK = 1200

    def __init__(self, parent: Optional[QWidget] = None):
        QWidget.__init__(self, parent)
        self._init_scene()

    def _mesh_key(self, vis: UrdfMeshVisual) -> MeshKey:
        parts = sum(v.link_name == vis.link_name for v in self._model.visuals)
        return vis.mesh_path, self._TRIS_PER_LINK // parts

    def paintEvent(self, _event) -> None:  # noqa: N802
        p = QPainter(self)
        self._paint_scene(p)
        p.end()

    def _paint_model(self, p: QPainter, t_map, eye, right, up, fwd, w: float, h: float) -> None:
        # 2. Transform, shade, depth-sort, and draw all URDF link STL triangles
        all_sx = []
        all_sy = []
        all_depth = []
        all_rgb = []

        light1 = np.array([0.52, -0.60, 0.82], dtype=np.float32)
        light1 /= np.linalg.norm(light1)
        light2 = np.array([-0.65, 0.48, 0.32], dtype=np.float32)
        light2 /= np.linalg.norm(light2)

        for vis in self._model.visuals:
            lname = vis.link_name
            data = _store().get(self._mesh_key(vis))
            if lname not in t_map or not isinstance(data, tuple) or not len(data[0]):
                continue
            tris_m, normals = data
            tf = t_map[lname] @ vis.origin
            rot = tf[:3, :3].astype(np.float32)
            pos = tf[:3, 3].astype(np.float32)

            tris_w = np.einsum('ij,ntj->nti', rot, tris_m) + pos[None, None, :]
            nrm_w = np.einsum('ij,nj->ni', rot, normals)

            # View vectors from triangle centroids
            centers = tris_w.mean(axis=1)
            view_vec = eye.astype(np.float32)[None, :] - centers
            flip_n = np.einsum('ni,ni->n', nrm_w, view_vec) < 0.0
            nrm_oriented = np.where(flip_n[:, None], -nrm_w, nrm_w)

            # Project 3 vertices per triangle
            flat_pts = tris_w.reshape(-1, 3).astype(np.float64)
            sx, sy, cz, valid = self._project_pts(flat_pts, eye, right, up, fwd, w, h)
            sx3 = sx.reshape(-1, 3)
            sy3 = sy.reshape(-1, 3)
            cz3 = cz.reshape(-1, 3)
            ok_tri = np.all(valid.reshape(-1, 3), axis=1)
            if not np.any(ok_tri):
                continue

            sx3 = sx3[ok_tri]
            sy3 = sy3[ok_tri]
            depth = cz3[ok_tri].mean(axis=1)
            nrm_sub = nrm_oriented[ok_tri]

            d1 = np.maximum(nrm_sub @ light1, 0.0)
            d2 = np.maximum(nrm_sub @ light2, 0.0)
            hemi = 0.34 + 0.12 * (0.5 * nrm_sub[:, 2] + 0.5)
            inten = np.clip(hemi + 0.58 * d1 + 0.22 * d2, 0.15, 1.28)

            base_col = np.array(vis.rgba[:3], dtype=np.float32)
            if self._collision_warn and lname.startswith(('ps_cafr', 'gripper_')):
                base_col = np.array([0.92, 0.28, 0.26], dtype=np.float32)
            rgb = np.clip(base_col[None, :] * inten[:, None] * 255.0, 0, 255).astype(np.uint8)

            all_sx.append(sx3)
            all_sy.append(sy3)
            all_depth.append(depth)
            all_rgb.append(rgb)

        if all_depth:
            cat_sx = np.concatenate(all_sx, axis=0)
            cat_sy = np.concatenate(all_sy, axis=0)
            cat_depth = np.concatenate(all_depth, axis=0)
            cat_rgb = np.concatenate(all_rgb, axis=0)

            order = np.argsort(-cat_depth)  # Painter's algorithm: far -> near
            alpha = 135 if self._xray else 255
            p.setPen(Qt.PenStyle.NoPen)

            # Plain Python numbers: indexing NumPy per triangle dominated the paint time
            xy = np.stack([cat_sx, cat_sy], axis=2)[order].reshape(-1, 6).tolist()
            rgba = (cat_rgb[order].astype(np.uint32)
                    @ np.array([65536, 256, 1], dtype=np.uint32)
                    + (alpha << 24)).tolist()
            last = None
            for (x0, y0, x1, y1, x2, y2), col in zip(xy, rgba):
                if col != last:
                    p.setBrush(QColor.fromRgba(col))
                    last = col
                p.drawConvexPolygon((QPointF(x0, y0), QPointF(x1, y1), QPointF(x2, y2)))


def create_canvas(parent: Optional[QWidget] = None) -> QWidget:
    try:
        from .urdf_canvas_gl import GLCanvas, gpu_available
    except ImportError:                 # Qt was installed without its OpenGL modules
        return SoftCanvas(parent)
    return GLCanvas(parent) if gpu_available() else SoftCanvas(parent)


register({
    'LIVE': '实时同步',
    'NOT FULLY LIVE': '未完全同步',
    'OFFLINE PREVIEW': '离线预览',
    'Left-drag: Orbit  |  Right-drag: Pan  |  Wheel: Zoom':
        '左键拖动：旋转视角  |  右键拖动：平移  |  滚轮：缩放',
    'WARNING: Coupled J3/J4 gripper-to-arm collision zone!':
        '警告：J3/J4 耦合折叠进入夹爪与大臂干涉区！',
    'Loading model… %d/%d': '正在加载高精度模型… %d/%d',
    'Mesh file could not be read: %s': '模型文件读取失败：%s',
    'No GPU acceleration: simplified model': '没有显卡加速：当前是简化显示',
})

# -*- coding: utf-8 -*-
"""Interactive 3-D URDF Robot Preview Dialog (zero external OpenGL/matplotlib dependencies).

Loads the active ``.urdf`` XML & compact binary ``.stl`` meshes via
:mod:`arm_gui.core.urdf_model` and renders shaded 3-D robot links, workspace
table grid (``Z_world = 0``), coordinate frames, and TCP pose in pure PySide6.
Never sends motion commands; ``Esc`` forwards to the parent E-STOP when connected.
"""
from __future__ import annotations

import math
import os
from typing import Callable, Dict, List, Optional, Sequence

import numpy as np
from PySide6.QtCore import QPointF, Qt, Signal
from PySide6.QtGui import (
    QBrush, QColor, QGuiApplication, QPainter, QPen, QPolygonF,
)
from PySide6.QtWidgets import (
    QCheckBox, QComboBox, QDialog, QDoubleSpinBox, QFrame, QHBoxLayout,
    QLabel, QPushButton, QSlider, QVBoxLayout, QWidget,
)

from ..core import kinematics
from ..core.state import ArmState
from ..core.urdf_model import UrdfRobotModel, load_urdf_model
from ..i18n import register, tr
from .style import mono_font


class UrdfCanvas3D(QWidget):
    """Pure-PySide6 shaded 3-D viewport for ``UrdfRobotModel``."""

    def __init__(self, parent: Optional[QWidget] = None):
        super().__init__(parent)
        self.setMinimumSize(640, 500)
        self.setMouseTracking(True)

        self._model: Optional[UrdfRobotModel] = None
        self._motor_deg: List[float] = [0.0, 0.0, 0.0, 0.0]
        self._grip_deg: float = 405.0
        self._show_frames: bool = True
        self._xray: bool = False
        self._collision_warn: bool = False

        # Orbit camera parameters (metres, Z-up world frame)
        self._azim: float = -0.68
        self._elev: float = 0.34
        self._dist: float = 1.62
        self._target = np.array([0.04, -0.03, 0.43], dtype=np.float64)
        self._drag_mode: Optional[str] = None
        self._drag_last = QPointF()

    def set_model(self, model: UrdfRobotModel) -> None:
        self._model = model
        self.update()

    def set_pose(
        self,
        motor_deg: Sequence[float],
        grip_deg: float,
        collision_warn: bool = False,
    ) -> None:
        self._motor_deg = [float(x) for x in motor_deg[:4]]
        self._grip_deg = float(grip_deg)
        self._collision_warn = bool(collision_warn)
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
    def paintEvent(self, _event) -> None:  # noqa: N802
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        w = float(self.width())
        h = float(self.height())

        # Industrial dark viewport background
        p.fillRect(self.rect(), QColor(14, 19, 28))

        eye, right, up, fwd = self._camera_basis()

        # 1. Draw table grid (Z_world = 0) & shoulder dead-zone circle (r = 59.4 mm)
        self._draw_floor_grid(p, eye, right, up, fwd, w, h)

        if self._model is None:
            p.end()
            return

        t_map = self._model.compute_link_transforms(self._motor_deg, self._grip_deg)

        # 2. Transform, shade, depth-sort, and draw all URDF link STL triangles
        all_sx = []
        all_sy = []
        all_depth = []
        all_rgb = []

        light1 = np.array([0.52, -0.60, 0.82], dtype=np.float32)
        light1 /= np.linalg.norm(light1)
        light2 = np.array([-0.65, 0.48, 0.32], dtype=np.float32)
        light2 /= np.linalg.norm(light2)

        for lname, vis in self._model.visuals.items():
            tf = t_map.get(lname)
            if tf is None or vis.tris_m.shape[0] == 0:
                continue
            rot = tf[:3, :3].astype(np.float32)
            pos = tf[:3, 3].astype(np.float32)

            tris_w = np.einsum('ij,ntj->nti', rot, vis.tris_m) + pos[None, None, :]
            nrm_w = np.einsum('ij,nj->ni', rot, vis.normals)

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
            if self._collision_warn and lname.startswith('ps_cafr'):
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

            poly = QPolygonF([QPointF(), QPointF(), QPointF()])
            for idx in order:
                r, g, b = int(cat_rgb[idx, 0]), int(cat_rgb[idx, 1]), int(cat_rgb[idx, 2])
                p.setBrush(QBrush(QColor(r, g, b, alpha)))
                poly[0] = QPointF(float(cat_sx[idx, 0]), float(cat_sy[idx, 0]))
                poly[1] = QPointF(float(cat_sx[idx, 1]), float(cat_sy[idx, 1]))
                poly[2] = QPointF(float(cat_sx[idx, 2]), float(cat_sy[idx, 2]))
                p.drawPolygon(poly)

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
        if self._collision_warn:
            p.setPen(QColor(248, 113, 113))
            p.drawText(14, 62, tr('WARNING: Coupled J3/J4 gripper-to-arm collision zone!'))

        p.end()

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


class URDFViewerDialog(QDialog):
    """Non-modal 3-D URDF preview window synchronized with GUI Gripper Mode & joint angles."""

    mode_change_requested = Signal(str)

    def __init__(
        self,
        get_gripper_mode: Callable[[], str],
        get_live_pose: Callable[[], tuple[List[float], float, str]],
        on_estop: Optional[Callable[[], None]] = None,
        is_connected: Optional[Callable[[], bool]] = None,
        parent: Optional[QWidget] = None,
    ):
        super().__init__(parent)
        self._get_gripper_mode = get_gripper_mode
        self._get_live_pose = get_live_pose
        self._on_estop = on_estop
        self._is_connected = is_connected
        self._syncing_controls = False

        self.setWindowTitle(tr('3D URDF Preview'))
        self.resize(1040, 680)

        # ---- Top bar: Gripper/URDF selector + Copy Path + View Presets ----
        top_bar = QHBoxLayout()
        top_bar.setSpacing(8)

        lbl_mode = QLabel(tr('Active URDF / Mode:'))
        lbl_mode.setObjectName('dimLabel')
        self.mode_combo = QComboBox()
        self.mode_combo.addItem(
            tr('No Gripper (Flange Only)'), kinematics.GRIPPER_MODE_NONE)
        self.mode_combo.addItem(
            tr('PS-CAFR 3-Finger Metamaterial Gripper'), kinematics.GRIPPER_MODE_PS_CAFR)
        self.mode_combo.currentIndexChanged.connect(self._on_mode_combo)

        self.btn_copy_path = QPushButton(tr('Copy URDF Path'))
        self.btn_copy_path.clicked.connect(self._copy_urdf_path)

        self.chk_frames = QCheckBox(tr('Frames & TCP'))
        self.chk_frames.setChecked(True)
        self.chk_frames.toggled.connect(self._on_display_toggled)

        self.chk_xray = QCheckBox(tr('X-Ray'))
        self.chk_xray.setChecked(False)
        self.chk_xray.toggled.connect(self._on_display_toggled)

        top_bar.addWidget(lbl_mode)
        top_bar.addWidget(self.mode_combo)
        top_bar.addWidget(self.btn_copy_path)
        top_bar.addSpacing(8)
        top_bar.addWidget(self.chk_frames)
        top_bar.addWidget(self.chk_xray)
        top_bar.addStretch(1)

        for tag, text in (('iso', tr('Iso')), ('front', tr('Front')),
                          ('side', tr('Side')), ('top', tr('Top'))):
            btn = QPushButton(text)
            btn.setMinimumWidth(52)
            btn.clicked.connect(lambda _c=False, t=tag: self.canvas.set_view_preset(t))
            top_bar.addWidget(btn)

        # ---- Main area: 3D Canvas (left) + Pose/FK Inspector (right) ----
        self.canvas = UrdfCanvas3D(self)

        side_panel = QFrame()
        side_panel.setObjectName('jointCard')
        side_panel.setFixedWidth(310)
        side_lay = QVBoxLayout(side_panel)
        side_lay.setContentsMargins(12, 10, 12, 10)
        side_lay.setSpacing(8)

        src_lbl = QLabel(tr('Pose Source'))
        f_bold = src_lbl.font()
        f_bold.setBold(True)
        src_lbl.setFont(f_bold)

        self.source_combo = QComboBox()
        self.source_combo.addItem(tr('Follow Console (Telemetry / Targets)'), 'follow')
        self.source_combo.addItem(tr('Interactive Preview Sliders (Offline)'), 'manual')
        self.source_combo.currentIndexChanged.connect(self._on_source_changed)

        self.source_hint = QLabel('')
        self.source_hint.setObjectName('dimLabel')
        self.source_hint.setWordWrap(True)

        side_lay.addWidget(src_lbl)
        side_lay.addWidget(self.source_combo)
        side_lay.addWidget(self.source_hint)

        # Manual preview sliders (J1-J4 + Gripper)
        self._sliders: Dict[int, QSlider] = {}
        self._spins: Dict[int, QDoubleSpinBox] = {}
        for jid in (1, 2, 3, 4):
            row = QHBoxLayout()
            lbl = QLabel(f'J{jid}')
            lbl.setFont(mono_font(9, bold=True))
            lbl.setFixedWidth(24)
            sl = QSlider(Qt.Orientation.Horizontal)
            sl.setRange(-1800, 1800)
            sp = QDoubleSpinBox()
            sp.setDecimals(1)
            sp.setSuffix('°')
            sp.setFont(mono_font(9))
            sp.setFixedWidth(82)
            sl.valueChanged.connect(lambda val, j=jid: self._on_slider_moved(j, val / 10.0))
            sp.valueChanged.connect(lambda val, j=jid: self._on_spin_moved(j, val))
            self._sliders[jid] = sl
            self._spins[jid] = sp
            row.addWidget(lbl)
            row.addWidget(sl, 1)
            row.addWidget(sp)
            side_lay.addLayout(row)

        grip_row = QHBoxLayout()
        lbl_g = QLabel(tr('Grip'))
        lbl_g.setFont(mono_font(9, bold=True))
        lbl_g.setFixedWidth(34)
        self.grip_slider = QSlider(Qt.Orientation.Horizontal)
        self.grip_slider.setRange(0, 810)
        self.grip_slider.setValue(405)
        self.grip_spin = QDoubleSpinBox()
        self.grip_spin.setRange(0.0, 810.0)
        self.grip_spin.setDecimals(0)
        self.grip_spin.setSuffix('°')
        self.grip_spin.setValue(405.0)
        self.grip_spin.setFont(mono_font(9))
        self.grip_spin.setFixedWidth(82)
        self.grip_slider.valueChanged.connect(self._on_grip_slider)
        self.grip_spin.valueChanged.connect(self._on_grip_spin)
        grip_row.addWidget(lbl_g)
        grip_row.addWidget(self.grip_slider, 1)
        grip_row.addWidget(self.grip_spin)
        side_lay.addLayout(grip_row)

        btn_skyward = QPushButton(tr('Skyward 0° Pose (m = 0)'))
        btn_skyward.clicked.connect(self._reset_skyward_pose)
        side_lay.addWidget(btn_skyward)

        sep = QFrame()
        sep.setObjectName('cardLine')
        sep.setFrameShape(QFrame.Shape.HLine)
        sep.setFixedHeight(1)
        side_lay.addWidget(sep)

        fk_hdr = QLabel(tr('URDF Forward Kinematics'))
        fk_hdr.setFont(f_bold)
        side_lay.addWidget(fk_hdr)

        self.fk_readout = QLabel('')
        self.fk_readout.setFont(mono_font(9))
        self.fk_readout.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        side_lay.addWidget(self.fk_readout)

        side_lay.addStretch(1)

        btn_close = QPushButton(tr('Close'))
        btn_close.clicked.connect(self.close)
        side_lay.addWidget(btn_close)

        body = QHBoxLayout()
        body.setSpacing(10)
        body.addWidget(self.canvas, 1)
        body.addWidget(side_panel, 0)

        root = QVBoxLayout(self)
        root.setContentsMargins(10, 10, 10, 10)
        root.setSpacing(8)
        root.addLayout(top_bar)
        root.addLayout(body, 1)

        self.sync_from_console(mode=self._get_gripper_mode())
        self._on_source_changed()

    # ---- Safety: Esc must trigger E-STOP when connected, never silently swallow ----
    def keyPressEvent(self, event) -> None:  # noqa: N802
        if event.key() == Qt.Key.Key_Escape and self._is_connected and self._is_connected():
            if self._on_estop is not None:
                self._on_estop()
            event.accept()
            return
        super().keyPressEvent(event)

    def _is_follow_mode(self) -> bool:
        return self.source_combo.currentData() == 'follow'

    def _on_mode_combo(self, idx: int) -> None:
        if self._syncing_controls:
            return
        data = self.mode_combo.itemData(idx)
        if data:
            self.mode_change_requested.emit(str(data))

    def _copy_urdf_path(self) -> None:
        path = kinematics.get_active_urdf_path(self._get_gripper_mode())
        cb = QGuiApplication.clipboard()
        if cb is not None:
            cb.setText(path)
        self.source_hint.setText(tr('Copied: %s') % path)

    def _on_display_toggled(self) -> None:
        self.canvas.set_display_flags(self.chk_frames.isChecked(), self.chk_xray.isChecked())

    def _on_source_changed(self) -> None:
        follow = self._is_follow_mode()
        has_grip = (self._get_gripper_mode() != kinematics.GRIPPER_MODE_NONE)
        for jid in (1, 2, 3, 4):
            self._sliders[jid].setEnabled(not follow)
            self._spins[jid].setEnabled(not follow)
        self.grip_slider.setEnabled((not follow) and has_grip)
        self.grip_spin.setEnabled((not follow) and has_grip)
        if follow:
            self.sync_from_console()
        else:
            self.source_hint.setText(
                tr('Preview-only sliders: drag freely without sending commands to the arm.'))
            self._refresh_render_from_controls()

    def _reset_skyward_pose(self) -> None:
        if self._is_follow_mode():
            idx = self.source_combo.findData('manual')
            if idx >= 0:
                self.source_combo.setCurrentIndex(idx)
        self._set_control_values([0.0, 0.0, 0.0, 0.0], 405.0)
        self._refresh_render_from_controls()

    def _on_slider_moved(self, jid: int, val_deg: float) -> None:
        if self._syncing_controls:
            return
        self._syncing_controls = True
        self._spins[jid].setValue(val_deg)
        self._syncing_controls = False
        self._refresh_render_from_controls()

    def _on_spin_moved(self, jid: int, val_deg: float) -> None:
        if self._syncing_controls:
            return
        self._syncing_controls = True
        self._sliders[jid].setValue(int(round(val_deg * 10.0)))
        self._syncing_controls = False
        self._refresh_render_from_controls()

    def _on_grip_slider(self, val: int) -> None:
        if self._syncing_controls:
            return
        self._syncing_controls = True
        self.grip_spin.setValue(float(val))
        self._syncing_controls = False
        self._refresh_render_from_controls()

    def _on_grip_spin(self, val: float) -> None:
        if self._syncing_controls:
            return
        self._syncing_controls = True
        self.grip_slider.setValue(int(round(val)))
        self._syncing_controls = False
        self._refresh_render_from_controls()

    def _apply_mode_limits_to_controls(self, mode: str) -> None:
        lims = kinematics.get_mode_motor_limits_dict(mode)
        self._syncing_controls = True
        idx = self.mode_combo.findData(mode)
        if idx >= 0:
            self.mode_combo.setCurrentIndex(idx)
        for jid, (lo, hi) in lims.items():
            self._sliders[jid].setRange(int(round(lo * 10.0)), int(round(hi * 10.0)))
            self._spins[jid].setRange(lo, hi)
        has_grip = (mode != kinematics.GRIPPER_MODE_NONE)
        follow = self._is_follow_mode()
        self.grip_slider.setEnabled((not follow) and has_grip)
        self.grip_spin.setEnabled((not follow) and has_grip)
        self._syncing_controls = False

    def _set_control_values(self, motors: Sequence[float], grip_deg: float) -> None:
        self._syncing_controls = True
        for i, jid in enumerate((1, 2, 3, 4)):
            v = float(motors[i])
            self._spins[jid].setValue(v)
            self._sliders[jid].setValue(int(round(v * 10.0)))
        g = max(0.0, min(810.0, float(grip_deg)))
        self.grip_spin.setValue(g)
        self.grip_slider.setValue(int(round(g)))
        self._syncing_controls = False

    def sync_from_console(self, mode: Optional[str] = None, _state: Optional[ArmState] = None) -> None:
        """Reload active URDF model when mode changes and update live/target pose."""
        cur_mode = self._get_gripper_mode() if mode is None else mode
        model = load_urdf_model(cur_mode)
        self.canvas.set_model(model)
        self._apply_mode_limits_to_controls(cur_mode)

        if self._is_follow_mode():
            motors, grip_deg, src_desc = self._get_live_pose()
            self.source_hint.setText(src_desc)
            self._set_control_values(motors, grip_deg)
        self._refresh_render_from_controls()

    def _refresh_render_from_controls(self) -> None:
        motors = [float(self._spins[jid].value()) for jid in (1, 2, 3, 4)]
        grip_deg = float(self.grip_spin.value())
        coll = kinematics.has_self_collision(motors)
        self.canvas.set_pose(motors, grip_deg, collision_warn=coll)

        x, y, z_mod, pitch = kinematics.fk_from_motor(motors)
        z_w = kinematics.world_z(z_mod)
        lims = kinematics.get_mode_motor_limits_dict()
        lim_12 = f'J1[{lims[1][0]:.0f},{lims[1][1]:+.0f}]  J2[{lims[2][0]:.0f},{lims[2][1]:+.0f}]'
        lim_34 = f'J3[{lims[3][0]:.0f},{lims[3][1]:+.0f}]  J4[{lims[4][0]:.0f},{lims[4][1]:+.0f}]'
        status_line = (
            tr('COLLISION WARNING (J3/J4)') if coll else tr('Collision Check: CLEAR')
        )
        self.fk_readout.setText(
            f'X_base  : {x:+8.2f} mm\n'
            f'Y_base  : {y:+8.2f} mm\n'
            f'Z_model : {z_mod:+8.2f} mm\n'
            f'Z_world : {(0.0 if z_w is None else z_w):+8.2f} mm\n'
            f'Pitch   : {pitch:+8.2f} °\n'
            f'Lim 1-2 : {lim_12}\n'
            f'Lim 3-4 : {lim_34}\n'
            f'Safety  : {status_line}'
        )


register({
    '3D URDF Preview': '三维 URDF 模型预览',
    'Active URDF / Mode:': '当前 URDF / 末端模式：',
    'Copy URDF Path': '复制 URDF 路径',
    'Frames & TCP': '坐标系与 TCP',
    'X-Ray': '半透明透视',
    'Iso': '轴测',
    'Front': '正视',
    'Side': '侧视',
    'Top': '俯视',
    'Pose Source': '姿态数据来源',
    'Follow Console (Telemetry / Targets)': '跟随主界面（实时遥测 / 目标框）',
    'Interactive Preview Sliders (Offline)': '独立滑块拖动预览（不下发命令）',
    'Grip': '夹爪',
    'Skyward 0° Pose (m = 0)': '回到朝天 0° 基准位 (m=0)',
    'URDF Forward Kinematics': 'URDF 实时正运动学核验',
    'Close': '关闭',
    'Copied: %s': '已复制路径：%s',
    'Preview-only sliders: drag freely without sending commands to the arm.':
        '纯预览滑块：可自由拖动查看限位与干涉，绝不会向机械臂发送控制命令。',
    'Left-drag: Orbit  |  Right-drag: Pan  |  Wheel: Zoom':
        '左键拖动：旋转视角  |  右键拖动：平移  |  滚轮：缩放',
    'WARNING: Coupled J3/J4 gripper-to-arm collision zone!':
        '警告：J3/J4 耦合折叠进入三指夹爪与大臂干涉区！',
    'COLLISION WARNING (J3/J4)': '耦合碰撞告警 (J3/J4)',
    'Collision Check: CLEAR': '防撞包络安全',
})

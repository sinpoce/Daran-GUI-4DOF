# -*- coding: utf-8 -*-
"""Interactive 3-D URDF Robot Preview Dialog.

Shows the active ``.urdf`` model (see :mod:`.urdf_canvas`), follows the arm's live
feedback or manual sliders, and prints the forward kinematics.
Never sends motion commands; ``Esc`` forwards to the parent E-STOP when connected.
"""
from __future__ import annotations

from typing import Callable, Dict, List, Optional, Sequence

from PySide6.QtCore import Qt, QTimer, Signal
from PySide6.QtGui import QGuiApplication
from PySide6.QtWidgets import (
    QCheckBox, QComboBox, QDialog, QDoubleSpinBox, QFrame, QHBoxLayout,
    QLabel, QPushButton, QSlider, QVBoxLayout, QWidget,
)

from ..core import kinematics
from ..core.state import ArmState
from ..core.urdf_model import load_urdf_model
from ..i18n import register, tr
from .gripper_modes import populate_mode_combo
from .style import mono_font
from .urdf_canvas import create_canvas


def _default_opening(mode: str) -> float:
    """Half-open gripper for previews without an arm."""
    lo, hi = kinematics.gripper_opening_range(mode)
    return 0.5 * (lo + hi)


class URDFViewerDialog(QDialog):
    """Non-modal 3-D URDF preview window synchronized with GUI Gripper Mode & joint angles."""

    mode_change_requested = Signal(str)

    def __init__(
        self,
        get_gripper_mode: Callable[[], str],
        get_live_pose: Callable[[], tuple[List[float], float, str, str]],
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
        self._loaded_mode: Optional[str] = None
        # Follow mode: exact pose from the arm, never clamped by the sliders' ranges
        self._follow_pose: Optional[tuple[List[float], float]] = None

        # Feedback normally drives the view; this only notices when it stops coming.
        self._stale_timer = QTimer(self)
        self._stale_timer.setInterval(500)
        self._stale_timer.timeout.connect(self._check_stale)
        self._stale_timer.start()

        self.setWindowTitle(tr('3D URDF Preview'))
        self.resize(1040, 680)

        # ---- Top bar: Gripper/URDF selector + Copy Path + View Presets ----
        top_bar = QHBoxLayout()
        top_bar.setSpacing(8)

        lbl_mode = QLabel(tr('Active URDF / Mode:'))
        lbl_mode.setObjectName('dimLabel')
        self.mode_combo = QComboBox()
        populate_mode_combo(self.mode_combo)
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
        self.canvas = create_canvas(self)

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
        self.source_combo.addItem(tr('Follow the Arm (live feedback)'), 'follow')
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
        self.grip_spin = QDoubleSpinBox()
        self.grip_spin.setDecimals(1)
        self.grip_spin.setSuffix('°')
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

    def _check_stale(self) -> None:
        if self.isVisible() and self._is_follow_mode():
            if self._get_live_pose()[2:] != (self.source_hint.text(), self.canvas._status):
                self.sync_from_console()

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
        self._apply_mode_limits_to_controls(self._get_gripper_mode())
        if follow:
            self.sync_from_console()
        else:
            self._follow_pose = None
            self.canvas.set_status('offline')
            self.source_hint.setText(
                tr('Preview-only sliders: drag freely without sending commands to the arm.'))
            self._refresh_render_from_controls()

    def _reset_skyward_pose(self) -> None:
        if self._is_follow_mode():
            idx = self.source_combo.findData('manual')
            if idx >= 0:
                self.source_combo.setCurrentIndex(idx)
        self._set_control_values(
            [0.0, 0.0, 0.0, 0.0], _default_opening(self._get_gripper_mode()))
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
        self.grip_spin.setValue(val / 10.0)
        self._syncing_controls = False
        self._refresh_render_from_controls()

    def _on_grip_spin(self, val: float) -> None:
        if self._syncing_controls:
            return
        self._syncing_controls = True
        self.grip_slider.setValue(int(round(val * 10.0)))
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
            # While following, the boxes only display readings: a joint outside its
            # soft limit must show its real angle, not the limit.
            if self._is_follow_mode():
                lo, hi = -99999.0, 99999.0
            self._spins[jid].setRange(lo, hi)
        g_lo, g_hi = kinematics.gripper_opening_range(mode)
        self.grip_slider.setRange(int(g_lo * 10.0), int(g_hi * 10.0))
        if self._is_follow_mode():
            g_lo, g_hi = -99999.0, 99999.0
        self.grip_spin.setRange(g_lo, g_hi)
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
        self.grip_spin.setValue(float(grip_deg))
        self.grip_slider.setValue(int(round(float(grip_deg) * 10.0)))
        self._syncing_controls = False

    def sync_from_console(self, mode: Optional[str] = None, _state: Optional[ArmState] = None) -> None:
        """Reload active URDF model when mode changes and update live/target pose."""
        cur_mode = self._get_gripper_mode() if mode is None else mode
        if cur_mode != self._loaded_mode:
            self.canvas.set_model(load_urdf_model(cur_mode))
            self._apply_mode_limits_to_controls(cur_mode)
            self._loaded_mode = cur_mode

        if not self._is_follow_mode():
            if mode is None:
                return              # arm feedback does not touch the offline sliders
        else:
            motors, grip_deg, src_desc, status = self._get_live_pose()
            self._follow_pose = (motors, grip_deg)
            self.source_hint.setText(src_desc)
            self.canvas.set_status(status)
            self._set_control_values(motors, grip_deg)
        self._refresh_render_from_controls()

    def _refresh_render_from_controls(self) -> None:
        if self._follow_pose is not None:
            motors, grip_deg = self._follow_pose
        else:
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
    'Follow the Arm (live feedback)': '跟随实机（实时反馈）',
    'Interactive Preview Sliders (Offline)': '独立滑块拖动预览（不下发命令）',
    'Grip': '夹爪',
    'Skyward 0° Pose (m = 0)': '回到朝天 0° 基准位 (m=0)',
    'URDF Forward Kinematics': 'URDF 实时正运动学核验',
    'Close': '关闭',
    'Copied: %s': '已复制路径：%s',
    'Preview-only sliders: drag freely without sending commands to the arm.':
        '纯预览滑块：可自由拖动查看限位与干涉，绝不会向机械臂发送控制命令。',
    'COLLISION WARNING (J3/J4)': '耦合碰撞告警 (J3/J4)',
    'Collision Check: CLEAR': '防撞包络安全',
})

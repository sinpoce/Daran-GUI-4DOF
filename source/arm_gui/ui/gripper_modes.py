# -*- coding: utf-8 -*-
"""末端夹爪模式的显示名称（控制面板、三维预览、状态栏和日志共用）。"""
from __future__ import annotations

from ..core import kinematics
from ..i18n import register, tr

_LABELS = {
    kinematics.GRIPPER_MODE_NONE: 'No Gripper (Flange Only)',
    kinematics.GRIPPER_MODE_PS_CAFR: 'PS-CAFR 3-Finger Metamaterial Gripper',
    kinematics.GRIPPER_MODE_TWO_FINGER: 'Two-Finger Geared Gripper',
}
_SHORT_LABELS = {
    kinematics.GRIPPER_MODE_NONE: 'No Gripper',
    kinematics.GRIPPER_MODE_PS_CAFR: 'PS-CAFR Gripper',
    kinematics.GRIPPER_MODE_TWO_FINGER: 'Two-Finger Gripper',
}


def mode_label(mode: str) -> str:
    return tr(_LABELS[mode])


def mode_short_label(mode: str) -> str:
    return tr(_SHORT_LABELS[mode])


def populate_mode_combo(combo) -> None:
    for mode in kinematics.GRIPPER_MODES:
        combo.addItem(mode_label(mode), mode)


register({
    'No Gripper (Flange Only)': '无夹爪模式（仅腕部法兰）',
    'PS-CAFR 3-Finger Metamaterial Gripper': '同轴行星涡旋自锁_三指手性超材料夹爪',
    'Two-Finger Geared Gripper': '两指齿轮夹爪',
    'No Gripper': '无夹爪',
    'PS-CAFR Gripper': '同轴三指超材料夹爪',
    'Two-Finger Gripper': '两指夹爪',
})

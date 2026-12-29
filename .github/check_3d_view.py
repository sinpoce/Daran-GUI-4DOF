"""Draws every gripper mode in both 3D views and fails if a model does not appear."""
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'source'))

from PySide6.QtWidgets import QApplication

from arm_gui.core import kinematics
from arm_gui.core.urdf_model import load_urdf_model
from arm_gui.ui.urdf_canvas import SoftCanvas
from arm_gui.ui.urdf_canvas_gl import GLCanvas, gpu_available

app = QApplication([])
print('::notice::GPU acceleration available: %s' % gpu_available())
failed = False
for canvas_class in (SoftCanvas, GLCanvas):
    for mode in kinematics.GRIPPER_MODES:
        kinematics.set_gripper_mode(mode)
        canvas = canvas_class()
        canvas.resize(760, 620)
        canvas.show()
        if canvas_class is GLCanvas:
            app.processEvents()
            if not canvas.isValid():
                print('::notice::No OpenGL driver at all: GLCanvas not checked')
                break
        canvas.set_model(load_urdf_model(mode))
        start = time.monotonic()
        while canvas._load_progress()[0] < canvas._load_progress()[1]:
            app.processEvents()
            if time.monotonic() - start > 120:
                break
        seconds = time.monotonic() - start
        done, count, unreadable = canvas._load_progress()
        image = (canvas.grabFramebuffer() if canvas_class is GLCanvas
                 else canvas.grab().toImage())
        # The empty scene has only the dark background, thin grid lines and labels
        bright = sum(image.pixelColor(x, y).lightness() > 110
                     for x in range(0, image.width(), 4) for y in range(0, image.height(), 4))
        ok = done == count and not unreadable and bright > 300
        failed |= not ok
        print('::%s::%s %s: %d/%d files in %.1f s, %d bright samples %s' % (
            'notice' if ok else 'error', canvas_class.__name__, mode, done, count,
            seconds, bright, unreadable or ''))
        canvas.close()
sys.stdout.flush()
os._exit(1 if failed else 0)

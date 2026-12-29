# -*- coding: utf-8 -*-
"""OpenGL view of the URDF preview: draws every triangle of the mesh files.

Uses only PySide6's own OpenGL classes and OpenGL 2.1 / GLSL 1.20, which every
desktop driver supports.
"""
from __future__ import annotations

import math
from typing import Dict, Optional, Tuple

import numpy as np
from PySide6.QtGui import (
    QMatrix4x4, QOffscreenSurface, QOpenGLContext, QPainter, QSurfaceFormat, QVector3D,
    QVector4D,
)
from PySide6.QtOpenGL import QOpenGLBuffer, QOpenGLShader, QOpenGLShaderProgram
from PySide6.QtOpenGLWidgets import QOpenGLWidget
from PySide6.QtWidgets import QWidget

from ..core.stl_mesh import GPU_VERTEX
from ..core.urdf_model import UrdfMeshVisual
from .urdf_canvas import MeshKey, SceneMixin, _store

_GL_DEPTH_BUFFER_BIT = 0x0100
_GL_TRIANGLES = 0x0004
_GL_LEQUAL = 0x0203
_GL_SRC_ALPHA, _GL_ONE_MINUS_SRC_ALPHA = 0x0302, 0x0303
_GL_CULL_FACE, _GL_DEPTH_TEST, _GL_STENCIL_TEST = 0x0B44, 0x0B71, 0x0B90
_GL_BLEND, _GL_SCISSOR_TEST = 0x0BE2, 0x0C11
_GL_SHORT, _GL_FLOAT = 0x1402, 0x1406
_GL_RENDERER = 0x1F01

_VERTEX_SHADER = '''
#version 120
attribute vec3 a_pos;
attribute vec3 a_normal;
uniform mat4 u_model;
uniform mat4 u_view_proj;
varying vec3 v_pos;
varying vec3 v_normal;
void main() {
    vec4 world = u_model * vec4(a_pos, 1.0);
    v_pos = world.xyz;
    v_normal = mat3(u_model) * a_normal;
    gl_Position = u_view_proj * world;
}
'''.lstrip()

_FRAGMENT_SHADER = '''
#version 120
uniform vec3 u_eye;
uniform vec4 u_color;
uniform float u_xray;
varying vec3 v_pos;
varying vec3 v_normal;
void main() {
    vec3 view = normalize(u_eye - v_pos);
    // Side of the triangle we are looking at; CAD meshes are not consistently wound
    vec3 face = cross(dFdx(v_pos), dFdy(v_pos));
    if (dot(face, view) < 0.0) face = -face;
    vec3 n = normalize(v_normal);
    if (dot(n, face) < 0.0) n = -n;
    vec3 light1 = normalize(vec3(0.52, -0.60, 0.82));
    vec3 light2 = normalize(vec3(-0.65, 0.48, 0.32));
    float shade = 0.34 + 0.12 * (0.5 * n.z + 0.5)
                + 0.58 * max(dot(n, light1), 0.0) + 0.22 * max(dot(n, light2), 0.0);
    float gloss = 0.16 * pow(max(dot(n, normalize(light1 + view)), 0.0), 40.0);
    vec3 rgb = u_color.rgb * clamp(shade, 0.15, 1.28) + vec3(gloss);
    float edge = 1.0 - abs(dot(n, view));
    gl_FragColor = vec4(rgb, mix(1.0, 0.05 + 0.40 * edge * edge, u_xray));
}
'''.lstrip()


def _surface_format() -> QSurfaceFormat:
    fmt = QSurfaceFormat()
    fmt.setVersion(2, 1)
    fmt.setDepthBufferSize(24)
    fmt.setStencilBufferSize(8)         # QPainter needs it on an OpenGL surface
    fmt.setSamples(4)
    return fmt


def _build_program() -> Optional[QOpenGLShaderProgram]:
    """Compile for the current context; None if the driver refuses."""
    prog = QOpenGLShaderProgram()
    kind = QOpenGLShader.ShaderTypeBit
    ok = (prog.addShaderFromSourceCode(kind.Vertex, _VERTEX_SHADER)
          and prog.addShaderFromSourceCode(kind.Fragment, _FRAGMENT_SHADER)
          and prog.link())
    return prog if ok else None


_GPU_AVAILABLE: Optional[bool] = None


def gpu_available() -> bool:
    """True if a hardware OpenGL driver can run the shaders (tested once, off screen)."""
    global _GPU_AVAILABLE
    if _GPU_AVAILABLE is None:
        _GPU_AVAILABLE = _probe_gpu()
    return _GPU_AVAILABLE


def _probe_gpu() -> bool:
    ctx = QOpenGLContext()
    ctx.setFormat(_surface_format())
    if not ctx.create():
        return False
    surface = QOffscreenSurface()
    surface.setFormat(ctx.format())
    surface.create()
    if not ctx.makeCurrent(surface):
        return False
    try:
        # Software OpenGL (remote desktop, virtual machine) would need seconds per frame
        name = str(ctx.functions().glGetString(_GL_RENDERER)).lower()
        software = any(s in name for s in (
            'llvmpipe', 'softpipe', 'software', 'swiftshader', 'gdi generic', 'basic render'))
        return not software and _build_program() is not None
    finally:
        ctx.doneCurrent()


class GLCanvas(SceneMixin, QOpenGLWidget):
    """Complete meshes with smooth shading, 4x antialiasing and a depth buffer."""

    def __init__(self, parent: Optional[QWidget] = None):
        QOpenGLWidget.__init__(self, parent)
        self.setFormat(_surface_format())
        self._program: Optional[QOpenGLShaderProgram] = None
        self._buffers: Dict[MeshKey, Tuple[QOpenGLBuffer, int]] = {}
        self._init_scene()

    def _mesh_key(self, vis: UrdfMeshVisual) -> MeshKey:
        return vis.mesh_path, 0

    def initializeGL(self) -> None:  # noqa: N802
        # Also called again if Qt replaces the context: nothing on the GPU survives that
        self._buffers = {}
        self._program = _build_program()

    def paintGL(self) -> None:  # noqa: N802
        p = QPainter(self)
        self._paint_scene(p)
        p.end()

    def _buffer(self, key: MeshKey) -> Optional[Tuple[QOpenGLBuffer, int]]:
        """GPU copy of a mesh as (buffer, vertex count); None until it has been read."""
        if key not in self._buffers:
            data = _store().get(key)
            if not isinstance(data, np.ndarray):
                return None
            buf = QOpenGLBuffer(QOpenGLBuffer.Type.VertexBuffer)
            buf.create()
            buf.bind()
            buf.allocate(data.tobytes(), data.nbytes)
            buf.release()
            self._buffers[key] = (buf, len(data))
        return self._buffers[key]

    def _view_projection(self, eye, right, up, fwd, w: float, h: float) -> np.ndarray:
        """Same camera as ``_project_pts``, which places the labels and frames."""
        view = np.eye(4)
        view[:3, :3] = right, up, -fwd
        view[:3, 3] = -(view[:3, :3] @ eye)
        focal = 0.5 * min(w, h) / math.tan(math.radians(21.0))
        near, far = 0.04, 12.0
        proj = np.zeros((4, 4))
        proj[0, 0] = 2.0 * focal / w
        proj[1, 1] = 2.0 * focal / h
        proj[2, 2] = (far + near) / (near - far)
        proj[2, 3] = 2.0 * far * near / (near - far)
        proj[3, 2] = -1.0
        return proj @ view

    def _paint_model(self, p: QPainter, t_map, eye, right, up, fwd, w: float, h: float) -> None:
        prog = self._program
        if prog is None:
            return
        p.beginNativePainting()
        gl = self.context().functions()
        ratio = self.devicePixelRatioF()
        gl.glViewport(0, 0, round(w * ratio), round(h * ratio))
        for state in (_GL_SCISSOR_TEST, _GL_STENCIL_TEST, _GL_CULL_FACE, _GL_BLEND):
            gl.glDisable(state)
        gl.glDepthMask(1)
        gl.glClear(_GL_DEPTH_BUFFER_BIT)
        gl.glEnable(_GL_DEPTH_TEST)
        gl.glDepthFunc(_GL_LEQUAL)
        if self._xray:                  # see through every surface: no depth sorting
            gl.glDepthMask(0)
            gl.glDisable(_GL_DEPTH_TEST)
            gl.glEnable(_GL_BLEND)
            gl.glBlendFunc(_GL_SRC_ALPHA, _GL_ONE_MINUS_SRC_ALPHA)

        prog.bind()
        loc = prog.uniformLocation
        prog.setUniformValue(loc('u_view_proj'), _qt_matrix(
            self._view_projection(eye, right, up, fwd, w, h)))
        prog.setUniformValue(loc('u_eye'), QVector3D(*(float(x) for x in eye)))
        prog.setUniformValue1f(loc('u_xray'), 1.0 if self._xray else 0.0)
        pos, normal = prog.attributeLocation('a_pos'), prog.attributeLocation('a_normal')
        prog.enableAttributeArray(pos)
        prog.enableAttributeArray(normal)
        for vis in self._model.visuals:
            gpu = self._buffer(self._mesh_key(vis))
            if gpu is None or vis.link_name not in t_map:
                continue
            red = self._collision_warn and vis.link_name.startswith(('ps_cafr', 'gripper_'))
            rgb = (0.92, 0.28, 0.26) if red else vis.rgba[:3]
            prog.setUniformValue(loc('u_model'), _qt_matrix(t_map[vis.link_name] @ vis.origin))
            prog.setUniformValue(loc('u_color'), QVector4D(*rgb, 1.0))
            buf, count = gpu
            buf.bind()
            prog.setAttributeBuffer(pos, _GL_FLOAT, 0, 3, GPU_VERTEX.itemsize)
            prog.setAttributeBuffer(
                normal, _GL_SHORT, GPU_VERTEX.fields['n'][1], 3, GPU_VERTEX.itemsize)
            gl.glDrawArrays(_GL_TRIANGLES, 0, count)
            buf.release()
        prog.disableAttributeArray(pos)
        prog.disableAttributeArray(normal)
        prog.release()
        gl.glDepthMask(1)
        gl.glDisable(_GL_DEPTH_TEST)
        p.endNativePainting()


def _qt_matrix(m: np.ndarray) -> QMatrix4x4:
    return QMatrix4x4([float(x) for x in np.asarray(m).reshape(-1)])

import os
import sys
import copy
import json
import time
import ctypes
import threading
import importlib.util
import traceback
import numpy as np
from numba import njit
from OpenGL import GL
from PyQt5 import QtWidgets
from PyQt5.QtGui import QDoubleValidator, QVector3D, QSurfaceFormat
from PyQt5.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QMainWindow, QScrollArea, 
    QTableWidget, QTableWidgetItem, QWidget, QVBoxLayout, QPushButton, 
    QFileDialog, QGroupBox, QSlider, QSplitter, QLineEdit,
    QHBoxLayout, QLabel, QMessageBox, QProgressBar
)
from PyQt5.QtCore import Qt, QObject, QThread, pyqtSignal, pyqtSlot
from pyqtgraph.opengl.shaders import ShaderProgram, VertexShader, FragmentShader
import pyqtgraph.opengl as gl
from pyqtgraph.opengl.GLGraphicsItem import GLGraphicsItem

fmt = QSurfaceFormat()
fmt.setSamples(4)  # Use 4x multisampling; increase for higher quality if needed.
QSurfaceFormat.setDefaultFormat(fmt)

feature_colors = (
    (("D9FFC6"), ("558DFF"), ("E3004C"), ("267300")),
    (("8EFFD9"), ("B31DFF"), ("AB7200"), ("003A27")),
    (("AAFFB7"), ("5A39FF"), ("C82100"), ("00570E")),
    (("72E7FF"), ("FF00D4"), ("778F00"), ("00191E")),
)

HERE = os.path.dirname(os.path.abspath(__file__))
BACKEND_SCRIPT_PATH = os.path.join(HERE, 'arc_overhangs_v1.0.0.py')


def _load_arc_backend():
    """Dynamically load arc_overhangs_v1.0.0.py (filename contains dots)."""
    spec = importlib.util.spec_from_file_location('arc_overhangs', BACKEND_SCRIPT_PATH)
    if spec is None or spec.loader is None:
        raise ImportError(f"Could not load backend script: {BACKEND_SCRIPT_PATH}")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class ArcGenerationWorker(QObject):
    """Background worker that runs arc_overhangs_v1.0.0.py and streams incremental layer patches."""

    layerPatched = pyqtSignal(object, object)
    progressUpdated = pyqtSignal(int, int, object)
    statusUpdated = pyqtSignal(str)
    warningReceived = pyqtSignal(str)
    finished = pyqtSignal(dict)
    failed = pyqtSignal(str)

    _PROGRESS_INTERVAL_S = 0.05  # ~20 Hz max for smooth non-blocking layer tracking

    def __init__(self, input_path, settings_data, backend_module):
        super().__init__()
        self.input_path = input_path
        self.settings_data = copy.deepcopy(settings_data)
        self._backend = backend_module
        self._cancel_event = threading.Event()
        self._last_progress_emit = 0.0

    def cancel(self):
        self._cancel_event.set()

    def _maybe_emit_progress(self, current, total, z, force=False):
        now = time.monotonic()
        if not force and (now - self._last_progress_emit) < self._PROGRESS_INTERVAL_S:
            return
        self._last_progress_emit = now
        self.progressUpdated.emit(current, total, z)

    def _parse_single_layer_nodes(self, lines):
        raw_bytes = "".join(lines).encode('utf-8')
        buf = bytearray(raw_bytes)
        raw = np.frombuffer(buf, dtype=np.uint8)
        nodes, _, _, _, seg_count, pt_count, _ = _parse_gcode_bytes_numba(raw)
        if pt_count == 0 or seg_count == 0 or nodes.shape[0] < 2:
            return None
        return nodes.copy()

    @pyqtSlot()
    def run(self):
        def _on_layer_started(layer_idx, total_layers, z):
            self._maybe_emit_progress(layer_idx + 1, total_layers, z, force=False)

        def _on_layer_processed(layer_idx, total_layers, lines, was_modified, z):
            is_last = (layer_idx + 1 >= total_layers)
            if was_modified:
                self._maybe_emit_progress(layer_idx + 1, total_layers, z, force=True)
                patch_nodes = self._parse_single_layer_nodes(lines)
                if patch_nodes is not None:
                    self.layerPatched.emit(z, patch_nodes)
            else:
                self._maybe_emit_progress(layer_idx + 1, total_layers, z, force=is_last)

        def _on_status(msg):
            self.statusUpdated.emit(msg)

        def _on_warning(msg):
            self.warningReceived.emit(msg)

        try:
            with open(self.input_path, 'r', encoding='UTF-8') as stream:
                result = self._backend.main(
                    stream,
                    self.input_path,
                    self.settings_data,
                    on_layer_started=_on_layer_started,
                    on_layer_processed=_on_layer_processed,
                    on_status=_on_status,
                    on_warning=_on_warning,
                    cancel_event=self._cancel_event,
                    write_output=False,
                    skip_input=True,
                )
            self.finished.emit(result)
        except Exception as e:
            traceback.print_exc()
            self.failed.emit(str(e))


custom = ShaderProgram('diffuseHilight', 
    [   
        VertexShader("""
            #version 140
            uniform mat4 u_mvp;
            uniform mat3 u_normal;
            in vec4 a_position;
            in vec3 a_normal;
            in vec4 a_color;
            out vec4 v_color;
            out vec3 v_normal;

            void main() {
                v_normal = normalize(u_normal * a_normal);
                v_color = a_color;
                gl_Position = u_mvp * a_position;
            }
        """),
        FragmentShader("""
            #version 140
            #ifdef GL_ES
            precision mediump float;
            #endif
            in vec4 v_color;
            in vec3 v_normal;
            out vec4 FragColor;

            void main() {
                // Diffuse lighting
                float contrast = 2.0;
                float p = pow(max(v_normal.z, 0.0), contrast);
                vec4 color = vec4(v_color.rgb * p, v_color.a);
                
                // Highlight effect
                float s = pow(v_normal.x * v_normal.x + v_normal.y * v_normal.y, 2.0);
                color.r += s * (1.0 - color.r);
                color.g += s * (1.0 - color.g);
                color.b += s * (1.0 - color.b);
                
                // Use the per-vertex alpha computed in the mesh.
                FragColor = color;
            }
        """)
    ])

_TUBE_VERTEX_SHADER = """
#version 330 compatibility
layout(location = 0) in vec4 a_prev;
layout(location = 1) in vec4 a_p0;
layout(location = 2) in vec4 a_p1;
layout(location = 3) in vec4 a_next;

uniform mat4 u_mvp;
uniform mat3 u_normal;
uniform float u_radius;
uniform int u_sides;

out vec3 v_normal;
out float v_t;

const float TWO_PI = 6.28318530718;

// Deterministic world-space frame (right, up) for unit tangent t.
// Using Z-up keeps consecutive horizontal segments bit-for-bit aligned
// and completely view-independent.
void build_frame(vec3 t, out vec3 right, out vec3 up) {
    vec3 ref = (abs(t.z) < 0.99) ? vec3(0.0, 0.0, 1.0) : vec3(1.0, 0.0, 0.0);
    right = normalize(cross(ref, t));
    up = cross(t, right);
}

// Compute smooth bisector tangent and analytical plane-projected miter scale.
// Only scales the component lying in the bend plane so tubes never bulge vertically.
void compute_joint(vec3 axis, vec3 other_pt, bool has_other, bool is_prev,
                   out vec3 tang, out vec3 right, out vec3 up, out float miter_r, out float miter_u) {
    tang = axis;
    vec3 d_other = axis;
    bool joined = false;
    if (has_other) {
        vec3 delta = is_prev ? (a_p0.xyz - other_pt) : (other_pt - a_p1.xyz);
        float len = length(delta);
        if (len > 1e-6) {
            d_other = delta / len;
            // Miter smoothly up to ~120 deg bends (cos > -0.5)
            if (dot(d_other, axis) > -0.5) {
                vec3 b = d_other + axis;
                float bl = length(b);
                if (bl > 1e-4) {
                    tang = b / bl;
                    joined = true;
                }
            }
        }
    }
    build_frame(tang, right, up);
    miter_r = 1.0;
    miter_u = 1.0;
    if (joined) {
        float c = max(dot(axis, tang), 0.5);
        float scale = min(1.0 / c, 2.0);
        vec3 bend_n = cross(d_other, axis);
        float bn_len = length(bend_n);
        if (bn_len > 1e-4) {
            bend_n /= bn_len;
            float nr = dot(right, bend_n);
            float nu = dot(up, bend_n);
            // Squared projections are sign-invariant, so adjacent segments match identically.
            miter_r = mix(1.0, scale, 1.0 - nr * nr);
            miter_u = mix(1.0, scale, 1.0 - nu * nu);
        }
    }
}

void main() {
    if (a_p0.w < 0.0 || a_p1.w < 0.0) {
        gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
        return;
    }

    vec3 seg = a_p1.xyz - a_p0.xyz;
    float seg_len = length(seg);
    vec3 axis = (seg_len > 1e-6) ? (seg / seg_len) : vec3(1.0, 0.0, 0.0);

    vec3 t0, r0, u0;
    float mr0, mu0;
    compute_joint(axis, a_prev.xyz, a_prev.w >= 0.0, true, t0, r0, u0, mr0, mu0);

    vec3 t1, r1, u1;
    float mr1, mu1;
    compute_joint(axis, a_next.xyz, a_next.w >= 0.0, false, t1, r1, u1, mr1, mu1);

    int ring_idx = gl_VertexID >> 1;
    bool is_end = (gl_VertexID & 1) != 0;
    float angle = (float(ring_idx % u_sides) / float(u_sides)) * TWO_PI;
    float ca = cos(angle);
    float sa = sin(angle);

    vec3 pos;
    vec3 wn;
    if (!is_end) {
        pos = a_p0.xyz + (r0 * (ca * mr0) + u0 * (sa * mu0)) * u_radius;
        wn = r0 * ca + u0 * sa;
    } else {
        pos = a_p1.xyz + (r1 * (ca * mr1) + u1 * (sa * mu1)) * u_radius;
        wn = r1 * ca + u1 * sa;
    }

    v_normal = normalize(u_normal * wn);
    v_t = a_p1.w;
    gl_Position = u_mvp * vec4(pos, 1.0);
}
"""

_TUBE_FRAGMENT_SHADER = """
#version 330 compatibility
in vec3 v_normal;
in float v_t;

out vec4 FragColor;

void main() {
    vec3 n = normalize(v_normal);

    // Same diffuseHilight lighting model as original custom shader
    vec3 base_color = vec3(v_t, 0.0, 1.0 - v_t);
    float p = max(n.z, 0.0);
    p = p * p;  // contrast = 2.0
    vec3 color = base_color * p;

    float xy2 = n.x * n.x + n.y * n.y;
    float s = xy2 * xy2;
    color += s * (1.0 - color);

    FragColor = vec4(color, 1.0);
}
"""


class GCodeCapsuleItem(GLGraphicsItem):
    """GPU-instanced true 3D tube renderer for G-code extrusions.

    Stores all polylines in a single compact float32 (N, 4) VBO where
    xyz = position and w = normalized layer gradient [0, 1] (or -1 sentinel
    between polylines). Each instance generates a view-independent 3D cylinder
    ring pair using shared (prev, p0, p1, next) vertices so joints miter smoothly
    with zero camera-dependent artifacts. Layer filtering is O(1): only the
    instance count passed to glDrawArraysInstanced changes.
    """

    def __init__(self, parentItem=None, radius=0.44, sides=8):
        super().__init__(parentItem=parentItem)
        self.setGLOptions('opaque')
        self.radius = float(radius)
        self.sides = int(sides)

        self._nodes = None
        self._layer_end = None
        self.num_layers = 0
        self.visible_count = 0
        self._max_layer_idx = -1
        self._upload_pending = False

        # Per-layer incremental patch buffers: layer_idx -> [vbo, instance_count, cap_bytes]
        self._layer_patches = {}
        self._pending_patches = {}
        self._obsolete_vbos = []

        self._program = None
        self._vao = None
        self._vbo = None
        self._u_mvp = -1
        self._u_normal = -1
        self._u_radius = -1
        self._u_sides = -1
        self._max_buffer_bytes = 0

    def set_gcode_data(self, nodes, layer_end, num_layers, radius=0.44, max_layer=None):
        self.clear_layer_patches(request_update=False)
        self._nodes = nodes
        self._layer_end = layer_end
        self.num_layers = int(num_layers)
        self.radius = float(radius)
        if max_layer is None:
            self._max_layer_idx = self.num_layers - 1
            self.visible_count = int(layer_end[-1]) if layer_end is not None and len(layer_end) > 0 else 0
        else:
            self._set_max_layer_internal(max_layer)
        self._upload_pending = True
        self.update()

    def _set_max_layer_internal(self, layer_idx):
        if self._layer_end is None or self.num_layers <= 0:
            self._max_layer_idx = -1
            self.visible_count = 0
            return False
        idx = int(round(layer_idx))
        if idx < 0:
            new_idx = -1
            new_count = 0
        elif idx >= self.num_layers:
            new_idx = self.num_layers - 1
            new_count = int(self._layer_end[-1])
        else:
            new_idx = idx
            new_count = int(self._layer_end[idx])
        if new_idx == self._max_layer_idx and new_count == self.visible_count:
            return False
        self._max_layer_idx = new_idx
        self.visible_count = new_count
        return True

    def set_max_layer(self, layer_idx):
        if self._set_max_layer_internal(layer_idx):
            self.update()

    def set_layer_patch(self, layer_idx, patch_nodes, max_layer=None):
        """Queue an incremental per-layer replacement VBO upload without touching the base VBO."""
        lid = int(layer_idx)
        if lid < 0 or lid >= self.num_layers or patch_nodes is None or patch_nodes.shape[0] < 2:
            return
        self._pending_patches[lid] = np.ascontiguousarray(patch_nodes, dtype=np.float32)
        if max_layer is not None:
            self._set_max_layer_internal(max_layer)
        self.update()

    def clear_layer_patches(self, request_update=True):
        for entry in self._layer_patches.values():
            if entry[0] is not None:
                self._obsolete_vbos.append(entry[0])
        self._layer_patches.clear()
        self._pending_patches.clear()
        if request_update:
            self.update()

    def _compile_shader(self):
        vs = GL.glCreateShader(GL.GL_VERTEX_SHADER)
        GL.glShaderSource(vs, _TUBE_VERTEX_SHADER)
        GL.glCompileShader(vs)
        if not GL.glGetShaderiv(vs, GL.GL_COMPILE_STATUS):
            raise RuntimeError("Tube vertex shader error:\n" + GL.glGetShaderInfoLog(vs).decode('utf-8', 'replace'))

        fs = GL.glCreateShader(GL.GL_FRAGMENT_SHADER)
        GL.glShaderSource(fs, _TUBE_FRAGMENT_SHADER)
        GL.glCompileShader(fs)
        if not GL.glGetShaderiv(fs, GL.GL_COMPILE_STATUS):
            raise RuntimeError("Tube fragment shader error:\n" + GL.glGetShaderInfoLog(fs).decode('utf-8', 'replace'))

        prog = GL.glCreateProgram()
        GL.glAttachShader(prog, vs)
        GL.glAttachShader(prog, fs)
        GL.glLinkProgram(prog)
        if not GL.glGetProgramiv(prog, GL.GL_LINK_STATUS):
            raise RuntimeError("Tube shader link error:\n" + GL.glGetProgramInfoLog(prog).decode('utf-8', 'replace'))

        GL.glDeleteShader(vs)
        GL.glDeleteShader(fs)
        return prog

    def _ensure_gl(self):
        if self._program is None:
            self._program = self._compile_shader()
            self._u_mvp = GL.glGetUniformLocation(self._program, "u_mvp")
            self._u_normal = GL.glGetUniformLocation(self._program, "u_normal")
            self._u_radius = GL.glGetUniformLocation(self._program, "u_radius")
            self._u_sides = GL.glGetUniformLocation(self._program, "u_sides")

        if self._vao is None:
            self._vao = GL.glGenVertexArrays(1)
            self._vbo = GL.glGenBuffers(1)

            GL.glBindVertexArray(self._vao)
            GL.glBindBuffer(GL.GL_ARRAY_BUFFER, self._vbo)

            # Pad VBO with 1 leading and 1 trailing sentinel so each instance can read
            # (prev, p0, p1, next) from the same buffer with zero extra memory.
            for loc in range(4):
                GL.glEnableVertexAttribArray(loc)
                GL.glVertexAttribPointer(loc, 4, GL.GL_FLOAT, GL.GL_FALSE, 16, ctypes.c_void_p(loc * 16))
                GL.glVertexAttribDivisor(loc, 1)

            GL.glBindBuffer(GL.GL_ARRAY_BUFFER, 0)
            self._restore_default_vao()

    def _restore_default_vao(self):
        view = self.view()
        if view is not None and hasattr(view, 'default_vao') and view.default_vao.isCreated():
            view.default_vao.bind()
        else:
            GL.glBindVertexArray(0)

    def _upload_nodes(self):
        self._upload_pending = False
        if self._nodes is None or self._nodes.shape[0] < 2:
            self._max_buffer_bytes = 0
            return
        sentinel = np.array([[0.0, 0.0, 0.0, -1.0]], dtype=np.float32)
        node_bytes = self._nodes.nbytes
        total_bytes = node_bytes + 32  # 1 leading + 1 trailing vec4 sentinel
        GL.glBindBuffer(GL.GL_ARRAY_BUFFER, self._vbo)
        if total_bytes != self._max_buffer_bytes:
            GL.glBufferData(GL.GL_ARRAY_BUFFER, total_bytes, None, GL.GL_STATIC_DRAW)
            self._max_buffer_bytes = total_bytes
        GL.glBufferSubData(GL.GL_ARRAY_BUFFER, 0, 16, sentinel)
        GL.glBufferSubData(GL.GL_ARRAY_BUFFER, 16, node_bytes, self._nodes)
        GL.glBufferSubData(GL.GL_ARRAY_BUFFER, 16 + node_bytes, 16, sentinel)
        GL.glBindBuffer(GL.GL_ARRAY_BUFFER, 0)

    def _flush_pending_patches(self):
        if self._obsolete_vbos:
            GL.glDeleteBuffers(len(self._obsolete_vbos), self._obsolete_vbos)
            self._obsolete_vbos.clear()
        if not self._pending_patches:
            return
        sentinel = np.array([[0.0, 0.0, 0.0, -1.0]], dtype=np.float32)
        for lid, pnodes in self._pending_patches.items():
            node_bytes = pnodes.nbytes
            total_bytes = node_bytes + 32
            existing = self._layer_patches.get(lid)
            if existing is None:
                vbo = int(GL.glGenBuffers(1))
                cap_bytes = 0
            else:
                vbo, _, cap_bytes = existing
            GL.glBindBuffer(GL.GL_ARRAY_BUFFER, vbo)
            if total_bytes > cap_bytes:
                GL.glBufferData(GL.GL_ARRAY_BUFFER, total_bytes, None, GL.GL_DYNAMIC_DRAW)
                cap_bytes = total_bytes
            GL.glBufferSubData(GL.GL_ARRAY_BUFFER, 0, 16, sentinel)
            GL.glBufferSubData(GL.GL_ARRAY_BUFFER, 16, node_bytes, pnodes)
            GL.glBufferSubData(GL.GL_ARRAY_BUFFER, 16 + node_bytes, 16, sentinel)
            self._layer_patches[lid] = [vbo, int(pnodes.shape[0]) - 1, cap_bytes]
        GL.glBindBuffer(GL.GL_ARRAY_BUFFER, 0)
        self._pending_patches.clear()

    def _bind_vbo_attribs(self, vbo, start_inst=0):
        GL.glBindBuffer(GL.GL_ARRAY_BUFFER, vbo)
        base = start_inst * 16
        for loc in range(4):
            GL.glVertexAttribPointer(loc, 4, GL.GL_FLOAT, GL.GL_FALSE, 16, ctypes.c_void_p(base + loc * 16))

    def paint(self):
        if self._nodes is None:
            return

        self.setupGLState()
        self._ensure_gl()
        if self._upload_pending:
            self._upload_nodes()
        self._flush_pending_patches()

        if self.visible_count <= 0 and not self._layer_patches:
            return

        mvp_mat = np.array(self.mvpMatrix().data(), dtype=np.float32)
        normal_mat = np.array(self.modelViewMatrix().normalMatrix().data(), dtype=np.float32)

        GL.glUseProgram(self._program)
        GL.glUniformMatrix4fv(self._u_mvp, 1, GL.GL_FALSE, mvp_mat)
        GL.glUniformMatrix3fv(self._u_normal, 1, GL.GL_FALSE, normal_mat)
        GL.glUniform1f(self._u_radius, self.radius)
        GL.glUniform1i(self._u_sides, self.sides)

        vert_count = 2 * (self.sides + 1)
        GL.glBindVertexArray(self._vao)

        if not self._layer_patches:
            # Fast single-draw-call path for normal viewing
            if self.visible_count > 0:
                self._bind_vbo_attribs(self._vbo, 0)
                GL.glDrawArraysInstanced(GL.GL_TRIANGLE_STRIP, 0, vert_count, self.visible_count)
        else:
            # Draw non-patched base VBO slices without copying/re-uploading the base buffer
            active_lids = sorted(lid for lid in self._layer_patches if lid <= self._max_layer_idx)
            skip_ranges = []
            for lid in active_lids:
                if lid < len(self._layer_end):
                    s = 0 if lid == 0 else int(self._layer_end[lid - 1])
                    e = int(self._layer_end[lid])
                    if e > s:
                        skip_ranges.append((s, e))

            cursor = 0
            limit = self.visible_count
            if limit > 0:
                for s, e in skip_ranges:
                    if s >= limit:
                        break
                    if s > cursor:
                        self._bind_vbo_attribs(self._vbo, cursor)
                        GL.glDrawArraysInstanced(GL.GL_TRIANGLE_STRIP, 0, vert_count, s - cursor)
                    if e > cursor:
                        cursor = e
                if cursor < limit:
                    self._bind_vbo_attribs(self._vbo, cursor)
                    GL.glDrawArraysInstanced(GL.GL_TRIANGLE_STRIP, 0, vert_count, limit - cursor)

            # Draw only the small patched layer VBOs
            for lid in active_lids:
                vbo, count, _ = self._layer_patches[lid]
                if count > 0:
                    self._bind_vbo_attribs(vbo, 0)
                    GL.glDrawArraysInstanced(GL.GL_TRIANGLE_STRIP, 0, vert_count, count)

        GL.glBindBuffer(GL.GL_ARRAY_BUFFER, 0)
        self._restore_default_vao()
        GL.glUseProgram(0)

    def destroy_gl(self):
        vbos = []
        if self._vbo is not None:
            vbos.append(self._vbo)
            self._vbo = None
        for entry in self._layer_patches.values():
            if entry[0] is not None:
                vbos.append(entry[0])
        self._layer_patches.clear()
        self._pending_patches.clear()
        if self._obsolete_vbos:
            vbos.extend(self._obsolete_vbos)
            self._obsolete_vbos.clear()
        if vbos:
            GL.glDeleteBuffers(len(vbos), vbos)
        if self._vao is not None:
            GL.glDeleteVertexArrays(1, [self._vao])
            self._vao = None
        if self._program is not None:
            GL.glDeleteProgram(self._program)
            self._program = None


class PyQtGraphCanvas(gl.GLViewWidget):
    def __init__(self, parent=None):
        super().__init__(parent=parent)
        self.setCameraPosition(distance=200, elevation=30, azimuth=-45)
        self.last_mouse_pos = None

    def mousePressEvent(self, event):
        if event.button() == Qt.RightButton:
            self.last_mouse_pos = event.pos()
        else:
            super().mousePressEvent(event)

    def mouseMoveEvent(self, event):
        if event.buttons() == Qt.RightButton and self.last_mouse_pos is not None:
            delta = event.pos() - self.last_mouse_pos
            self.pan_camera(delta.x(), delta.y())
            self.last_mouse_pos = event.pos()
        else:
            super().mouseMoveEvent(event)

    def pan_camera(self, dx, dy):
        """Automatically adjusts pan speed based on zoom level and viewport size."""
        base_pan_speed = 0.00842  # Base sensitivity (adjust empirically)
        fov = self.opts['fov']

        # Scale pan speed by camera distance (zoom level)
        zoom_scale = base_pan_speed * fov

        # Optional: Scale by viewport size (uncomment if needed)
        width, height = self.width(), self.height()
        viewport_scale = np.sqrt(width**2 + height**2) / 1000  # Normalize
        zoom_scale *= viewport_scale

        elevation_rad = np.radians(self.opts['elevation'])
        azimuth_rad = np.radians(self.opts['azimuth'])

        # Compute view direction (same as before)
        view_dir = np.array([
            np.cos(azimuth_rad) * np.cos(elevation_rad),
            np.sin(azimuth_rad) * np.cos(elevation_rad),
            np.sin(elevation_rad)
        ])

        # Compute right/up vectors (same as before)
        world_up = np.array([0, 0, 1])
        right_vector = np.cross(world_up, view_dir)
        right_vector /= np.linalg.norm(right_vector) or 1  # Avoid division by zero
        up_vector = np.cross(view_dir, right_vector)
        up_vector /= np.linalg.norm(up_vector) or 1

        # Apply adaptive pan speed
        shift = zoom_scale * (-dx * right_vector + dy * up_vector)
        self.opts['center'] += QVector3D(*shift)
        self.update()

class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Interactive GCode Preview")
        self.setGeometry(100, 100, 960, 680)
        self.selected_file = None
        self.current_plot = None
        self.polygon_border = None
        self._allowed_space_state = None
        self.num_layers = 0
        self._layer_zs = np.empty(0, dtype=np.float32)
        self._backend = None
        self._worker_thread = None
        self._worker = None
        self.processed_layers = None
        self.processed_modified = False

        # Central widget and layout
        self.central_widget = QWidget()
        self.setCentralWidget(self.central_widget)
        self.layout = QVBoxLayout(self.central_widget)
        self.layout.setContentsMargins(6, 4, 6, 4)
        self.layout.setSpacing(4)

        # Compact single-row top toolbar
        self.controls_bar = QWidget()
        self.controls_bar.setObjectName("controlsBar")
        self.controls_bar.setSizePolicy(
            QtWidgets.QSizePolicy.Expanding,
            QtWidgets.QSizePolicy.Fixed,
        )
        controls_layout = QHBoxLayout(self.controls_bar)
        controls_layout.setContentsMargins(0, 0, 0, 0)
        controls_layout.setSpacing(6)

        self.file_selection = QPushButton("Select File")
        self.file_selection.clicked.connect(self.select_file)
        controls_layout.addWidget(self.file_selection)

        self.generate_button = QPushButton("Generate Arcs")
        self.generate_button.setObjectName("primaryButton")
        self.generate_button.setEnabled(False)
        self.generate_button.clicked.connect(self.start_arc_generation)
        controls_layout.addWidget(self.generate_button)

        self.cancel_button = QPushButton("Cancel")
        self.cancel_button.setEnabled(False)
        self.cancel_button.setVisible(False)
        self.cancel_button.clicked.connect(self.cancel_arc_generation)
        controls_layout.addWidget(self.cancel_button)

        self.save_output_button = QPushButton("Save Output")
        self.save_output_button.setEnabled(False)
        self.save_output_button.clicked.connect(self.save_output)
        controls_layout.addWidget(self.save_output_button)

        controls_layout.addStretch(1)

        # Add QCheckBox to control settings visibility
        self.show_settings_checkbox = QCheckBox("Show Settings")
        self.show_settings_checkbox.setChecked(False)
        self.show_settings_checkbox.stateChanged.connect(self.on_checkbox_toggled)
        controls_layout.addWidget(self.show_settings_checkbox)
        self.layout.addWidget(self.controls_bar, stretch=0)

        # Compact status bar at the bottom so only the toolbar sits above the viewer
        self.status_bar = self.statusBar()
        self.status_bar.setSizeGripEnabled(False)
        self.status_label = QLabel("Select a G-code file to begin.")
        self.status_label.setObjectName("statusLabel")
        self.status_label.setSizePolicy(
            QtWidgets.QSizePolicy.Expanding,
            QtWidgets.QSizePolicy.Fixed,
        )
        self.status_bar.addWidget(self.status_label, 1)

        self.progress_bar = QProgressBar()
        self.progress_bar.setMinimum(0)
        self.progress_bar.setMaximum(100)
        self.progress_bar.setValue(0)
        self.progress_bar.setFixedWidth(220)
        self.progress_bar.setFixedHeight(16)
        self.progress_bar.setVisible(False)
        self.status_bar.addPermanentWidget(self.progress_bar)

        # Splitter for settings and preview
        self.splitter = QSplitter(Qt.Horizontal)
        
        # Settings menu
        self.settings_menu = SettingsMenu(os.path.join(HERE, 'settings.json'), os.path.join(HERE, 'defaults'))
        self.settings_menu.settingsChanged.connect(self.on_settings_changed)
        self.settings_menu.setVisible(False)
        self.settings_menu.setMinimumWidth(200)  # Minimum width for settings
        self.settings_menu.setSizePolicy(QtWidgets.QSizePolicy.MinimumExpanding, 
                                       QtWidgets.QSizePolicy.Expanding)
        self.splitter.addWidget(self.settings_menu)

        # Preview widget
        self.preview_widget = QWidget()
        self.preview_widget.setMinimumWidth(400)  # Minimum width for preview
        self.preview_widget.setSizePolicy(QtWidgets.QSizePolicy.Expanding, 
                                        QtWidgets.QSizePolicy.Expanding)
        self.preview_layout = QHBoxLayout(self.preview_widget)
        self.preview_layout.setContentsMargins(0, 0, 0, 0)
        self.preview_layout.setSpacing(4)
        self.preview = PyQtGraphCanvas()
        # Add layer slider
        self.layer_slider = SliderWithEdit(value=0, min_value=0, max_value=100, step_size=1,
                                           orientation=Qt.Vertical, line_edit_position='above')
        self.layer_slider.setVisible(False)  # Initially hidden
        self.layer_slider.setFixedWidth(60)
        self.layer_slider.valueChanged.connect(self.on_layer_slider_changed)
        # Warm up Numba parser in the background using a writable buffer
        # matching the exact dtype/mutability returned by np.fromfile.
        def _warmup():
            sample = np.frombuffer(
                b"G90\nM83\nG1 X0 Y0 Z0.2\nG1 X1 Y1 E0.1\nG1 X2 Y1 E0.1\n",
                dtype=np.uint8,
            ).copy()
            nodes, seg_starts, seg_ends, seg_zs, seg_count, _, _ = _parse_gcode_bytes_numba(sample)
            _finalize_layers(nodes, seg_starts, seg_ends, seg_zs, seg_count)

        threading.Thread(target=_warmup, daemon=True).start()
        self.preview_layout.addWidget(self.preview)
        self.preview_layout.addWidget(self.layer_slider)
        self.splitter.addWidget(self.preview_widget)

        # Set initial splitter sizes
        self.splitter.setSizes([200, 600])  # Initial ratio: 1/3 settings, 2/3 preview
        
        # Set stretch factors to maintain proportions
        self.splitter.setStretchFactor(0, 1)
        self.splitter.setStretchFactor(1, 3)

        self.layout.addWidget(self.splitter, stretch=1)

    def on_checkbox_toggled(self, state):
        if state == Qt.Checked:
            self.settings_menu.setVisible(True)
            # Restore reasonable splitter sizes when showing settings
            current_sizes = self.splitter.sizes()
            if sum(current_sizes) == 0:
                current_sizes = [200, 600]
            else:
                total = sum(current_sizes)
                current_sizes = [max(200, int(total * 0.25)), int(total * 0.75)]
            self.splitter.setSizes(current_sizes)
        else:
            # Store current sizes before hiding
            self.last_sizes = self.splitter.sizes()
            self.settings_menu.setVisible(False)
            # Expand preview to full width when hiding settings
            self.splitter.setSizes([0, sum(self.splitter.sizes())])

    def on_layer_slider_changed(self, value):
        if self.current_plot is not None:
            self.current_plot.set_max_layer(value)

    def select_file(self):
        file_name, _ = QFileDialog.getOpenFileName(
            self, "Select File", "", "G-code Files (*.gcode *.gco *.g);;All Files (*)"
        )
        if file_name:
            self.selected_file = file_name
            self.processed_layers = None
            self.processed_modified = False
            self.save_output_button.setEnabled(False)
            self.generate_button.setEnabled(True)
            self.setWindowTitle(f"Interactive GCode Preview — {os.path.basename(file_name)}")
            self.status_label.setText(f"Loaded: {os.path.basename(file_name)}")
            self.update_preview()
            self.show_settings_checkbox.setChecked(True)

    def _layer_index_for_z(self, z):
        if z is None or self._layer_zs is None or len(self._layer_zs) == 0:
            return None
        try:
            z_val = float(z)
        except (TypeError, ValueError):
            return None
        if not np.isfinite(z_val):
            return None
        return int(np.argmin(np.abs(self._layer_zs - z_val)))

    def _set_slider_quiet(self, idx):
        was_blocked = self.layer_slider.blockSignals(True)
        try:
            self.layer_slider.setValue(idx)
        finally:
            self.layer_slider.blockSignals(was_blocked)

    def _set_preview_to_z(self, z):
        idx = self._layer_index_for_z(z)
        if idx is None or self.current_plot is None:
            return
        if int(round(self.layer_slider.value())) != idx:
            self._set_slider_quiet(idx)
        self.current_plot.set_max_layer(idx)

    def _apply_preview_data(self, nodes, layer_end, num_layers, centroid, layer_zs=None, recenter=True, focus_z=None):
        if nodes is None or num_layers == 0 or len(layer_end) == 0:
            return

        old_max = max(self.num_layers - 1, 0)
        was_at_top = (self.num_layers == 0) or (int(round(self.layer_slider.value())) >= old_max)
        prev_val = int(round(self.layer_slider.value()))

        self.num_layers = num_layers
        if layer_zs is not None:
            self._layer_zs = layer_zs
        self.draw_allowed_space_border(self.settings_menu.data)

        if self.current_plot is None:
            self.current_plot = GCodeCapsuleItem(radius=0.44)
            self.preview.addItem(self.current_plot)

        max_layer_idx = max(num_layers - 1, 0)
        focus_idx = self._layer_index_for_z(focus_z) if focus_z is not None else None
        if focus_idx is not None:
            target_val = min(focus_idx, max_layer_idx)
        else:
            target_val = max_layer_idx if (recenter or was_at_top) else min(prev_val, max_layer_idx)

        self.current_plot.set_gcode_data(nodes, layer_end, num_layers, radius=0.44, max_layer=target_val)

        self.layer_slider.setRange(0, max_layer_idx, step_size=1)
        self._set_slider_quiet(target_val)
        self.layer_slider.setVisible(True)

        if recenter:
            self.preview.setCameraPosition(
                distance=self.preview.opts['distance'],
                elevation=30,
                azimuth=-45,
                pos=QVector3D(float(centroid[0]), float(centroid[1]), float(centroid[2]))
            )

    def update_preview(self):
        if self.selected_file is None:
            return

        nodes, layer_end, num_layers, centroid, layer_zs = parse_gcode_fast(self.selected_file, return_zs=True)
        self._apply_preview_data(nodes, layer_end, num_layers, centroid, layer_zs=layer_zs, recenter=True)

    def _set_processing_state(self, running):
        self.file_selection.setEnabled(not running)
        self.generate_button.setEnabled((not running) and self.selected_file is not None)
        self.cancel_button.setVisible(running)
        self.cancel_button.setEnabled(running)
        self.progress_bar.setVisible(running)
        if running:
            self.save_output_button.setEnabled(False)
            self.progress_bar.setValue(0)
        else:
            self.save_output_button.setEnabled(bool(self.processed_layers) and self.processed_modified)

    def _cleanup_worker(self):
        self._worker = None
        self._worker_thread = None

    def start_arc_generation(self):
        if self.selected_file is None or self._worker_thread is not None:
            return

        if self._backend is None:
            try:
                self._backend = _load_arc_backend()
            except Exception as e:
                msg = (
                    f"Could not load arc_overhangs_v1.0.0.py:\n{e}\n\n"
                    "Make sure all dependencies from requirements.txt are installed "
                    "in this Python environment."
                )
                self.status_label.setText(f"Backend error: {e}")
                QMessageBox.warning(self, "Missing Backend Dependency", msg)
                return

        self.processed_layers = None
        self.processed_modified = False
        if self.current_plot is not None:
            self.current_plot.clear_layer_patches()
        self._set_processing_state(True)
        self.status_label.setText("Starting arc generation...")

        self._worker_thread = QThread(self)
        self._worker = ArcGenerationWorker(
            self.selected_file,
            self.settings_menu.data,
            self._backend,
        )
        self._worker.moveToThread(self._worker_thread)

        self._worker_thread.started.connect(self._worker.run)
        self._worker.layerPatched.connect(self.on_layer_patched)
        self._worker.progressUpdated.connect(self.on_progress_updated)
        self._worker.statusUpdated.connect(self.on_status_updated)
        self._worker.warningReceived.connect(self.on_warning_received)
        self._worker.finished.connect(self.on_generation_finished)
        self._worker.failed.connect(self.on_generation_failed)
        self._worker.finished.connect(self._worker_thread.quit)
        self._worker.failed.connect(self._worker_thread.quit)
        self._worker_thread.finished.connect(self._worker.deleteLater)
        self._worker_thread.finished.connect(self._worker_thread.deleteLater)
        self._worker_thread.finished.connect(self._cleanup_worker)

        self._worker_thread.start()

    def cancel_arc_generation(self):
        if self._worker is not None:
            self.cancel_button.setEnabled(False)
            self.status_label.setText("Cancelling...")
            self._worker.cancel()

    @pyqtSlot(object, object)
    def on_layer_patched(self, z, patch_nodes):
        if self.current_plot is None or patch_nodes is None or patch_nodes.shape[0] < 2:
            return
        lid = self._layer_index_for_z(z)
        if lid is None:
            return
        t = np.float32(lid) * np.float32(1.0 / max(self.num_layers, 1))
        valid_mask = patch_nodes[:, 3] >= 0.0
        patch_nodes[valid_mask, 3] = t
        self._set_slider_quiet(lid)
        self.current_plot.set_layer_patch(lid, patch_nodes, max_layer=lid)

    @pyqtSlot(int, int, object)
    def on_progress_updated(self, current, total, z):
        if total > 0:
            self.progress_bar.setMaximum(total)
            self.progress_bar.setValue(current)
        if z is not None:
            self._set_preview_to_z(z)

    @pyqtSlot(str)
    def on_status_updated(self, message):
        self.status_label.setText(message)

    @pyqtSlot(str)
    def on_warning_received(self, message):
        self.status_label.setText(f"Warning: {message}")

    @pyqtSlot(dict)
    def on_generation_finished(self, result):
        self.processed_layers = result.get('layers')
        self.processed_modified = bool(result.get('modified', False))
        cancelled = bool(result.get('cancelled', False))
        num_overhangs = int(result.get('num_overhangs', 0))
        self._set_processing_state(False)

        if cancelled:
            self.status_label.setText("Generation cancelled.")
        elif self.processed_modified:
            self.status_label.setText(
                f"Complete: {num_overhangs} overhang layer(s) converted to arcs."
            )
        elif num_overhangs > 0:
            self.status_label.setText(
                f"Found {num_overhangs} overhang(s), but no arcs could be generated."
            )
        else:
            self.status_label.setText(
                "Complete: no matching overhangs found."
            )

    @pyqtSlot(str)
    def on_generation_failed(self, error_message):
        self._set_processing_state(False)
        self.status_label.setText(f"Error: {error_message}")
        QMessageBox.critical(self, "Arc Generation Failed", error_message)

    def save_output(self):
        if not self.processed_layers:
            return

        configured_path = (
            self.settings_menu.data
            .get("General Settings", {})
            .get("Path2Output", {})
            .get("value", "")
        )
        default_path = ""
        if configured_path and os.path.isdir(os.path.dirname(configured_path)):
            default_path = configured_path
        elif self.selected_file:
            stem, ext = os.path.splitext(self.selected_file)
            default_path = f"{stem}_arcs{ext or '.gcode'}"

        output_path, _ = QFileDialog.getSaveFileName(
            self,
            "Save Processed G-code",
            default_path,
            "G-code Files (*.gcode *.gco *.g);;All Files (*)",
        )
        if not output_path:
            return

        try:
            with open(output_path, 'w', encoding='UTF-8') as f:
                for layer_lines in self.processed_layers:
                    f.writelines(layer_lines)
            self.status_label.setText(f"Saved: {output_path}")
        except OSError as e:
            self.status_label.setText(f"Save failed: {e}")
            QMessageBox.critical(self, "Save Failed", f"Could not write output file:\n{e}")

    def update_mesh_alpha(self, threshold_layer):
        if self.current_plot is not None:
            self.current_plot.set_max_layer(threshold_layer)

    def closeEvent(self, event):
        if self._worker_thread is not None:
            if self._worker is not None:
                self._worker.cancel()
            self._worker_thread.quit()
            self._worker_thread.wait(3000)
        if self.current_plot is not None:
            self.preview.makeCurrent()
            self.current_plot.destroy_gl()
            self.preview.doneCurrent()
        super().closeEvent(event)

    def on_settings_changed(self, settings_data):
        self.settings_menu.save_button.setText("Save Settings*")
        self.draw_allowed_space_border(settings_data)

    def draw_allowed_space_border(self, settings_data):
        general_arc = settings_data.get("General Arc Settings", {})
        enabled = bool(general_arc.get("CheckForAllowedSpace", {}).get("value", False))

        valid_points = []
        if enabled:
            allowed_space = general_arc.get("AllowedSpaceForArcs", {}).get("value", [])
            for pt in allowed_space:
                if isinstance(pt, (list, tuple)) and len(pt) >= 2:
                    try:
                        valid_points.append((float(pt[0]), float(pt[1])))
                    except (TypeError, ValueError):
                        pass

        new_state = (enabled, tuple(valid_points)) if enabled and len(valid_points) >= 3 else (False, ())
        if new_state == self._allowed_space_state:
            return
        self._allowed_space_state = new_state

        if self.polygon_border is not None:
            self.preview.removeItem(self.polygon_border)
            self.polygon_border = None

        if not new_state[0]:
            return  # Don't need to draw

        # Close the polygon without mutating settings_data.
        points = list(valid_points)
        if points[0] != points[-1]:
            points.append(points[0])

        # Convert 2D points into 3D coordinates with z=0.
        points_3d = np.array([[x, y, 0.0] for x, y in points], dtype=np.float32)

        # Create a line plot item to draw the polygon border.
        self.polygon_border = gl.GLLinePlotItem(
            pos=points_3d,
            color=(0.6, 0.6, 0.6, 0.6),  # gray border
            width=2,
            # mode='line_strip'
        )
        # Add the polygon border to the preview widget.
        self.preview.addItem(self.polygon_border)

    def rotate_vector(self, v, axis, theta):
        """Rodriguez rotation with safety checks"""
        axis_norm = np.linalg.norm(axis)
        if axis_norm < 1e-6:
            return v
        axis = axis / axis_norm
        return (v * np.cos(theta) + 
                np.cross(axis, v) * np.sin(theta) + 
                axis * np.dot(axis, v) * (1 - np.cos(theta)))

class SettingsMenu(QWidget):

    settingsChanged = pyqtSignal(dict)  # Signal to notify settings changes
    def __init__(self, json_file, defaults_file):
        super().__init__()
        self.json_file = json_file
        self.defaults_file = defaults_file
        with open(self.json_file, 'r', encoding='utf-8') as f:
            self.data = json.load(f)
        self.init_ui()

    def init_ui(self):
        # Create a scroll area
        self.scroll_area = QScrollArea()
        self.scroll_area.setWidgetResizable(True)

        # Populate the scroll area with setting widgets
        self.rebuild_widgets()

        # Set the scroll area as part of the main layout
        main_layout = QVBoxLayout()
        main_layout.addWidget(self.scroll_area)

        # Add a button to save settings
        self.save_button = QPushButton("Save Settings")
        self.save_button.clicked.connect(self.save_settings)
        main_layout.addWidget(self.save_button)

        # Add a button to undo changes
        self.undo_button = QPushButton("Undo Changes")
        self.undo_button.clicked.connect(self.undo_changes)
        main_layout.addWidget(self.undo_button)

        # Add a button to reset settings to default
        self.reset_button = QPushButton("Reset to Default")
        self.reset_button.clicked.connect(self.reset_settings)
        main_layout.addWidget(self.reset_button)

        # Set the main layout for the SettingsMenu
        self.setLayout(main_layout)

    def rebuild_widgets(self):
        scrollbar = self.scroll_area.verticalScrollBar()
        scroll_pos = scrollbar.value()

        self.content_widget = QWidget()
        self.content_layout = QVBoxLayout()
        self.content_widget.setLayout(self.content_layout)
        self.create_widgets(self.data, self.content_layout)
        self.scroll_area.setWidget(self.content_widget)

        scrollbar.setValue(scroll_pos)

    def create_widgets(self, data, layout, parent_data=None, key=None):
        if isinstance(data, dict):
            for k, v in data.items():
                if isinstance(v, dict) and 'value' in v and 'description' in v:
                    setting_value = v['value']
                    setting_description = v['description']
                    
                    # Create a QGroupBox for the setting, using 'name' if available
                    group_box = QGroupBox(v.get('name', k))  # Use 'name' if present, else use k
                    group_box.setToolTip(setting_description)
                    
                    # Create a layout for the group box
                    group_layout = QVBoxLayout()
                    group_box.setLayout(group_layout)
                    
                    # Create widget based on the type of 'value'
                    if isinstance(setting_value, bool):
                        check_box = QCheckBox(k)
                        check_box.setChecked(setting_value)
                        check_box.setToolTip(setting_description)
                        group_layout.addWidget(check_box)
                        check_box.stateChanged.connect(
                            lambda state, d=data, k=k: self.update_bool(d, k, state)
                        )
                    elif isinstance(setting_value, (int, float)):
                        # Retrieve 'min' and 'max' from the data dictionary, with defaults
                        min_val = v.get('min', 0.0)
                        max_val = v.get('max', 10.0)
                        
                        # Ensure min_val is less than or equal to max_val
                        if min_val > max_val:
                            min_val, max_val = max_val, min_val
                        
                        # Clamp setting_value between min_val and max_val
                        setting_value = min(max(setting_value, min_val), max_val)
                        
                        # Determine step_size based on the type of setting_value and 'step_size' in 'v'
                        is_int = isinstance(setting_value, int) and not isinstance(setting_value, bool)
                        if is_int:
                            step_size = 1
                        else:
                            step_size = v.get('step_size', 0.1)
                        
                        # Create SliderWithEdit with min_value, max_value, and step_size
                        slider = SliderWithEdit(value=setting_value, min_value=min_val, max_value=max_val, step_size=step_size)
                        slider.setToolTip(setting_description)
                        group_layout.addWidget(slider)
                        slider.valueChanged.connect(
                            lambda value, d=data, k=k, is_int=is_int: self.update_number(d, k, value, is_int)
                        )
                    elif isinstance(setting_value, list) and all(isinstance(item, list) for item in setting_value):
                        table = QTableWidget()
                        # Add buttons for row management
                        button_layout = QHBoxLayout()
                        add_button = QPushButton("+")
                        remove_button = QPushButton("-")
                        button_layout.addWidget(add_button)
                        button_layout.addWidget(remove_button)

                        rows = len(setting_value)
                        cols = len(setting_value[0]) if rows > 0 else 2
                        table.setRowCount(rows)
                        table.setColumnCount(cols)
                        for row in range(rows):
                            for col in range(cols):
                                item = QTableWidgetItem(str(setting_value[row][col]))
                                item.setFlags(item.flags() | Qt.ItemIsEditable)
                                table.setItem(row, col, item)
                        table.setHorizontalHeaderLabels(['X', 'Y'][:cols])
                        table.setSizeAdjustPolicy(QtWidgets.QAbstractScrollArea.AdjustToContents)
                        table.setToolTip(setting_description)
                        self._resize_table(table)

                        # Connect buttons and edits
                        add_button.clicked.connect(
                            lambda _, d=data, k=k, t=table: self._on_add_table_row(d, k, t)
                        )
                        remove_button.clicked.connect(
                            lambda _, d=data, k=k, t=table: self._on_remove_table_row(d, k, t)
                        )
                        group_layout.addWidget(table)
                        group_layout.addLayout(button_layout)
                        table.itemChanged.connect(
                            lambda _, d=data, k=k, t=table: self.update_list_of_lists(d, k, t)
                        )
                    else:
                        lineEdit = QLineEdit(str(setting_value))
                        lineEdit.setToolTip(setting_description)
                        group_layout.addWidget(lineEdit)
                        lineEdit.textChanged.connect(
                            lambda text, d=data, k=k: self.update_string(d, k, text)
                        )
                    
                    # Add the group box to the main layout
                    layout.addWidget(group_box)
                else:
                    subgroup_box = QGroupBox(k)
                    subgroup_layout = QVBoxLayout()
                    subgroup_box.setLayout(subgroup_layout)
                    self.create_widgets(v, subgroup_layout, data, k)
                    layout.addWidget(subgroup_box)
        elif isinstance(data, list):
            # Handle lists that are not nested (if any)
            combo_box = QComboBox()
            for item in data:
                combo_box.addItem(str(item))
            layout.addWidget(combo_box)
            combo_box.currentIndexChanged.connect(
                lambda index, d=data, k=key: self.update_list(d, k, index)
            )
        else:
            # Handle other data types
            lineEdit = QLineEdit(str(data))
            layout.addWidget(lineEdit)

    def _resize_table(self, table):
        table.resizeColumnsToContents()
        table.resizeRowsToContents()
        width = table.verticalHeader().sizeHint().width() + table.frameWidth() * 2 + 4
        for col in range(table.columnCount()):
            width += table.columnWidth(col)
        height = table.horizontalHeader().sizeHint().height() + table.frameWidth() * 2 + 4
        for row in range(table.rowCount()):
            height += table.rowHeight(row)
        if height > 250:
            width += table.verticalScrollBar().sizeHint().width()
        table.setMinimumWidth(width)
        table.setFixedHeight(min(height, 250))

    def _on_add_table_row(self, data, key, table):
        self.add_table_row(table)
        self.update_list_of_lists(data, key, table)

    def _on_remove_table_row(self, data, key, table):
        self.remove_table_row(table)
        self.update_list_of_lists(data, key, table)

    def add_table_row(self, table):
        was_blocked = table.blockSignals(True)
        try:
            current_rows = table.rowCount()
            table.insertRow(current_rows)
            # Initialize new row with default values (0.0)
            for col in range(table.columnCount()):
                item = QTableWidgetItem("0.0")
                item.setFlags(item.flags() | Qt.ItemIsEditable)
                table.setItem(current_rows, col, item)
        finally:
            table.blockSignals(was_blocked)
        self._resize_table(table)

    def remove_table_row(self, table: QTableWidget):
        current_row = table.currentRow()
        if current_row == -1:  # No selection, remove last row
            current_row = table.rowCount() - 1
        if current_row >= 0 and table.rowCount() > 1: # Must have at least one row at all times
            table.removeRow(current_row)
            self._resize_table(table)

    def update_list_of_lists(self, data, key, table):
        rows = table.rowCount()
        cols = table.columnCount()
        new_list = []
        for row in range(rows):
            row_data = []
            for col in range(cols):
                item = table.item(row, col)
                if item is None:
                    return
                try:
                    value = float(item.text())  # Assuming numerical values
                except ValueError:
                    return
                row_data.append(value)
            new_list.append(row_data)
        # Update the data
        data[key]['value'] = new_list
        self._resize_table(table)
        self.settingsChanged.emit(self.data.copy())

    @pyqtSlot(int)
    def update_list(self, data, key, index):
        data[key]['value'] = self.data[key][index]
        self.settingsChanged.emit(self.data.copy())

    @pyqtSlot(int)
    def update_bool(self, data, key, state):
        data[key]['value'] = (state == Qt.Checked)
        self.settingsChanged.emit(self.data.copy())

    def update_number(self, data, key, value, is_int=False):
        data[key]['value'] = int(round(value)) if is_int else value
        self.settingsChanged.emit(self.data.copy())

    @pyqtSlot(str)
    def update_string(self, data, key, text):
        data[key]['value'] = text
        self.settingsChanged.emit(self.data.copy())

    def save_settings(self):
        with open(self.json_file, 'w', encoding='utf-8') as f:
            json.dump(self.data, f, indent=4)
        print("Settings saved.")
        self.settingsChanged.emit(self.data.copy())  # Emit the updated settings
        self.save_button.setText("Save Settings")

    def undo_changes(self):
        with open(self.json_file, 'r', encoding='utf-8') as f:
            self.data = json.load(f)
        self.rebuild_widgets()
        print("Changes undone.")
        self.settingsChanged.emit(self.data.copy())  # Emit the updated settings
        self.save_button.setText("Save Settings")

    def reset_settings(self):
        with open(self.defaults_file, 'r', encoding='utf-8') as f:
            self.data = json.load(f)
        self.rebuild_widgets()
        print("Settings reset to default.")
        self.settingsChanged.emit(self.data.copy())  # Emit the updated settings

class SliderWithEdit(QWidget):
    valueChanged = pyqtSignal(float)

    def __init__(self, value, parent=None, min_value=0.0, max_value=10.0, step_size=0.1,
                 orientation=Qt.Horizontal, line_edit_position='right'):
        super(SliderWithEdit, self).__init__(parent)
        self.min_value = min_value
        self.max_value = max_value
        self.step_size = step_size
        self.orientation = orientation
        self.line_edit_position = line_edit_position

        # Calculate slider range.
        self.slider_min = 0
        self.slider_max = max(0, int(round((self.max_value - self.min_value) / self.step_size)))

        # Create slider widget with the specified orientation.
        self.slider = QSlider(self.orientation)
        self.slider.setMinimum(self.slider_min)
        self.slider.setMaximum(self.slider_max)

        # Create the QLineEdit with a validator.
        self.lineEdit = QLineEdit()
        self.lineEdit.setValidator(QDoubleValidator(self.min_value, self.max_value, 10, self))

        # Set up the layout based on orientation and line_edit_position.
        if self.orientation == Qt.Horizontal:
            layout = QHBoxLayout()
            if self.line_edit_position in ('left', 'before'):
                layout.addWidget(self.lineEdit, stretch=0)
                layout.addWidget(self.slider, stretch=1)
            else:  # defaults to right or after
                layout.addWidget(self.slider, stretch=1)
                layout.addWidget(self.lineEdit, stretch=0)
        else:  # Vertical orientation
            layout = QVBoxLayout()
            if self.line_edit_position in ('above', 'top'):
                layout.addWidget(self.lineEdit, stretch=0)
                layout.addWidget(self.slider, stretch=1)
            elif self.line_edit_position in ('below', 'bottom'):
                layout.addWidget(self.slider, stretch=1)
                layout.addWidget(self.lineEdit, stretch=0)
            else:
                # Fallback: slider first then lineEdit.
                layout.addWidget(self.slider, stretch=1)
                layout.addWidget(self.lineEdit, stretch=0)
        self.setLayout(layout)

        # Set initial value.
        self.setValue(value)

        # Connect signals and slots.
        self.slider.valueChanged.connect(self.update_line_edit)
        self.lineEdit.editingFinished.connect(self.update_slider)

    def slider_to_float(self, slider_value):
        return self.min_value + slider_value * self.step_size

    def float_to_slider(self, value):
        value = max(self.min_value, min(self.max_value, value))
        slider_value = int(round((value - self.min_value) / self.step_size))
        slider_value = max(self.slider_min, min(self.slider_max, slider_value))
        return slider_value

    def update_line_edit(self, slider_value):
        value = self.slider_to_float(slider_value)
        # Format value to remove trailing zeros.
        formatted = f"{value:.10f}"
        if '.' in formatted:
            formatted = formatted.rstrip('0').rstrip('.')
        self.lineEdit.setText(formatted)
        self.valueChanged.emit(value)

    def update_slider(self):
        text = self.lineEdit.text().strip()
        if not text:
            self.update_line_edit(self.slider.value())
            return
        try:
            value = float(text)
        except ValueError:
            self.update_line_edit(self.slider.value())
            return
        slider_value = self.float_to_slider(value)
        if slider_value != self.slider.value():
            self.slider.setValue(slider_value)
        else:
            self.update_line_edit(slider_value)

    def setValue(self, value):
        slider_value = self.float_to_slider(value)
        was_blocked = self.slider.blockSignals(True)
        self.slider.setValue(slider_value)
        self.slider.blockSignals(was_blocked)
        self.update_line_edit(slider_value)

    def value(self):
        slider_value = self.slider.value()
        return self.slider_to_float(slider_value)

    def setRange(self, min_value, max_value, step_size):
        self.min_value = min_value
        self.max_value = max_value
        self.step_size = step_size
        self.slider_min = 0
        self.slider_max = max(0, int(round((self.max_value - self.min_value) / self.step_size)))
        was_blocked = self.slider.blockSignals(True)
        self.slider.setMinimum(self.slider_min)
        self.slider.setMaximum(self.slider_max)
        self.slider.blockSignals(was_blocked)
        self.lineEdit.setValidator(QDoubleValidator(self.min_value, self.max_value, 10, self))


_POW10_NEG = np.array([10.0 ** (-k) for k in range(16)], dtype=np.float64)


@njit(cache=True, boundscheck=False)
def _parse_float_bytes(buf, start, end):
    i = start
    neg = False
    if i < end:
        c = buf[i]
        if c == 45:  # '-'
            neg = True
            i += 1
        elif c == 43:  # '+'
            i += 1

    int_part = 0.0
    while i < end:
        c = buf[i]
        if 48 <= c <= 57:
            int_part = int_part * 10.0 + (c - 48)
            i += 1
        else:
            break

    val = int_part
    if i < end and buf[i] == 46:  # '.'
        i += 1
        frac = 0.0
        digits = 0
        while i < end:
            c = buf[i]
            if 48 <= c <= 57:
                if digits < 15:
                    frac = frac * 10.0 + (c - 48)
                    digits += 1
                i += 1
            else:
                break
        if digits > 0:
            val += frac * _POW10_NEG[digits]

    if i < end and (buf[i] == 69 or buf[i] == 101):  # 'E' or 'e'
        i += 1
        eneg = False
        if i < end:
            c = buf[i]
            if c == 45:
                eneg = True
                i += 1
            elif c == 43:
                i += 1
        exp = 0
        while i < end:
            c = buf[i]
            if 48 <= c <= 57:
                exp = exp * 10 + (c - 48)
                i += 1
            else:
                break
        if eneg:
            val *= (10.0 ** (-exp))
        else:
            val *= (10.0 ** exp)

    if neg:
        val = -val
    return np.float32(val)


@njit(cache=True, boundscheck=False)
def _parse_gcode_bytes_numba(buf):
    """Single-pass Numba G-code parser over raw uint8 bytes.

    Returns compact polyline nodes (N, 4) float32 where xyz = position and
    w = raw Z layer (or -1.0 sentinel between polylines), plus per-polyline
    metadata (seg_starts, seg_ends, seg_zs) and centroid sum/count.
    """
    n = buf.shape[0]
    max_nodes = n // 10 + 1024
    nodes = np.empty((max_nodes, 4), dtype=np.float32)
    node_count = 0

    max_segs = n // 64 + 1024
    seg_starts = np.empty(max_segs, dtype=np.int32)
    seg_ends = np.empty(max_segs, dtype=np.int32)
    seg_zs = np.empty(max_segs, dtype=np.float32)
    seg_count = 0
    cur_seg_start = 0

    cur_x = np.float32(0.0)
    cur_y = np.float32(0.0)
    cur_z = np.float32(0.0)
    cur_e = np.float32(0.0)
    abs_xyz = True
    abs_e = False  # default relative (M83); updated when M82/M83 is seen

    in_seg = False
    has_pos = False
    last_z = np.float32(0.0)

    sum_x = 0.0
    sum_y = 0.0
    sum_z = 0.0
    pt_count = 0

    i = 0
    while i < n:
        # Skip leading spaces/tabs/CR/LF
        while i < n:
            c = buf[i]
            if c == 32 or c == 9 or c == 13 or c == 10:
                i += 1
            else:
                break
        if i >= n:
            break

        c = buf[i]
        # Skip full-line comments quickly
        if c == 59:  # ';'
            while i < n and buf[i] != 10:
                i += 1
            i += 1
            continue

        # Normalize ASCII letter to uppercase
        cmd = c
        if 97 <= cmd <= 122:
            cmd -= 32

        if cmd == 71:  # 'G'
            i += 1
            code = 0
            while i < n:
                dc = buf[i]
                if 48 <= dc <= 57:
                    code = code * 10 + (dc - 48)
                    i += 1
                else:
                    break

            if code == 0 or code == 1:
                has_x = False
                has_y = False
                has_z = False
                has_e = False
                x_val = np.float32(0.0)
                y_val = np.float32(0.0)
                z_val = np.float32(0.0)
                e_val = np.float32(0.0)

                while i < n:
                    tc = buf[i]
                    if tc == 10 or tc == 59:  # '\n' or ';'
                        break
                    if tc == 32 or tc == 9 or tc == 13:
                        i += 1
                        continue
                    p = tc
                    if 97 <= p <= 122:
                        p -= 32
                    i += 1
                    tok_start = i
                    while i < n:
                        ec = buf[i]
                        if ec == 32 or ec == 9 or ec == 13 or ec == 10 or ec == 59:
                            break
                        i += 1
                    if p == 88:  # X
                        has_x = True
                        x_val = _parse_float_bytes(buf, tok_start, i)
                    elif p == 89:  # Y
                        has_y = True
                        y_val = _parse_float_bytes(buf, tok_start, i)
                    elif p == 90:  # Z
                        has_z = True
                        z_val = _parse_float_bytes(buf, tok_start, i)
                    elif p == 69:  # E
                        has_e = True
                        e_val = _parse_float_bytes(buf, tok_start, i)

                # Advance past inline comment if stopped at ';'
                if i < n and buf[i] == 59:
                    while i < n and buf[i] != 10:
                        i += 1
                if i < n and buf[i] == 10:
                    i += 1

                nx = (x_val if abs_xyz else cur_x + x_val) if has_x else cur_x
                ny = (y_val if abs_xyz else cur_y + y_val) if has_y else cur_y
                nz = (z_val if abs_xyz else cur_z + z_val) if has_z else cur_z

                de = np.float32(0.0)
                if has_e:
                    if abs_e:
                        de = e_val - cur_e
                        cur_e = e_val
                    else:
                        de = e_val
                        cur_e += e_val

                moved_xy = (has_x or has_y) and ((nx != cur_x) or (ny != cur_y))
                extruding = has_e and (de > 0.0)

                if extruding and moved_xy and has_pos:
                    if node_count + 4 >= nodes.shape[0]:
                        new_nodes = np.empty((nodes.shape[0] * 2, 4), dtype=np.float32)
                        new_nodes[:node_count] = nodes[:node_count]
                        nodes = new_nodes
                    if not in_seg or (nz != last_z):
                        if in_seg:
                            # Close previous polyline
                            if seg_count >= seg_starts.shape[0]:
                                ns = seg_starts.shape[0] * 2
                                new_ss = np.empty(ns, dtype=np.int32)
                                new_se = np.empty(ns, dtype=np.int32)
                                new_sz = np.empty(ns, dtype=np.float32)
                                new_ss[:seg_count] = seg_starts[:seg_count]
                                new_se[:seg_count] = seg_ends[:seg_count]
                                new_sz[:seg_count] = seg_zs[:seg_count]
                                seg_starts = new_ss
                                seg_ends = new_se
                                seg_zs = new_sz
                            seg_starts[seg_count] = cur_seg_start
                            seg_ends[seg_count] = node_count
                            seg_zs[seg_count] = last_z
                            seg_count += 1

                            nodes[node_count, 0] = 0.0
                            nodes[node_count, 1] = 0.0
                            nodes[node_count, 2] = 0.0
                            nodes[node_count, 3] = -1.0
                            node_count += 1

                        cur_seg_start = node_count
                        nodes[node_count, 0] = cur_x
                        nodes[node_count, 1] = cur_y
                        nodes[node_count, 2] = nz
                        nodes[node_count, 3] = nz
                        node_count += 1
                        in_seg = True

                        sum_x += cur_x
                        sum_y += cur_y
                        sum_z += nz
                        pt_count += 1

                    nodes[node_count, 0] = nx
                    nodes[node_count, 1] = ny
                    nodes[node_count, 2] = nz
                    nodes[node_count, 3] = nz
                    node_count += 1
                    last_z = nz

                    sum_x += nx
                    sum_y += ny
                    sum_z += nz
                    pt_count += 1
                else:
                    if in_seg:
                        if seg_count >= seg_starts.shape[0]:
                            ns = seg_starts.shape[0] * 2
                            new_ss = np.empty(ns, dtype=np.int32)
                            new_se = np.empty(ns, dtype=np.int32)
                            new_sz = np.empty(ns, dtype=np.float32)
                            new_ss[:seg_count] = seg_starts[:seg_count]
                            new_se[:seg_count] = seg_ends[:seg_count]
                            new_sz[:seg_count] = seg_zs[:seg_count]
                            seg_starts = new_ss
                            seg_ends = new_se
                            seg_zs = new_sz
                        seg_starts[seg_count] = cur_seg_start
                        seg_ends[seg_count] = node_count
                        seg_zs[seg_count] = last_z
                        seg_count += 1

                        nodes[node_count, 0] = 0.0
                        nodes[node_count, 1] = 0.0
                        nodes[node_count, 2] = 0.0
                        nodes[node_count, 3] = -1.0
                        node_count += 1
                        in_seg = False

                cur_x = nx
                cur_y = ny
                cur_z = nz
                if has_x and has_y:
                    has_pos = True
                continue

            elif code == 90:
                abs_xyz = True
            elif code == 91:
                abs_xyz = False
            elif code == 92:
                while i < n:
                    tc = buf[i]
                    if tc == 10 or tc == 59:
                        break
                    if tc == 32 or tc == 9 or tc == 13:
                        i += 1
                        continue
                    p = tc
                    if 97 <= p <= 122:
                        p -= 32
                    i += 1
                    tok_start = i
                    while i < n:
                        ec = buf[i]
                        if ec == 32 or ec == 9 or ec == 13 or ec == 10 or ec == 59:
                            break
                        i += 1
                    if p == 69:
                        cur_e = _parse_float_bytes(buf, tok_start, i)
                    elif p == 88:
                        cur_x = _parse_float_bytes(buf, tok_start, i)
                    elif p == 89:
                        cur_y = _parse_float_bytes(buf, tok_start, i)
                    elif p == 90:
                        cur_z = _parse_float_bytes(buf, tok_start, i)

        elif cmd == 77:  # 'M'
            i += 1
            code = 0
            while i < n:
                dc = buf[i]
                if 48 <= dc <= 57:
                    code = code * 10 + (dc - 48)
                    i += 1
                else:
                    break
            if code == 82:
                abs_e = True
            elif code == 83:
                abs_e = False

        # Skip remainder of line
        while i < n and buf[i] != 10:
            i += 1
        i += 1

    if in_seg:
        if seg_count >= seg_starts.shape[0]:
            ns = seg_starts.shape[0] * 2
            new_ss = np.empty(ns, dtype=np.int32)
            new_se = np.empty(ns, dtype=np.int32)
            new_sz = np.empty(ns, dtype=np.float32)
            new_ss[:seg_count] = seg_starts[:seg_count]
            new_se[:seg_count] = seg_ends[:seg_count]
            new_sz[:seg_count] = seg_zs[:seg_count]
            seg_starts = new_ss
            seg_ends = new_se
            seg_zs = new_sz
        seg_starts[seg_count] = cur_seg_start
        seg_ends[seg_count] = node_count
        seg_zs[seg_count] = last_z
        seg_count += 1

    centroid = np.empty(3, dtype=np.float32)
    if pt_count > 0:
        inv_cnt = 1.0 / pt_count
        centroid[0] = np.float32(sum_x * inv_cnt)
        centroid[1] = np.float32(sum_y * inv_cnt)
        centroid[2] = np.float32(sum_z * inv_cnt)
    else:
        centroid[0] = 0.0
        centroid[1] = 0.0
        centroid[2] = 0.0

    return (
        nodes[:node_count],
        seg_starts[:seg_count],
        seg_ends[:seg_count],
        seg_zs[:seg_count],
        seg_count,
        pt_count,
        centroid,
    )


@njit(cache=True, boundscheck=False)
def _is_monotonic_nondecreasing(arr, n):
    for i in range(1, n):
        if arr[i] < arr[i - 1]:
            return False
    return True


@njit(cache=True, boundscheck=False)
def _assign_layers_inplace(nodes, seg_starts, seg_ends, seg_layer_ids, num_layers):
    inv_layers = np.float32(1.0 / max(num_layers, 1))
    layer_end = np.zeros(num_layers, dtype=np.int32)
    seg_count = seg_starts.shape[0]
    for s in range(seg_count):
        lid = seg_layer_ids[s]
        t = np.float32(lid) * inv_layers
        st = seg_starts[s]
        en = seg_ends[s]
        for k in range(st, en):
            nodes[k, 3] = t
        if en - 1 > layer_end[lid]:
            layer_end[lid] = en - 1
    running = 0
    for l in range(num_layers):
        if layer_end[l] < running:
            layer_end[l] = running
        else:
            running = layer_end[l]
    return layer_end


@njit(cache=True, boundscheck=False)
def _repack_sorted_layers(nodes, seg_starts, seg_ends, order, seg_layer_ids, num_layers):
    inv_layers = np.float32(1.0 / max(num_layers, 1))
    seg_count = order.shape[0]
    total_nodes = 0
    for idx in range(seg_count):
        s = order[idx]
        total_nodes += seg_ends[s] - seg_starts[s]
    total_nodes += max(seg_count - 1, 0)

    out = np.empty((total_nodes, 4), dtype=np.float32)
    layer_end = np.zeros(num_layers, dtype=np.int32)
    cursor = 0
    for idx in range(seg_count):
        s = order[idx]
        lid = seg_layer_ids[s]
        t = np.float32(lid) * inv_layers
        st = seg_starts[s]
        en = seg_ends[s]
        for k in range(st, en):
            out[cursor, 0] = nodes[k, 0]
            out[cursor, 1] = nodes[k, 1]
            out[cursor, 2] = nodes[k, 2]
            out[cursor, 3] = t
            cursor += 1
        if cursor - 1 > layer_end[lid]:
            layer_end[lid] = cursor - 1
        if idx + 1 < seg_count:
            out[cursor, 0] = 0.0
            out[cursor, 1] = 0.0
            out[cursor, 2] = 0.0
            out[cursor, 3] = -1.0
            cursor += 1
    running = 0
    for l in range(num_layers):
        if layer_end[l] < running:
            layer_end[l] = running
        else:
            running = layer_end[l]
    return out, layer_end


def _finalize_layers(nodes, seg_starts, seg_ends, seg_zs, seg_count):
    if seg_count == 0 or nodes.shape[0] == 0:
        return None, np.empty(0, dtype=np.int32), 0, np.empty(0, dtype=np.float32)

    unique_zs = np.unique(seg_zs)
    num_layers = int(unique_zs.shape[0])
    seg_layer_ids = np.searchsorted(unique_zs, seg_zs).astype(np.int32)

    if _is_monotonic_nondecreasing(seg_zs, seg_count):
        layer_end = _assign_layers_inplace(nodes, seg_starts, seg_ends, seg_layer_ids, num_layers)
        return nodes, layer_end, num_layers, unique_zs
    else:
        order = np.argsort(seg_zs, kind='stable').astype(np.int32)
        sorted_nodes, layer_end = _repack_sorted_layers(nodes, seg_starts, seg_ends, order, seg_layer_ids, num_layers)
        return sorted_nodes, layer_end, num_layers, unique_zs


def parse_gcode_bytes(raw, return_zs=False):
    """Parse a writable uint8 numpy array into GPU-ready (nodes, layer_end, num_layers, centroid[, unique_zs])."""
    nodes, seg_starts, seg_ends, seg_zs, seg_count, pt_count, centroid = _parse_gcode_bytes_numba(raw)
    if pt_count == 0 or seg_count == 0:
        empty = np.empty(0, dtype=np.int32)
        if return_zs:
            return None, empty, 0, centroid, np.empty(0, dtype=np.float32)
        return None, empty, 0, centroid
    nodes, layer_end, num_layers, unique_zs = _finalize_layers(nodes, seg_starts, seg_ends, seg_zs, seg_count)
    if return_zs:
        return nodes, layer_end, num_layers, centroid, unique_zs
    return nodes, layer_end, num_layers, centroid


def parse_gcode_fast(file_path, return_zs=False):
    """Fast binary G-code parser returning GPU-ready (nodes, layer_end, num_layers, centroid[, unique_zs])."""
    raw = np.fromfile(file_path, dtype=np.uint8)
    return parse_gcode_bytes(raw, return_zs=return_zs)


def parse_gcode(file_path):
    """Compatible wrapper returning a list of polyline segments [(x, y, z), ...]."""
    raw = np.fromfile(file_path, dtype=np.uint8)
    nodes, seg_starts, seg_ends, _, seg_count, _, _ = _parse_gcode_bytes_numba(raw)
    segments = []
    for s in range(seg_count):
        st = int(seg_starts[s])
        en = int(seg_ends[s])
        if en - st > 1:
            segments.append(nodes[st:en, :3].tolist())
    return segments

if __name__ == '__main__':
    app = QApplication(sys.argv)
    with open(os.path.join(HERE, 'style.qss'), "r") as f:
        app.setStyleSheet(f.read())

    window = MainWindow()
    window.show()
    # window.initializeGL()
    sys.exit(app.exec_())
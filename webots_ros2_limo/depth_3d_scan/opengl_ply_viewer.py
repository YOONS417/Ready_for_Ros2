#!/usr/bin/env python3
"""
reconstruct_from_bag.py (--gl / --normals) 출력 바이너리 PLY 전용 OpenGL 3.3 뷰어.
  python3 opengl_ply_viewer.py scene.ply [--watch]

조작:
  좌클릭 드래그          : 카메라 공전 (Orbit)
  우클릭 / Shift+좌드래그 : 카메라 이동 (Pan)
  마우스 휠              : 확대 / 축소 (Zoom)
  L                      : Phong 조명 / 원본 정점 색상(Unlit) 전환
  W                      : 와이어프레임 전환
  G                      : 바닥 그리드 표시 전환
  R                      : 카메라 자동 맞춤 초기화
  F5                     : PLY 수동 다시 불러오기 (--watch 사용 시 파일 갱신 자동 감지)
  ESC                    : 종료
"""
import argparse
import ctypes
import math
import os
import sys
import time

import numpy as np

try:
    import glfw
    from OpenGL.GL import (
        GL_ARRAY_BUFFER, GL_COLOR_BUFFER_BIT, GL_COMPILE_STATUS, GL_DEPTH_BUFFER_BIT,
        GL_DEPTH_TEST, GL_ELEMENT_ARRAY_BUFFER, GL_FALSE, GL_FILL, GL_FLOAT,
        GL_FRAGMENT_SHADER, GL_FRONT_AND_BACK, GL_LINE, GL_LINES, GL_LINK_STATUS,
        GL_MULTISAMPLE, GL_STATIC_DRAW, GL_TRIANGLES, GL_TRUE, GL_UNSIGNED_INT,
        GL_VERTEX_SHADER, glAttachShader, glBindBuffer, glBindVertexArray, glBufferData,
        glClear, glClearColor, glCompileShader, glCreateProgram, glCreateShader,
        glDeleteBuffers, glDeleteVertexArrays, glDrawArrays, glDrawElements, glEnable,
        glEnableVertexAttribArray, glGenBuffers, glGenVertexArrays, glGetProgramInfoLog,
        glGetProgramiv, glGetShaderInfoLog, glGetShaderiv, glGetUniformLocation,
        glLineWidth, glLinkProgram, glPolygonMode, glShaderSource, glUniform1i,
        glUniform3fv, glUniformMatrix4fv, glUseProgram, glVertexAttribPointer, glViewport,
    )
except ImportError as e:
    sys.exit(f'{e.name} 가 없습니다:  pip install PyOpenGL PyOpenGL_accelerate glfw numpy')

PLY_TYPE_MAP = {
    'char': 'i1', 'int8': 'i1',
    'uchar': 'u1', 'uint8': 'u1',
    'short': '<i2', 'int16': '<i2',
    'ushort': '<u2', 'uint16': '<u2',
    'int': '<i4', 'int32': '<i4',
    'uint': '<u4', 'uint32': '<u4',
    'float': '<f4', 'float32': '<f4',
    'double': '<f8', 'float64': '<f8',
}

MESH_VERT_SRC = """#version 330 core
layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 aNormal;
layout (location = 2) in vec3 aColor;

uniform mat4 uModel;
uniform mat4 uView;
uniform mat4 uProj;

out vec3 vWorldPos;
out vec3 vNormal;
out vec3 vColor;

void main() {
    vec4 world = uModel * vec4(aPos, 1.0);
    vWorldPos = world.xyz;
    vNormal = mat3(transpose(inverse(uModel))) * aNormal;
    vColor = aColor;
    gl_Position = uProj * uView * world;
}
"""

MESH_FRAG_SRC = """#version 330 core
in vec3 vWorldPos;
in vec3 vNormal;
in vec3 vColor;

uniform vec3 uCamPos;
uniform int uUseLighting;

out vec4 FragColor;

void main() {
    if (uUseLighting == 0) {
        FragColor = vec4(vColor, 1.0);
        return;
    }
    vec3 N = normalize(vNormal);
    vec3 V = normalize(uCamPos - vWorldPos);
    // 양면 조명: 카메라 쪽을 보도록 법선 방향 보정
    if (dot(N, V) < 0.0) {
        N = -N;
    }

    vec3 L1 = normalize(vec3(0.6, 1.0, 0.7));
    vec3 L2 = normalize(vec3(-0.7, 0.5, -0.5));
    float diff1 = max(dot(N, L1), 0.0);
    float diff2 = max(dot(N, L2), 0.0) * 0.35;

    vec3 H = normalize(L1 + V);
    float spec = pow(max(dot(N, H), 0.0), 32.0) * 0.12;

    vec3 lit = vColor * (0.38 + 0.62 * (diff1 + diff2)) + vec3(spec);
    FragColor = vec4(clamp(lit, 0.0, 1.0), 1.0);
}
"""

LINE_VERT_SRC = """#version 330 core
layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 aColor;

uniform mat4 uViewProj;
out vec3 vColor;

void main() {
    vColor = aColor;
    gl_Position = uViewProj * vec4(aPos, 1.0);
}
"""

LINE_FRAG_SRC = """#version 330 core
in vec3 vColor;
out vec4 FragColor;

void main() {
    FragColor = vec4(vColor, 1.0);
}
"""


def compute_vertex_normals(positions: np.ndarray, indices: np.ndarray) -> np.ndarray:
    """법선이 없는 PLY를 위해 삼각형 면 법선을 정점에 누적해 부드러운 정점 법선을 계산한다."""
    normals = np.zeros_like(positions, dtype=np.float32)
    if len(indices) == 0:
        normals[:, 1] = 1.0
        return normals
    v0 = positions[indices[:, 0]]
    v1 = positions[indices[:, 1]]
    v2 = positions[indices[:, 2]]
    fn = np.cross(v1 - v0, v2 - v0)
    np.add.at(normals, indices[:, 0], fn)
    np.add.at(normals, indices[:, 1], fn)
    np.add.at(normals, indices[:, 2], fn)
    lens = np.linalg.norm(normals, axis=1, keepdims=True)
    mask = lens[:, 0] > 1e-8
    normals[mask] /= lens[mask]
    normals[~mask] = np.array([0.0, 1.0, 0.0], dtype=np.float32)
    return normals


def load_binary_ply(path: str):
    """reconstruct_from_bag.py 가 생성한 binary_little_endian PLY를 직접 파싱한다."""
    with open(path, 'rb') as fp:
        raw = fp.read()

    marker = b'end_header\n'
    pos = raw.find(marker)
    if pos < 0:
        marker = b'end_header\r\n'
        pos = raw.find(marker)
    if pos < 0:
        raise ValueError('유효한 PLY 헤더(end_header)가 없습니다.')

    header_lines = raw[:pos].decode('ascii', errors='strict').splitlines()
    body = raw[pos + len(marker):]

    fmt = None
    cur_elem = None
    v_count = f_count = 0
    v_props = []
    f_list_types = ('u1', '<u4')

    for line in header_lines:
        parts = line.strip().split()
        if not parts:
            continue
        if parts[0] == 'format':
            fmt = parts[1]
        elif parts[0] == 'element':
            cur_elem = parts[1]
            if cur_elem == 'vertex':
                v_count = int(parts[2])
            elif cur_elem == 'face':
                f_count = int(parts[2])
        elif parts[0] == 'property' and cur_elem == 'vertex':
            v_props.append((parts[2], PLY_TYPE_MAP[parts[1]]))
        elif parts[0] == 'property' and cur_elem == 'face' and parts[1] == 'list':
            f_list_types = (PLY_TYPE_MAP[parts[2]], PLY_TYPE_MAP[parts[3]])

    if fmt != 'binary_little_endian':
        raise ValueError(f'지원하지 않는 PLY 형식: {fmt} (binary_little_endian 필요)')
    if v_count == 0:
        raise ValueError('PLY 꼭짓점이 0개입니다.')

    v_dtype = np.dtype(v_props)
    v_bytes = v_count * v_dtype.itemsize
    verts = np.frombuffer(body, dtype=v_dtype, count=v_count)
    names = set(v_dtype.names or ())

    positions = np.column_stack([
        verts['x'].astype(np.float32),
        verts['y'].astype(np.float32),
        verts['z'].astype(np.float32),
    ])

    if {'red', 'green', 'blue'}.issubset(names):
        c_div = 255.0 if verts['red'].dtype == np.uint8 else 1.0
        colors = np.column_stack([
            verts['red'].astype(np.float32) / c_div,
            verts['green'].astype(np.float32) / c_div,
            verts['blue'].astype(np.float32) / c_div,
        ])
    else:
        colors = np.full((v_count, 3), 0.78, dtype=np.float32)

    indices = np.zeros((0, 3), dtype=np.uint32)
    if f_count > 0:
        cnt_t, idx_t = f_list_types
        f_dtype = np.dtype([('n', cnt_t), ('i', idx_t, 3)])
        rem = body[v_bytes:]
        if len(rem) >= f_count * f_dtype.itemsize:
            faces = np.frombuffer(rem, dtype=f_dtype, count=f_count)
            if np.all(faces['n'] == 3):
                indices = faces['i'].astype(np.uint32, copy=True)
            else:
                # 삼각형 외 다각형이 섞인 경우 팬(fan) 분할
                tri_list = []
                off = 0
                cnt_sz = np.dtype(cnt_t).itemsize
                idx_sz = np.dtype(idx_t).itemsize
                for _ in range(f_count):
                    k = int(np.frombuffer(rem, dtype=cnt_t, count=1, offset=off)[0])
                    off += cnt_sz
                    poly = np.frombuffer(rem, dtype=idx_t, count=k, offset=off)
                    off += k * idx_sz
                    for j in range(1, k - 1):
                        tri_list.append((int(poly[0]), int(poly[j]), int(poly[j + 1])))
                indices = np.asarray(tri_list, dtype=np.uint32)

    if {'nx', 'ny', 'nz'}.issubset(names):
        normals = np.column_stack([
            verts['nx'].astype(np.float32),
            verts['ny'].astype(np.float32),
            verts['nz'].astype(np.float32),
        ])
    else:
        normals = compute_vertex_normals(positions, indices)

    interleaved = np.ascontiguousarray(np.hstack([positions, normals, colors]), dtype=np.float32)
    bmin = positions.min(axis=0)
    bmax = positions.max(axis=0)
    center = 0.5 * (bmin + bmax)
    radius = float(max(np.linalg.norm(bmax - bmin) * 0.5, 0.25))
    return interleaved, np.ascontiguousarray(indices, dtype=np.uint32), center, radius


def mat4_perspective(fov_deg: float, aspect: float, near: float, far: float) -> np.ndarray:
    f = 1.0 / math.tan(math.radians(fov_deg) * 0.5)
    m = np.zeros((4, 4), dtype=np.float32)
    m[0, 0] = f / max(aspect, 1e-6)
    m[1, 1] = f
    m[2, 2] = (far + near) / (near - far)
    m[2, 3] = (2.0 * far * near) / (near - far)
    m[3, 2] = -1.0
    return m


def mat4_look_at(eye: np.ndarray, target: np.ndarray, up: np.ndarray) -> np.ndarray:
    f = target - eye
    f = f / max(np.linalg.norm(f), 1e-8)
    s = np.cross(f, up)
    s = s / max(np.linalg.norm(s), 1e-8)
    u = np.cross(s, f)
    m = np.eye(4, dtype=np.float32)
    m[0, :3] = s
    m[1, :3] = u
    m[2, :3] = -f
    m[0, 3] = -np.dot(s, eye)
    m[1, 3] = -np.dot(u, eye)
    m[2, 3] = np.dot(f, eye)
    return m


def compile_program(vert_src: str, frag_src: str) -> int:
    def _compile(src, stype):
        sh = glCreateShader(stype)
        glShaderSource(sh, src)
        glCompileShader(sh)
        if not glGetShaderiv(sh, GL_COMPILE_STATUS):
            raise RuntimeError(glGetShaderInfoLog(sh).decode())
        return sh

    vs = _compile(vert_src, GL_VERTEX_SHADER)
    fs = _compile(frag_src, GL_FRAGMENT_SHADER)
    prog = glCreateProgram()
    glAttachShader(prog, vs)
    glAttachShader(prog, fs)
    glLinkProgram(prog)
    if not glGetProgramiv(prog, GL_LINK_STATUS):
        raise RuntimeError(glGetProgramInfoLog(prog).decode())
    return prog


def build_grid_and_axes(half_size=2.0, step=0.25):
    lines = []
    c_grid = (0.30, 0.34, 0.40)
    n = int(round(half_size / step))
    for i in range(-n, n + 1):
        d = i * step
        lines.append((d, 0.0, -half_size, *c_grid))
        lines.append((d, 0.0, half_size, *c_grid))
        lines.append((-half_size, 0.0, d, *c_grid))
        lines.append((half_size, 0.0, d, *c_grid))
    # RGB 좌표축 (X: 빨강, Y: 초록, Z: 파랑)
    axis_len = 0.40
    lines += [
        (0.0, 0.002, 0.0, 0.95, 0.25, 0.25), (axis_len, 0.002, 0.0, 0.95, 0.25, 0.25),
        (0.0, 0.002, 0.0, 0.25, 0.95, 0.35), (0.0, axis_len, 0.0, 0.25, 0.95, 0.35),
        (0.0, 0.002, 0.0, 0.30, 0.55, 1.00), (0.0, 0.002, axis_len, 0.30, 0.55, 1.00),
    ]
    return np.ascontiguousarray(lines, dtype=np.float32)


class OrbitCamera:
    def __init__(self):
        self.target = np.array([0.0, 0.3, 0.0], dtype=np.float32)
        self.yaw = 0.45
        self.pitch = 0.35
        self.dist = 2.0

    def fit(self, center: np.ndarray, radius: float):
        self.target = center.astype(np.float32).copy()
        self.yaw = 0.45
        self.pitch = 0.32
        self.dist = max(0.6, float(radius) * 2.4)

    def eye(self) -> np.ndarray:
        cp = math.cos(self.pitch)
        x = self.dist * cp * math.sin(self.yaw)
        y = self.dist * math.sin(self.pitch)
        z = self.dist * cp * math.cos(self.yaw)
        return self.target + np.array([x, y, z], dtype=np.float32)

    def pan(self, dx: float, dy: float):
        eye = self.eye()
        fwd = self.target - eye
        fwd /= max(np.linalg.norm(fwd), 1e-8)
        right = np.cross(fwd, np.array([0.0, 1.0, 0.0], dtype=np.float32))
        right /= max(np.linalg.norm(right), 1e-8)
        up = np.cross(right, fwd)
        scale = self.dist * 0.0018
        self.target += (-right * dx + up * dy) * scale


class OpenGLPlyViewer:
    def __init__(self, ply_path: str, watch: bool = False, width: int = 1280, height: int = 800):
        self.ply_path = ply_path
        self.watch = watch
        self.width = width
        self.height = height
        self.cam = OrbitCamera()

        self.use_lighting = True
        self.wireframe = False
        self.show_grid = True
        self.dragging = None
        self.last_xy = (0.0, 0.0)

        self.mesh_vao = self.mesh_vbo = self.mesh_ebo = 0
        self.index_count = 0
        self.vert_count = 0
        self.last_mtime = 0.0
        self.center = np.zeros(3, dtype=np.float32)
        self.radius = 1.0

    def upload_mesh(self, reset_camera: bool = False):
        if not os.path.isfile(self.ply_path):
            return False
        interleaved, indices, center, radius = load_binary_ply(self.ply_path)
        self.center, self.radius = center, radius
        self.vert_count = len(interleaved)
        self.index_count = indices.size

        if self.mesh_vao == 0:
            self.mesh_vao = glGenVertexArrays(1)
            self.mesh_vbo = glGenBuffers(1)
            self.mesh_ebo = glGenBuffers(1)

        glBindVertexArray(self.mesh_vao)
        glBindBuffer(GL_ARRAY_BUFFER, self.mesh_vbo)
        glBufferData(GL_ARRAY_BUFFER, interleaved.nbytes, interleaved, GL_STATIC_DRAW)

        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, self.mesh_ebo)
        glBufferData(GL_ELEMENT_ARRAY_BUFFER, indices.nbytes, indices, GL_STATIC_DRAW)

        stride = 9 * 4  # 3 pos + 3 normal + 3 color (float32)
        glEnableVertexAttribArray(0)
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, stride, ctypes.c_void_p(0))
        glEnableVertexAttribArray(1)
        glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, stride, ctypes.c_void_p(12))
        glEnableVertexAttribArray(2)
        glVertexAttribPointer(2, 3, GL_FLOAT, GL_FALSE, stride, ctypes.c_void_p(24))
        glBindVertexArray(0)

        self.last_mtime = os.path.getmtime(self.ply_path)
        if reset_camera:
            self.cam.fit(center, radius)
        print(f'[OpenGL] 로드 완료: {self.ply_path} (꼭짓점 {self.vert_count:,}, 삼각형 {self.index_count // 3:,})')
        return True

    def run(self):
        if not glfw.init():
            sys.exit('[실패] GLFW 초기화 실패 (DISPLAY 환경변수를 확인하세요).')

        glfw.window_hint(glfw.CONTEXT_VERSION_MAJOR, 3)
        glfw.window_hint(glfw.CONTEXT_VERSION_MINOR, 3)
        glfw.window_hint(glfw.OPENGL_PROFILE, glfw.OPENGL_CORE_PROFILE)
        glfw.window_hint(glfw.SAMPLES, 4)

        win = glfw.create_window(self.width, self.height, f'LIMO 3D Leak Viewer (OpenGL) - {os.path.basename(self.ply_path)}', None, None)
        if not win:
            glfw.terminate()
            sys.exit('[실패] OpenGL 3.3 창 생성 실패.')

        glfw.make_context_current(win)
        glfw.swap_interval(1)
        glEnable(GL_DEPTH_TEST)
        glEnable(GL_MULTISAMPLE)

        mesh_prog = compile_program(MESH_VERT_SRC, MESH_FRAG_SRC)
        line_prog = compile_program(LINE_VERT_SRC, LINE_FRAG_SRC)

        # 바닥 그리드 & 좌표축 버퍼
        grid_data = build_grid_and_axes(half_size=2.0, step=0.25)
        grid_vao = glGenVertexArrays(1)
        grid_vbo = glGenBuffers(1)
        glBindVertexArray(grid_vao)
        glBindBuffer(GL_ARRAY_BUFFER, grid_vbo)
        glBufferData(GL_ARRAY_BUFFER, grid_data.nbytes, grid_data, GL_STATIC_DRAW)
        glEnableVertexAttribArray(0)
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 24, ctypes.c_void_p(0))
        glEnableVertexAttribArray(1)
        glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 24, ctypes.c_void_p(12))
        glBindVertexArray(0)
        grid_verts = len(grid_data)

        if os.path.isfile(self.ply_path):
            self.upload_mesh(reset_camera=True)
        elif not self.watch:
            glfw.terminate()
            sys.exit(f'[실패] 파일이 없습니다: {self.ply_path}')
        else:
            print(f'[OpenGL] 파일 대기 중 (--watch): {self.ply_path}')

        def on_resize(_w, w, h):
            self.width, self.height = max(1, w), max(1, h)
            glViewport(0, 0, self.width, self.height)

        def on_mouse_btn(w, btn, action, mods):
            if action == glfw.PRESS:
                self.last_xy = glfw.get_cursor_pos(w)
                if btn == glfw.MOUSE_BUTTON_LEFT and not (mods & glfw.MOD_SHIFT):
                    self.dragging = 'orbit'
                elif btn in (glfw.MOUSE_BUTTON_RIGHT, glfw.MOUSE_BUTTON_MIDDLE) or (btn == glfw.MOUSE_BUTTON_LEFT and (mods & glfw.MOD_SHIFT)):
                    self.dragging = 'pan'
            elif action == glfw.RELEASE:
                self.dragging = None

        def on_cursor(_w, x, y):
            if not self.dragging:
                return
            dx, dy = x - self.last_xy[0], y - self.last_xy[1]
            self.last_xy = (x, y)
            if self.dragging == 'orbit':
                self.cam.yaw -= dx * 0.007
                self.cam.pitch = max(-1.45, min(1.45, self.cam.pitch + dy * 0.007))
            elif self.dragging == 'pan':
                self.cam.pan(dx, dy)

        def on_scroll(_w, _xoff, yoff):
            self.cam.dist = max(0.15, min(25.0, self.cam.dist * (0.88 ** yoff)))

        def on_key(w, key, _sc, action, _mods):
            if action != glfw.PRESS:
                return
            if key == glfw.KEY_ESCAPE:
                glfw.set_window_should_close(w, True)
            elif key == glfw.KEY_L:
                self.use_lighting = not self.use_lighting
                print(f'[OpenGL] 조명: {"ON (Phong)" if self.use_lighting else "OFF (Unlit RGB)"}')
            elif key == glfw.KEY_W:
                self.wireframe = not self.wireframe
            elif key == glfw.KEY_G:
                self.show_grid = not self.show_grid
            elif key == glfw.KEY_R:
                self.cam.fit(self.center, self.radius)
            elif key == glfw.KEY_F5:
                self.upload_mesh(reset_camera=True)

        glfw.set_framebuffer_size_callback(win, on_resize)
        glfw.set_mouse_button_callback(win, on_mouse_btn)
        glfw.set_cursor_pos_callback(win, on_cursor)
        glfw.set_scroll_callback(win, on_scroll)
        glfw.set_key_callback(win, on_key)

        u_model = glGetUniformLocation(mesh_prog, 'uModel')
        u_view = glGetUniformLocation(mesh_prog, 'uView')
        u_proj = glGetUniformLocation(mesh_prog, 'uProj')
        u_cam = glGetUniformLocation(mesh_prog, 'uCamPos')
        u_lit = glGetUniformLocation(mesh_prog, 'uUseLighting')
        u_vp = glGetUniformLocation(line_prog, 'uViewProj')

        model = np.eye(4, dtype=np.float32)
        last_watch_check = 0.0

        while not glfw.window_should_close(win):
            now = time.monotonic()
            if self.watch and (now - last_watch_check) > 0.6:
                last_watch_check = now
                if os.path.isfile(self.ply_path):
                    mt = os.path.getmtime(self.ply_path)
                    if mt > self.last_mtime + 1e-6:
                        try:
                            first_load = (self.index_count == 0)
                            self.upload_mesh(reset_camera=first_load)
                        except Exception as exc:
                            print(f'[OpenGL] 리로드 대기 중(쓰기 진행 중): {exc}')

            glClearColor(0.08, 0.10, 0.13, 1.0)
            glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT)

            eye = self.cam.eye()
            view = mat4_look_at(eye, self.cam.target, np.array([0.0, 1.0, 0.0], dtype=np.float32))
            proj = mat4_perspective(45.0, self.width / float(self.height), 0.02, 50.0)

            if self.show_grid:
                glPolygonMode(GL_FRONT_AND_BACK, GL_FILL)
                glUseProgram(line_prog)
                glUniformMatrix4fv(u_vp, 1, GL_TRUE, proj @ view)
                glBindVertexArray(grid_vao)
                glLineWidth(1.2)
                glDrawArrays(GL_LINES, 0, grid_verts)

            if self.mesh_vao and self.index_count > 0:
                glPolygonMode(GL_FRONT_AND_BACK, GL_LINE if self.wireframe else GL_FILL)
                glUseProgram(mesh_prog)
                glUniformMatrix4fv(u_model, 1, GL_TRUE, model)
                glUniformMatrix4fv(u_view, 1, GL_TRUE, view)
                glUniformMatrix4fv(u_proj, 1, GL_TRUE, proj)
                glUniform3fv(u_cam, 1, eye)
                glUniform1i(u_lit, 1 if self.use_lighting else 0)
                glBindVertexArray(self.mesh_vao)
                glDrawElements(GL_TRIANGLES, self.index_count, GL_UNSIGNED_INT, None)

            glBindVertexArray(0)
            glfw.swap_buffers(win)
            glfw.poll_events()

        if self.mesh_vao:
            glDeleteVertexArrays(1, [self.mesh_vao])
            glDeleteBuffers(2, [self.mesh_vbo, self.mesh_ebo])
        glDeleteVertexArrays(1, [grid_vao])
        glDeleteBuffers(1, [grid_vbo])
        glfw.terminate()


def main():
    ap = argparse.ArgumentParser(description='LIMO 3D 스캔 PLY 전용 OpenGL 3.3 뷰어')
    ap.add_argument('ply', nargs='?', default='scene.ply', help='불러올 PLY 파일 경로')
    ap.add_argument('--watch', action='store_true', help='PLY 파일 갱신 시 자동으로 다시 불러오기')
    args = ap.parse_args()
    OpenGLPlyViewer(args.ply, watch=args.watch).run()


if __name__ == '__main__':
    main()

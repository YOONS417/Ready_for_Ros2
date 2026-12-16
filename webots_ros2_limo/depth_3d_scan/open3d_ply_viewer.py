#!/usr/bin/env python3
"""
reconstruct_from_bag.py 가 만든 scene.ply 를 Open3D 창으로 보는 뷰어.
  python3 open3d_ply_viewer.py scene.ply [--watch]

OpenGL 뷰어(opengl_ply_viewer.py)와 같은 사용법입니다. PyOpenGL/glfw 없이 open3d 만 있으면 열립니다.

조작 (Open3D 기본):
  좌클릭 드래그   : 회전
  Shift+좌드래그  : 이동 (Ctrl+좌드래그도 가능)
  마우스 휠       : 확대 / 축소
  L               : 조명 켜기 / 끄기 (끄면 원래 색 그대로)
  W               : 와이어프레임 전환
  R               : 보기 초기화
  F5              : PLY 다시 불러오기 (--watch 이면 파일이 바뀔 때 자동)
  Q / ESC         : 종료
"""
import argparse
import os
import sys
import time

# Wayland 에서는 Open3D 창이 안 뜨는 경우가 있어 X11(XWayland)로 띄운다. open3d import 전에 설정해야 함.
if os.environ.get('XDG_SESSION_TYPE') == 'wayland' or os.environ.get('WAYLAND_DISPLAY'):
    os.environ['XDG_SESSION_TYPE'] = 'x11'
    os.environ.pop('WAYLAND_DISPLAY', None)

try:
    import numpy as np
    import open3d as o3d
except ImportError as e:
    sys.exit(f'{e.name} 가 없습니다:  pip install open3d==0.19.0 "numpy<2"')


def load_mesh(path):
    """PLY 를 읽어 메시로 돌려준다. 삼각형이 없으면 점구름으로 읽는다."""
    m = o3d.io.read_triangle_mesh(path)
    if len(m.triangles) > 0:
        if not m.has_vertex_normals():
            m.compute_vertex_normals()
        if not m.has_vertex_colors():
            m.paint_uniform_color([0.78, 0.78, 0.78])
        return m, f'꼭짓점 {len(m.vertices):,}개, 삼각형 {len(m.triangles):,}개'
    pc = o3d.io.read_point_cloud(path)
    if len(pc.points) == 0:
        raise ValueError(f'PLY 가 비어 있습니다: {path}')
    return pc, f'점 {len(pc.points):,}개 (삼각형 없음)'


def set_default_view(vis, geom, gl_coords):
    vc = vis.get_view_control()
    vc.set_lookat(geom.get_axis_aligned_bounding_box().get_center())
    if gl_coords:   # --gl 출력: y 위, z 화면 밖
        vc.set_up([0.0, 1.0, 0.0])
        vc.set_front([0.3, 0.5, 1.0])
    else:           # ROS odom: z 위, x 앞
        vc.set_up([0.0, 0.0, 1.0])
        vc.set_front([-1.0, -0.4, 0.6])
    vc.set_zoom(0.7)


def guess_gl_coords(geom):
    """--gl 로 만든 파일이면 바닥이 y=0 근처라서 y 범위가 0 부터 시작한다."""
    b = geom.get_axis_aligned_bounding_box()
    lo, hi = b.get_min_bound(), b.get_max_bound()
    return abs(lo[1]) < 0.05 and hi[1] > 0


def main():
    ap = argparse.ArgumentParser(description='LIMO 3D 스캔 PLY Open3D 뷰어')
    ap.add_argument('ply', nargs='?', default='scene.ply', help='불러올 PLY 파일 경로')
    ap.add_argument('--watch', action='store_true', help='PLY 파일이 바뀌면 자동으로 다시 불러오기')
    ap.add_argument('--width', type=int, default=1280)
    ap.add_argument('--height', type=int, default=800)
    a = ap.parse_args()

    path = os.path.abspath(a.ply)
    if a.watch:
        while not os.path.exists(path):
            print(f'[뷰어] {path} 가 생기길 기다리는 중...', flush=True)
            time.sleep(1.0)
    elif not os.path.exists(path):
        sys.exit(f'[실패] 파일이 없습니다: {path}')

    geom, info = load_mesh(path)
    gl_coords = guess_gl_coords(geom)
    print(f'[뷰어] {os.path.basename(path)}: {info}', flush=True)

    vis = o3d.visualization.VisualizerWithKeyCallback()
    if not vis.create_window(f'LIMO 3D 스캔 - {os.path.basename(path)}', a.width, a.height):
        sys.exit('[실패] Open3D 창을 만들지 못했습니다. 그래픽 드라이버/디스플레이를 확인하세요 '
                 '(원격 접속이면 DISPLAY 설정 필요).')
    opt = vis.get_render_option()
    opt.background_color = np.array([0.12, 0.13, 0.16])
    opt.mesh_show_back_face = True
    opt.point_size = 2.0
    vis.add_geometry(geom)
    set_default_view(vis, geom, gl_coords)

    state = {'geom': geom, 'mtime': os.path.getmtime(path)}

    def reload(_vis=None):
        try:
            g, inf = load_mesh(path)
        except Exception as exc:          # 파일을 쓰는 도중이면 다음 확인 때 다시 시도
            print(f'[뷰어] 다시 불러오기 실패: {exc}', flush=True)
            return False
        vis.remove_geometry(state['geom'], reset_bounding_box=False)
        vis.add_geometry(g, reset_bounding_box=False)
        state['geom'] = g
        print(f'[뷰어] 다시 불러옴: {inf}', flush=True)
        return True

    def toggle_wire(_vis):
        opt.mesh_show_wireframe = not opt.mesh_show_wireframe
        return True

    def toggle_light(_vis):
        opt.light_on = not opt.light_on
        return True

    def reset_view(_vis):
        set_default_view(vis, state['geom'], gl_coords)
        return True

    vis.register_key_callback(ord('W'), toggle_wire)
    vis.register_key_callback(ord('L'), toggle_light)
    vis.register_key_callback(ord('R'), reset_view)
    vis.register_key_callback(294, reload)          # F5 (GLFW_KEY_F5)
    vis.register_key_callback(256, lambda v: v.close())  # ESC

    last_check = 0.0
    while vis.poll_events():
        if a.watch and time.time() - last_check > 0.5:
            last_check = time.time()
            try:
                mt = os.path.getmtime(path)
            except OSError:
                mt = state['mtime']
            if mt != state['mtime']:
                state['mtime'] = mt
                time.sleep(0.2)                     # 쓰기가 끝날 시간
                reload()
        vis.update_renderer()
        time.sleep(0.01)
    vis.destroy_window()


if __name__ == '__main__':
    main()

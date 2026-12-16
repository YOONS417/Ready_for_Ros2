#!/usr/bin/env python3
"""
가스 탐지(8회) + 3D 스캔 완료(/scan_status -> done:<경로>)를 감지해
자동으로 LIMO bag 복사 -> reconstruct_from_bag.py(--gl --normals) -> OpenGL 뷰어 실행까지 연결하는 PC 브리지.

사용 예시:
  1) ROS 2 /scan_status 자동 감시 + LIMO에서 scp 복사 후 OpenGL 렌더링:
     python3 scan_to_opengl_bridge.py --remote wego@192.144.0.198

  2) 이미 복사해 둔 bag으로 재구성 + OpenGL 바로 테스트:
     python3 scan_to_opengl_bridge.py --bag ./scan_20261215_180000_small

  기본 뷰어는 Open3D 창(open3d_ply_viewer.py)입니다. 예전 PyOpenGL 뷰어는 --opengl 을 붙이면 됩니다.

  3) C++ OpenGL 뷰어 바이너리를 대신 띄우고 싶을 때:
     python3 scan_to_opengl_bridge.py --remote wego@192.144.0.198 --viewer-cmd ./opengl_ply_viewer
"""
import argparse
import os
import shlex
import shutil
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))


def run_cmd(cmd, label):
    print(f'\n[Bridge] {label}: {" ".join(cmd)}', flush=True)
    proc = subprocess.run(cmd)
    if proc.returncode != 0:
        raise RuntimeError(f'{label} 실패 (exit={proc.returncode})')


def parse_done_status(status_text: str):
    """/scan_status 문자열에서 done:<bag_path> 경로를 추출한다."""
    s = (status_text or '').strip()
    if s.startswith('done:'):
        path = s[len('done:'):].strip()
        return path if path else None
    return None


class ScanToOpenGLPipeline:
    def __init__(self, args):
        self.args = args
        self.reconstruct_script = os.path.abspath(args.reconstruct_script)
        self.viewer_cmd = args.viewer_cmd
        self.out_ply = os.path.abspath(args.out)
        self.work_dir = os.path.abspath(args.work_dir)
        os.makedirs(self.work_dir, exist_ok=True)
        self.viewer_proc = None
        self.processed = set()
        self.lock = threading.Lock()

        if not os.path.isfile(self.reconstruct_script):
            sys.exit(f'[실패] reconstruct_from_bag.py 를 찾을 수 없습니다: {self.reconstruct_script}')

    def fetch_bag(self, bag_path: str) -> str:
        """로컬에 이미 존재하면 그대로 쓰고, 없으면 --remote(LIMO)에서 scp로 가져온다."""
        if os.path.exists(bag_path) and not self.args.force_scp:
            return os.path.abspath(bag_path)
        if not self.args.remote:
            raise RuntimeError(f'로컬에 bag 이 없고 --remote 도 지정되지 않았습니다: {bag_path}')

        name = os.path.basename(bag_path.rstrip('/'))
        local_dst = os.path.join(self.work_dir, name)
        if os.path.exists(local_dst):
            shutil.rmtree(local_dst)
        run_cmd(['scp', '-r', f'{self.args.remote}:{bag_path}', local_dst], 'LIMO 축소 bag 복사 (scp)')
        return local_dst

    def reconstruct_ply(self, local_bag: str) -> str:
        """OpenGL 좌표계(--gl) + 법선(--normals) 바이너리 PLY 생성 (임시 파일 후 원자적 교체)."""
        tmp_ply = self.out_ply + '.tmp'
        cmd = [
            self.args.reconstruct_python,
            self.reconstruct_script,
            local_bag,
            '--out', tmp_ply,
            '--gl',
            '--voxel', str(self.args.voxel),
            '--depth-trunc', str(self.args.depth_trunc),
            '--max-triangles', str(self.args.max_triangles),
        ]
        if not self.args.no_normals:
            cmd.append('--normals')
        if self.args.cam_xyz:
            cmd += ['--cam-xyz'] + [str(v) for v in self.args.cam_xyz]
        if self.args.cam_pitch != 0.0:
            cmd += ['--cam-pitch', str(self.args.cam_pitch)]

        run_cmd(cmd, '3D 메시 재구성 (reconstruct_from_bag.py)')
        os.replace(tmp_ply, self.out_ply)
        print(f'[Bridge] OpenGL PLY 준비 완료: {self.out_ply}', flush=True)
        return self.out_ply

    def launch_or_notify_viewer(self):
        """OpenGL 뷰어가 꺼져 있으면 실행하고, 이미 --watch 모드로 떠 있으면 자동 리로드되도록 둔다."""
        if self.viewer_proc is not None and self.viewer_proc.poll() is None:
            print('[Bridge] 실행 중인 OpenGL 뷰어가 새 scene.ply 를 자동으로 리로드합니다.', flush=True)
            return

        if self.viewer_cmd:
            cmd = shlex.split(self.viewer_cmd) + [self.out_ply]
        else:
            script = self.args.viewer_script or os.path.join(
                HERE, 'opengl_ply_viewer.py' if self.args.opengl else 'open3d_ply_viewer.py')
            viewer_py = os.path.abspath(script)
            if not os.path.isfile(viewer_py):
                raise RuntimeError(f'뷰어 스크립트를 찾을 수 없습니다: {viewer_py}')
            cmd = [self.args.viewer_python, viewer_py, self.out_ply, '--watch']

        print(f'[Bridge] 3D 뷰어 실행: {" ".join(cmd)}', flush=True)
        self.viewer_proc = subprocess.Popen(cmd)

    def handle_bag(self, bag_path: str):
        with self.lock:
            if bag_path in self.processed:
                return
            self.processed.add(bag_path)

        try:
            local_bag = self.fetch_bag(bag_path)
            self.reconstruct_ply(local_bag)
            self.launch_or_notify_viewer()
        except Exception as exc:
            print(f'[Bridge 오류] {exc}', flush=True)
            with self.lock:
                self.processed.discard(bag_path)


def run_ros_listener(pipeline: ScanToOpenGLPipeline):
    try:
        import rclpy
        from rclpy.node import Node
        from std_msgs.msg import String
    except ImportError:
        sys.exit('[실패] ROS 2(rclpy)가 소싱되지 않았습니다: source /opt/ros/humble/setup.bash')

    class BridgeNode(Node):
        def __init__(self):
            super().__init__('scan_to_opengl_bridge')
            self.create_subscription(String, '/scan_status', self.on_status, 10)
            self.get_logger().info(
                f'>>> /scan_status 감시 시작 (remote={pipeline.args.remote or "local"}, out={pipeline.out_ply}) <<<'
            )

        def on_status(self, msg):
            self.get_logger().info(f'[/scan_status] {msg.data}')
            bag_path = parse_done_status(msg.data)
            if bag_path:
                self.get_logger().warning(f'>>> 3D 스캔 완료 감지! OpenGL 재구성 파이프라인 시작: {bag_path} <<<')
                threading.Thread(target=pipeline.handle_bag, args=(bag_path,), daemon=True).start()

    rclpy.init()
    node = BridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    ap = argparse.ArgumentParser(description='LIMO /scan_status 완료 -> bag 복사 -> PLY 재구성 -> OpenGL 뷰어 자동 연결')
    ap.add_argument('--remote', default='', help='LIMO SSH 대상 (예: wego@192.144.0.198). 비우면 로컬 경로 사용')
    ap.add_argument('--bag', default='', help='즉시 테스트할 bag 경로 (지정 시 ROS 2 감시 없이 바로 실행)')
    ap.add_argument('--out', default='scene.ply', help='출력 OpenGL PLY 파일 경로')
    ap.add_argument('--work-dir', default='./scanned_bags', help='scp로 가져온 bag 저장 폴더')
    ap.add_argument('--reconstruct-script', default=os.path.join(HERE, 'reconstruct_from_bag.py'))
    ap.add_argument('--viewer-script', default='', help='뷰어 스크립트 직접 지정 (기본: open3d_ply_viewer.py)')
    ap.add_argument('--opengl', action='store_true', help='Open3D 대신 PyOpenGL 뷰어(opengl_ply_viewer.py)로 열기')
    ap.add_argument('--viewer-cmd', default='', help='사용자 정의 OpenGL 실행 파일 명령 (예: ./opengl_ply_viewer)')
    ap.add_argument('--reconstruct-python', default=sys.executable, help='Open3D 0.19.0 이 설치된 Python 경로')
    ap.add_argument('--viewer-python', default=sys.executable, help='뷰어를 실행할 Python 경로 (기본 뷰어는 open3d 필요)')
    ap.add_argument('--voxel', type=float, default=0.01)
    ap.add_argument('--depth-trunc', type=float, default=1.5)
    ap.add_argument('--max-triangles', type=int, default=50000)
    ap.add_argument('--no-normals', action='store_true')
    ap.add_argument('--cam-xyz', type=float, nargs=3)
    ap.add_argument('--cam-pitch', type=float, default=0.0)
    ap.add_argument('--force-scp', action='store_true')
    args = ap.parse_args()

    pipeline = ScanToOpenGLPipeline(args)
    if args.bag:
        pipeline.handle_bag(args.bag)
        if pipeline.viewer_proc is not None:
            pipeline.viewer_proc.wait()
        return

    run_ros_listener(pipeline)


if __name__ == '__main__':
    main()

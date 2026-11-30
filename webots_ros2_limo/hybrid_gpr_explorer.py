import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, ReliabilityPolicy
from action_msgs.msg import GoalStatus
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import Buffer, TransformListener


class HybridGprNav2Explorer(Node):
    """Phase 1: 경량 직접 제어 매핑 / Phase 2: GPR 분산 최대 지점 + Nav2 주행."""

    def __init__(self):
        super().__init__('hybrid_gpr_explorer')

        scan_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)

        self.map_sub = self.create_subscription(OccupancyGrid, '/map', self.map_cb, 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_cb, scan_qos)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/gpr_markers', 10)
        self.nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')

        # map -> base_link TF 조회용 (실패 시 /odom 폴백)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_yaw = 0.0

        # 상태 관리
        self.phase = 'PHASE1_FRONTIER'
        self.patrol_cycle = 1
        self.target_point = None
        self.blacklist = []

        # Phase 1 경량 주행용 변수
        self.p1_target_time = 0.0
        self.p1_last_progress_time = 0.0
        self.p1_best_dist = float('inf')
        self.prev_ang_z = 0.0
        self.escape_until = 0.0
        self.escape_turn_dir = 1.0

        # Phase 2 Nav2 비동기 상태 관리 (IDLE / SENDING / ACTIVE / CANCELING)
        self.nav_state = 'IDLE'
        self.goal_handle = None
        self.nav_start_time = 0.0
        self.nav_last_progress_time = 0.0
        self.nav_best_dist = float('inf')

        # GPR 파라미터 (RBF 커널)
        self.gpr_points = []           # 방문(샘플링)된 (x, y) 좌표 목록
        self.gpr_length_scale = 1.2    # 센서 영향 반경에 대응하는 길이 척도 (m)
        self.gpr_sigma_f = 1.0         # 사전 신호 표준편차
        self.gpr_sigma_n = 0.15        # 관측 노이즈 표준편차
        self.gpr_var_threshold = 0.35  # 최대 분산이 이 값 미만이면 전 구역 스캔 완료

        self.marker_timer = self.create_timer(0.5, self.publish_markers)
        self.get_logger().info('[Hybrid GPR+Nav2] Phase 1: 경량 프론티어 매핑을 시작합니다.')

    def _now_sec(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _update_pose_from_tf(self):
        """Nav2와 좌표계를 일치시키기 위해 map -> base_link TF를 우선 사용."""
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
            self.robot_x = t.transform.translation.x
            self.robot_y = t.transform.translation.y
            q = t.transform.rotation
            siny = 2.0 * (q.w * q.z + q.x * q.y)
            cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            self.robot_yaw = math.atan2(siny, cosy)
            return True
        except Exception:
            return False

    def odom_cb(self, msg):
        if not self._update_pose_from_tf():
            self.robot_x = msg.pose.pose.position.x
            self.robot_y = msg.pose.pose.position.y
            q = msg.pose.pose.orientation
            siny = 2.0 * (q.w * q.z + q.x * q.y)
            cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            self.robot_yaw = math.atan2(siny, cosy)

        # Phase 1·2 모두 이동 중 0.6m 간격으로 GPR 관측 좌표 누적
        if not self.gpr_points or math.hypot(
            self.robot_x - self.gpr_points[-1][0],
            self.robot_y - self.gpr_points[-1][1]
        ) > 0.6:
            self.gpr_points.append((self.robot_x, self.robot_y))

    def is_blacklisted(self, x, y, radius=0.9):
        for bx, by in self.blacklist:
            if math.hypot(x - bx, y - by) < radius:
                return True
        return False

    # -------------------- GPR 예측 분산 계산 (Pure NumPy) --------------------
    def compute_gpr_variance(self, candidates_xy):
        """방문 좌표(self.gpr_points)를 바탕으로 후보 좌표들의 GPR 예측 분산을 계산."""
        prior_var = self.gpr_sigma_f ** 2
        if len(self.gpr_points) == 0:
            return np.full(len(candidates_xy), prior_var, dtype=np.float64)

        X = np.array(self.gpr_points, dtype=np.float64)          # (N, 2)
        X_star = np.array(candidates_xy, dtype=np.float64)       # (M, 2)

        l2 = 2.0 * (self.gpr_length_scale ** 2)

        # K(X, X) + sigma_n^2 * I
        sq_dist_xx = np.sum((X[:, None, :] - X[None, :, :]) ** 2, axis=-1)
        K = prior_var * np.exp(-sq_dist_xx / l2)
        K[np.diag_indices_from(K)] += (self.gpr_sigma_n ** 2) + 1e-4

        # K(X, X_star)
        sq_dist_xs = np.sum((X[:, None, :] - X_star[None, :, :]) ** 2, axis=-1)
        K_s = prior_var * np.exp(-sq_dist_xs / l2)

        # Cholesky 분해로 분산 계산: var = sigma_f^2 - ||L^-1 K_s||^2
        L = np.linalg.cholesky(K)
        V = np.linalg.solve(L, K_s)
        var = prior_var - np.sum(V ** 2, axis=0)
        return np.clip(var, 0.0, prior_var)

    # -------------------- Phase 1: 경량 직접 제어 주행 --------------------
    def scan_cb(self, msg):
        # Phase 2로 넘어가면 /cmd_vel 제어권을 Nav2에 완전 위임
        if self.phase != 'PHASE1_FRONTIER':
            return

        ranges = np.array(msg.ranges, dtype=np.float32)
        ranges = np.where(np.isfinite(ranges) & (ranges > msg.range_min), ranges, msg.range_max)
        n = len(ranges)
        if n == 0:
            return

        # 라이다 각도 배열 기준 전방/좌/우 최소 거리 계산
        angles = msg.angle_min + np.arange(n) * msg.angle_increment
        front_mask = np.abs(angles) < math.radians(30)
        left_mask = (angles >= math.radians(30)) & (angles <= math.radians(95))
        right_mask = (angles <= -math.radians(30)) & (angles >= -math.radians(95))

        front_dist = float(np.min(ranges[front_mask])) if np.any(front_mask) else 10.0
        left_dist = float(np.min(ranges[left_mask])) if np.any(left_mask) else 10.0
        right_dist = float(np.min(ranges[right_mask])) if np.any(right_mask) else 10.0

        now = self._now_sec()
        cmd = Twist()

        # 최소한의 충돌 방지 및 후진 탈출 (지도 왜곡 방지용)
        if now < self.escape_until:
            cmd.linear.x = -0.10
            cmd.angular.z = 0.65 * self.escape_turn_dir
            self.cmd_pub.publish(cmd)
            return

        if front_dist < 0.38:
            self.escape_turn_dir = 1.0 if left_dist >= right_dist else -1.0
            self.escape_until = now + 0.8
            cmd.linear.x = -0.10
            cmd.angular.z = 0.65 * self.escape_turn_dir
            self.cmd_pub.publish(cmd)
            return

        # 목표 방향 추종 + 측면 반발력
        desired_ang = 0.0
        if self.target_point is not None:
            dx = self.target_point[0] - self.robot_x
            dy = self.target_point[1] - self.robot_y
            angle_to_goal = math.atan2(dy, dx)
            err = math.atan2(math.sin(angle_to_goal - self.robot_yaw),
                             math.cos(angle_to_goal - self.robot_yaw))
            desired_ang = max(-0.8, min(0.8, 1.2 * err))

        # 좌우 벽이 가까우면 살짝 밀어내기
        if left_dist < 0.35:
            desired_ang -= 0.45
        if right_dist < 0.35:
            desired_ang += 0.45

        smooth_ang = 0.6 * self.prev_ang_z + 0.4 * desired_ang
        self.prev_ang_z = smooth_ang

        cmd.linear.x = 0.20 if abs(smooth_ang) < 0.45 else 0.10
        cmd.angular.z = float(max(-0.85, min(0.85, smooth_ang)))
        self.cmd_pub.publish(cmd)

    # -------------------- Phase 2: Nav2 액션 제어 --------------------
    def send_nav2_goal(self, x, y, var_score):
        if self.nav_state != 'IDLE':
            return
        if not self.nav_client.wait_for_server(timeout_sec=0.5):
            self.get_logger().warn('Nav2 액션 서버(/navigate_to_pose)를 기다리는 중...')
            return

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        #goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.header.stamp.sec = 0   # 최신 TF 기준으로 변환하도록 설정
        goal_msg.pose.header.stamp.nanosec = 0
        goal_msg.pose.pose.position.x = float(x)
        goal_msg.pose.pose.position.y = float(y)
        goal_msg.pose.pose.orientation.w = 1.0

        now = self._now_sec()
        self.target_point = (x, y)
        self.nav_state = 'SENDING'
        self.nav_start_time = now
        self.nav_last_progress_time = now
        self.nav_best_dist = math.hypot(x - self.robot_x, y - self.robot_y)

        self.get_logger().info(
            f'[Phase 2 Nav2+GPR] 목표 전송: ({x:.2f}, {y:.2f}) | 거리: {self.nav_best_dist:.2f}m | 분산: {var_score:.2f}'
        )
        fut = self.nav_client.send_goal_async(goal_msg)
        fut.add_done_callback(lambda f: self._goal_response_cb(f, (x, y)))

    def _goal_response_cb(self, future, target_sent):
        handle = future.result()
        if not handle or not handle.accepted:
            self.get_logger().warn(f'Nav2 목표 거절됨({target_sent[0]:.2f}, {target_sent[1]:.2f}) -> 블랙리스트')
            self.blacklist.append(target_sent)
            self.target_point = None
            self.goal_handle = None
            self.nav_state = 'IDLE'
            return

        self.goal_handle = handle
        self.nav_state = 'ACTIVE'
        res_fut = handle.get_result_async()
        res_fut.add_done_callback(lambda f: self._goal_result_cb(f, target_sent, handle))

    def _goal_result_cb(self, future, target_sent, handle_sent):
        if self.goal_handle is None or handle_sent is not self.goal_handle:
            return
        status = future.result().status
        self.goal_handle = None
        self.target_point = None
        self.nav_state = 'IDLE'

        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('[Phase 2 Nav2] 목표 도달 완료!')
        elif status != GoalStatus.STATUS_CANCELED:
            self.get_logger().info(f'[Phase 2 Nav2] 주행 실패(status={status}) -> 블랙리스트 등록')
            self.blacklist.append(target_sent)

    def cancel_nav2_goal(self):
        """비동기 취소 완료를 기다린 뒤에만 IDLE로 복귀 (status=6 연쇄 방지)."""
        if self.goal_handle is not None and self.nav_state == 'ACTIVE':
            self.nav_state = 'CANCELING'
            handle_to_cancel = self.goal_handle
            cancel_fut = handle_to_cancel.cancel_goal_async()
            cancel_fut.add_done_callback(lambda f: self._cancel_done_cb(handle_to_cancel))
        else:
            self.goal_handle = None
            self.target_point = None
            self.nav_state = 'IDLE'

    def _cancel_done_cb(self, handle_canceled):
        if self.goal_handle is not None and handle_canceled is self.goal_handle:
            self.goal_handle = None
            self.target_point = None
            self.nav_state = 'IDLE'

    # -------------------- 지도 기반 목표 선정 (Phase 1 & 2) --------------------
    def map_cb(self, msg):
        self._update_pose_from_tf()
        now = self._now_sec()

        w, h = msg.info.width, msg.info.height
        res = msg.info.resolution
        ox, oy = msg.info.origin.position.x, msg.info.origin.position.y
        grid = np.array(msg.data, dtype=np.int8).reshape((h, w))

        free_mask = (grid >= 0) & (grid < 50)
        unknown_mask = (grid == -1)
        obstacle_mask = (grid >= 50)

        # 벽에서 6칸(30cm) 이상 떨어진 안전 공간
        obs_near = obstacle_mask.copy()
        for _ in range(6):
            obs_near |= (
                np.roll(obs_near, 1, axis=0) | np.roll(obs_near, -1, axis=0) |
                np.roll(obs_near, 1, axis=1) | np.roll(obs_near, -1, axis=1)
            )
        safe_free = free_mask & (~obs_near)

        # 로봇 위치와 연결된 도달 가능 영역만 추출 (BFS Flood-Fill)
        rx_idx = int((self.robot_x - ox) / res)
        ry_idx = int((self.robot_y - oy) / res)
        reachable = np.zeros_like(safe_free, dtype=bool)
        if 0 <= rx_idx < w and 0 <= ry_idx < h:
            stack = []
            for dy in range(-3, 4):
                for dx in range(-3, 4):
                    ny, nx = ry_idx + dy, rx_idx + dx
                    if 0 <= ny < h and 0 <= nx < w and safe_free[ny, nx]:
                        reachable[ny, nx] = True
                        stack.append((ny, nx))
            while stack:
                cy, cx = stack.pop()
                for ny, nx in ((cy - 1, cx), (cy + 1, cx), (cy, cx - 1), (cy, cx + 1)):
                    if 0 <= ny < h and 0 <= nx < w and safe_free[ny, nx] and not reachable[ny, nx]:
                        reachable[ny, nx] = True
                        stack.append((ny, nx))
        else:
            reachable = safe_free

        # ===================== [PHASE 1: 프론티어 매핑] =====================
        if self.phase == 'PHASE1_FRONTIER':
            if self.target_point is not None:
                dist = math.hypot(self.target_point[0] - self.robot_x, self.target_point[1] - self.robot_y)
                if dist < 0.65:
                    self.target_point = None
                    self.p1_best_dist = float('inf')
                else:
                    if dist < self.p1_best_dist - 0.25:
                        self.p1_best_dist = dist
                        self.p1_last_progress_time = now
                    if (now - self.p1_last_progress_time > 6.0) or (now - self.p1_target_time > 20.0):
                        self.blacklist.append(self.target_point)
                        self.target_point = None
                        self.p1_best_dist = float('inf')
                    else:
                        return

            up = np.roll(unknown_mask, -1, axis=0)
            down = np.roll(unknown_mask, 1, axis=0)
            left = np.roll(unknown_mask, -1, axis=1)
            right = np.roll(unknown_mask, 1, axis=1)
            frontier_mask = reachable & (up | down | left | right)
            fy, fx = np.where(frontier_mask)

            best_target = None
            best_score = -999.0
            if len(fx) > 5:
                wx = ox + (fx + 0.5) * res
                wy = oy + (fy + 0.5) * res
                dists = np.hypot(wx - self.robot_x, wy - self.robot_y)
                for i in range(0, len(wx), 5):
                    d = float(dists[i])
                    if d < 0.9 or d > 10.0 or self.is_blacklisted(wx[i], wy[i]):
                        continue
                    ang = math.atan2(wy[i] - self.robot_y, wx[i] - self.robot_x)
                    diff = abs(math.atan2(math.sin(ang - self.robot_yaw), math.cos(ang - self.robot_yaw)))
                    score = -abs(d - 2.5) - 1.0 * diff
                    if score > best_score:
                        best_score = score
                        best_target = (float(wx[i]), float(wy[i]))

            if best_target is not None:
                self.target_point = best_target
                self.p1_target_time = now
                self.p1_last_progress_time = now
                self.p1_best_dist = math.hypot(best_target[0] - self.robot_x, best_target[1] - self.robot_y)
                self.get_logger().info(f'[Phase 1 매핑] 프론티어 목표: ({best_target[0]:.2f}, {best_target[1]:.2f})')
                return

            # 프론티어가 모두 사라졌고 최소한의 지도가 그려졌다면 Phase 2(Nav2+GPR)로 전환!
            if np.sum(reachable) > 50:
                self.cmd_pub.publish(Twist())  # 직접 제어 즉시 정지
                self.phase = 'PHASE2_GPR_NAV2'
                self.target_point = None
                self.blacklist.clear()
                self.get_logger().info(
                    '==========================================================\n'
                    '[Phase 2 전환] 1차 매핑 완료! 제어권을 Nav2로 인계하고 GPR 순찰을 시작합니다.\n'
                    '=========================================================='
                )
            return

        # ===================== [PHASE 2: GPR 분산 + Nav2 순찰] =====================
        if self.nav_state == 'ACTIVE' and self.target_point is not None:
            dist = math.hypot(self.target_point[0] - self.robot_x, self.target_point[1] - self.robot_y)
            if dist < 0.65:
                self.get_logger().info(f'[Phase 2] 목표 근접 완료({dist:.2f}m) -> 다음 GPR 목표 탐색')
                self.cancel_nav2_goal()
                return

            if dist < self.nav_best_dist - 0.25:
                self.nav_best_dist = dist
                self.nav_last_progress_time = now

            if (now - self.nav_last_progress_time > 10.0) or (now - self.nav_start_time > 35.0):
                self.get_logger().info('[Phase 2] 진척 없음/시간 초과 -> Nav2 목표 취소 및 블랙리스트')
                self.blacklist.append(self.target_point)
                self.cancel_nav2_goal()
            return

        # SENDING 또는 CANCELING 중이면 대기
        if self.nav_state != 'IDLE':
            return

        sy, sx = np.where(reachable)
        if len(sx) == 0:
            return

        # 후보 좌표 추출 (12픽셀 = 0.6m 간격 서브샘플링)
        candidates = []
        for i in range(0, len(sx), 12):
            px = ox + (sx[i] + 0.5) * res
            py = oy + (sy[i] + 0.5) * res
            if math.hypot(px - self.robot_x, py - self.robot_y) < 0.8:
                continue
            if self.is_blacklisted(px, py):
                continue
            candidates.append((px, py))

        if len(candidates) > 0 and len(self.blacklist) < 6:
            variances = self.compute_gpr_variance(candidates)
            max_var = float(np.max(variances))

            if max_var >= self.gpr_var_threshold:
                # 불확실성(분산)이 가장 큰 곳을 우선하되, 비슷한 분산이면 가까운 곳 선호
                dists = np.array([math.hypot(c[0] - self.robot_x, c[1] - self.robot_y) for c in candidates])
                scores = variances - 0.03 * dists
                best_idx = int(np.argmax(scores))
                bx, by = candidates[best_idx]
                self.send_nav2_goal(bx, by, float(variances[best_idx]))
                return

        # 전 구역의 GPR 분산이 임계값 이하로 떨어지면 순찰 1회차 완료 -> 리셋 후 재순찰
        self.patrol_cycle += 1
        self.clear_all_markers()
        self.gpr_points = [(self.robot_x, self.robot_y)]
        self.blacklist.clear()
        self.get_logger().info(
            f'[Phase 2 전 구역 스캔 완료] GPR 불확실성 해소! 기록을 초기화하고 {self.patrol_cycle}회차 순찰을 시작합니다.'
        )

    # -------------------- RViz2 시각화 --------------------
    def publish_markers(self):
        ma = MarkerArray()
        now = self.get_clock().now().to_msg()

        for i, (vx, vy) in enumerate(self.gpr_points):
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = now
            m.ns = 'gpr_samples'
            m.id = i
            m.type = Marker.CYLINDER
            m.action = Marker.ADD
            m.pose.position.x = float(vx)
            m.pose.position.y = float(vy)
            m.pose.position.z = 0.01
            m.pose.orientation.w = 1.0
            m.scale.x = self.gpr_length_scale * 2.0
            m.scale.y = self.gpr_length_scale * 2.0
            m.scale.z = 0.02
            m.color.r = 0.1
            m.color.g = 0.75 if self.phase == 'PHASE2_GPR_NAV2' else 0.9
            m.color.b = 0.9 if self.phase == 'PHASE2_GPR_NAV2' else 0.3
            m.color.a = 0.15
            ma.markers.append(m)

        if self.target_point is not None:
            tm = Marker()
            tm.header.frame_id = 'map'
            tm.header.stamp = now
            tm.ns = 'current_target'
            tm.id = 9999
            tm.type = Marker.SPHERE
            tm.action = Marker.ADD
            tm.pose.position.x = float(self.target_point[0])
            tm.pose.position.y = float(self.target_point[1])
            tm.pose.position.z = 0.15
            tm.pose.orientation.w = 1.0
            tm.scale.x = 0.35
            tm.scale.y = 0.35
            tm.scale.z = 0.35
            tm.color.r = 1.0
            tm.color.g = 0.85
            tm.color.b = 0.0
            tm.color.a = 0.95
            ma.markers.append(tm)

        self.marker_pub.publish(ma)

    def clear_all_markers(self):
        ma = MarkerArray()
        m = Marker()
        m.header.frame_id = 'map'
        m.action = Marker.DELETEALL
        ma.markers.append(m)
        self.marker_pub.publish(ma)


def main(args=None):
    rclpy.init(args=args)
    node = HybridGprNav2Explorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.cancel_nav2_goal()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
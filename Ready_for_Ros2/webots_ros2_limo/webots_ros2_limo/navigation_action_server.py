#!/usr/bin/env python3
"""Phase 1(프론티어 매핑) + Phase 2(Cost-aware GPR 순찰) 전용 Action/Service Server.

- Action Server : /explore_patrol  (limo_gas_interfaces/action/ExplorePatrol)
- Service Server: /nav/reset_patrol    (std_srvs/srv/Trigger)
                  /nav/clear_blacklist (std_srvs/srv/Trigger)
- Topics (Sub)  : /scan, /map, /odom, /tf
- Topics (Pub)  : /cmd_vel (파라미터 cmd_vel_topic), /plan, /gpr_markers
"""
from collections import deque
import heapq
import math
import threading
import time

import numpy as np
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time

from geometry_msgs.msg import Point, PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import ColorRGBA
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from limo_gas_interfaces.action import ExplorePatrol

try:
    import tf2_ros
except ImportError:
    tf2_ros = None


class NavigationActionServer(Node):
    """A* + 20Hz Pure Pursuit + Cost-aware GPR 순찰을 수행하는 ROS 2 Action/Service 서버."""

    def __init__(self):
        super().__init__('navigation_action_server')
        self.cb_group = ReentrantCallbackGroup()
        self.state_lock = threading.RLock()

        # 파라미터 선언
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('robot_base_frame', 'base_link')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('scan_min_valid_range', 0.22)
        self.declare_parameter('map_free_max_value', 45)
        self.declare_parameter('phase1_max_speed', 0.30)
        self.declare_parameter('phase2_max_speed', 0.24)
        self.declare_parameter('explore_min_speed', 0.11)
        self.declare_parameter('explore_max_angular', 0.90)
        self.declare_parameter('lookahead_dist', 0.42)
        self.declare_parameter('goal_arrival_tol', 0.55)

        # 벽면 마진 · 회피 · 가상 장애물 · 순찰 대기 튜닝 파라미터
        self.declare_parameter('inflate_cells', 5)            # 5cm 격자 기준 25cm 안전 마진
        self.declare_parameter('penalty_cells', 8)            # 5cm 격자 기준 40cm 벽면 소프트 페널티
        self.declare_parameter('front_avoid_dist', 0.30)      # 전방 긴급 회피 거리 (m)
        self.declare_parameter('side_avoid_dist', 0.28)       # 측면 긴급 회피 거리 (> scan_min_valid_range)
        self.declare_parameter('side_avoid_front_gate', 0.45) # 정면이 이 값 이상 열리면 측면 긴급회피 생략
        self.declare_parameter('virtual_obs_radius', 0.22)    # 막힌 길목 임시 가상 장애물 반경 (m)
        self.declare_parameter('virtual_obs_expire_sec', 20.0)
        self.declare_parameter('max_target_avoid_hits', 3)    # 동일 목표 연속 회피 허용 횟수
        self.declare_parameter('patrol_dwell_sec', 0.0)       # Phase 2 목표 도달 후 센서 대기 시간 (초)

        self.map_frame = str(self.get_parameter('map_frame').value).lstrip('/')
        self.robot_base_frame = str(self.get_parameter('robot_base_frame').value).lstrip('/')
        self.cmd_vel_topic = str(self.get_parameter('cmd_vel_topic').value)
        self.scan_min_valid_range = float(self.get_parameter('scan_min_valid_range').value)
        self.map_free_max_value = int(self.get_parameter('map_free_max_value').value)

        self.phase1_max_speed = float(self.get_parameter('phase1_max_speed').value)
        self.phase2_max_speed = float(self.get_parameter('phase2_max_speed').value)
        self.explore_min_speed = float(self.get_parameter('explore_min_speed').value)
        self.explore_max_angular = float(self.get_parameter('explore_max_angular').value)
        self.lookahead_dist = float(self.get_parameter('lookahead_dist').value)
        self.goal_arrival_tol = float(self.get_parameter('goal_arrival_tol').value)

        self.inflate_cells = max(1, int(self.get_parameter('inflate_cells').value))
        self.penalty_cells = max(self.inflate_cells + 1, int(self.get_parameter('penalty_cells').value))
        self.front_avoid_dist = float(self.get_parameter('front_avoid_dist').value)
        self.side_avoid_dist = max(
            self.scan_min_valid_range + 0.04,
            float(self.get_parameter('side_avoid_dist').value),
        )
        self.side_avoid_front_gate = float(self.get_parameter('side_avoid_front_gate').value)
        self.virtual_obs_radius = float(self.get_parameter('virtual_obs_radius').value)
        self.virtual_obs_expire_sec = float(self.get_parameter('virtual_obs_expire_sec').value)
        self.max_target_avoid_hits = max(1, int(self.get_parameter('max_target_avoid_hits').value))
        self.patrol_dwell_sec = max(0.0, float(self.get_parameter('patrol_dwell_sec').value))

        # A* / 블랙리스트 / 가상 장애물 / 커버리지 GPR 내부 파라미터
        self.map_plan_cooldown = 0.8
        self.last_map_plan_time = 0.0

        self.blacklist = []          # [(x, y, created_mono_time), ...]
        self.virtual_obstacles = []  # [(x, y, created_mono_time), ...]
        self.blacklist_radius = 0.40
        self.blacklist_expire_sec = 45.0
        self.astar_fail_count = 0
        self.target_avoid_count = 0
        self.best_target_dist = float('inf')
        self.last_progress_time = 0.0
        self.progress_timeout_sec = 8.0
        self.absolute_target_timeout_sec = 35.0

        self.gpr_points = []
        self.gpr_min_point_sep = 0.55
        self.gpr_l = 1.10
        self.gpr_sigma_f = 1.0
        self.gpr_sigma_n = 0.15
        self.gpr_var_threshold = 0.35
        self.gpr_eval_spacing = 0.60
        self.gpr_viz_cache = None

        # 주행 상태
        self.nav_active = False
        self.requested_mode = 'auto'  # 'auto' | 'frontier' | 'patrol'
        self.frontier_completed_event = False
        self.phase = 'EXPLORE_FRONTIER'
        self.patrol_cycle = 1
        self.no_frontier_count = 0
        self.dwell_until = 0.0

        self.current_path = []
        self.target_point = None
        self.target_lock_time = 0.0

        self.latest_map_msg = None
        self.latest_scan_msg = None
        self.scan_front = 10.0
        self.scan_left = 10.0
        self.scan_right = 10.0
        self.scan_rear = 10.0

        self.prev_angular_z = 0.0
        self.recovery_steps = 0
        self.recovery_turn_steps = 0
        self.turn_dir = 1.0
        self.last_avoid_time = -10.0
        self.avoid_dir_lock_sec = 3.0  # 3초 내 재회피 시 회전 방향 유지(곡선 벽 핑퐁 방지)
        self.stuck_check_time = None
        self.stuck_check_x = 0.0
        self.stuck_check_y = 0.0
        self.stuck_check_yaw = 0.0
        self.last_avoid_log_time = 0.0

        # TF2
        self.tf_buffer = tf2_ros.Buffer() if tf2_ros is not None else None
        self.tf_listener = (
            tf2_ros.TransformListener(self.tf_buffer, self)
            if self.tf_buffer is not None else None
        )
        self.map_to_odom_tf = None
        self.tf_ready_logged = False
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_yaw = 0.0
        self.odom_received = False
        self.viz_active = False

        # 구독 / 발행
        scan_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, scan_qos, callback_group=self.cb_group)
        self.create_subscription(OccupancyGrid, '/map', self.map_cb, 10, callback_group=self.cb_group)
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10, callback_group=self.cb_group)

        self.cmd_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.plan_pub = self.create_publisher(Path, '/plan', 10)
        self.gpr_marker_pub = self.create_publisher(MarkerArray, '/gpr_markers', 10)

        # Action Server & Service Servers
        self._action_server = ActionServer(
            self,
            ExplorePatrol,
            '/explore_patrol',
            execute_callback=self.execute_explore_cb,
            goal_callback=self.goal_cb,
            cancel_callback=self.cancel_cb,
            callback_group=self.cb_group,
        )
        self.reset_srv = self.create_service(
            Trigger, '/nav/reset_patrol', self.on_reset_patrol, callback_group=self.cb_group
        )
        self.clear_bl_srv = self.create_service(
            Trigger, '/nav/clear_blacklist', self.on_clear_blacklist, callback_group=self.cb_group
        )

        # 20Hz Pure Pursuit 제어 타이머 & 2Hz 마커 타이머
        self.create_timer(0.05, self.control_loop, callback_group=self.cb_group)
        self.create_timer(0.5, self.publish_markers, callback_group=self.cb_group)

        self.get_logger().info(
            f'[NavigationActionServer 시작] Action=/explore_patrol, cmd_vel={self.cmd_vel_topic}, '
            f'inflate={self.inflate_cells}, side_avoid={self.side_avoid_dist:.2f}m '
            f'(front_gate={self.side_avoid_front_gate:.2f}m)'
        )

    # ------------------------------------------------------------------
    # Action / Service 콜백
    # ------------------------------------------------------------------
    def goal_cb(self, goal_request):
        with self.state_lock:
            if self.nav_active:
                self.get_logger().warning('이미 /explore_patrol Goal이 실행 중이어서 새 요청을 거절합니다.')
                return GoalResponse.REJECT
        mode = (goal_request.mode or 'auto').strip().lower()
        if mode not in ('auto', 'frontier', 'patrol'):
            self.get_logger().warning(f'알 수 없는 주행 모드 거절: {mode}')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def cancel_cb(self, _goal_handle):
        self.get_logger().info('/explore_patrol 취소(선점) 요청 수신 -> 즉시 주행 정지')
        # execute_explore_cb의 0.2초 폴링을 기다리지 않고 즉시 제어권 해제 및 정지 명령 발행
        self._stop_motion()
        return CancelResponse.ACCEPT

    def execute_explore_cb(self, goal_handle):
        mode = (goal_handle.request.mode or 'auto').strip().lower()
        with self.state_lock:
            self.requested_mode = mode
            self.frontier_completed_event = False
            if mode == 'patrol':
                self.phase = 'PATROL_GPR'
            elif mode == 'frontier':
                self.phase = 'EXPLORE_FRONTIER'
            self.target_point = None
            self.current_path = []
            self.last_map_plan_time = 0.0
            self.stuck_check_time = None
            self.recovery_steps = 0
            self.recovery_turn_steps = 0
            self.target_avoid_count = 0
            self.astar_fail_count = 0
            self.dwell_until = 0.0
            self.nav_active = True

        self.get_logger().info(f'>>> /explore_patrol 실행 시작 (mode={mode}, phase={self.phase}) <<<')

        feedback = ExplorePatrol.Feedback()
        result = ExplorePatrol.Result()

        try:
            while rclpy.ok():
                if goal_handle.is_cancel_requested:
                    self._stop_motion()
                    goal_handle.canceled()
                    result.success = False
                    result.final_phase = self.phase
                    result.patrol_cycle = int(self.patrol_cycle)
                    result.message = 'preempted_or_canceled'
                    return result

                with self.state_lock:
                    done_frontier = (mode == 'frontier' and self.frontier_completed_event)
                    feedback.current_phase = self.phase
                    feedback.patrol_cycle = int(self.patrol_cycle)
                    feedback.target_x = float(self.target_point[0]) if self.target_point else float('nan')
                    feedback.target_y = float(self.target_point[1]) if self.target_point else float('nan')
                    feedback.path_waypoints = int(len(self.current_path))

                goal_handle.publish_feedback(feedback)

                if done_frontier:
                    self._stop_motion()
                    goal_handle.succeed()
                    result.success = True
                    result.final_phase = self.phase
                    result.patrol_cycle = int(self.patrol_cycle)
                    result.message = 'frontier_mapping_completed'
                    return result

                time.sleep(0.2)
        finally:
            self._stop_motion()

        result.success = False
        result.final_phase = self.phase
        result.patrol_cycle = int(self.patrol_cycle)
        result.message = 'node_shutdown'
        return result

    def _stop_motion(self):
        with self.state_lock:
            self.nav_active = False
            self.current_path = []
            self.recovery_steps = 0
            self.recovery_turn_steps = 0
            self.prev_angular_z = 0.0
            self.stuck_check_time = None
            self.dwell_until = 0.0
        self.cmd_pub.publish(Twist())
        self._publish_plan_msg([])

    def on_reset_patrol(self, _req, res):
        with self.state_lock:
            self.phase = 'EXPLORE_FRONTIER'
            self.patrol_cycle = 1
            self.no_frontier_count = 0
            self.frontier_completed_event = False
            self.gpr_points.clear()
            self.blacklist.clear()
            self.virtual_obstacles.clear()
            self.target_point = None
            self.current_path = []
            self.last_map_plan_time = 0.0
            self.best_target_dist = float('inf')
            self.target_avoid_count = 0
            self.astar_fail_count = 0
            self.dwell_until = 0.0
        res.success = True
        res.message = '탐색/순찰 상태(Phase, GPR 방문이력, 블랙리스트, 가상 장애물)를 초기화했습니다.'
        self.get_logger().info(res.message)
        return res

    def on_clear_blacklist(self, _req, res):
        with self.state_lock:
            n_bl = len(self.blacklist)
            n_vo = len(self.virtual_obstacles)
            self.blacklist.clear()
            self.virtual_obstacles.clear()
            self.target_avoid_count = 0
        res.success = True
        res.message = f'블랙리스트 {n_bl}건 및 가상 장애물 {n_vo}건을 삭제했습니다.'
        return res

    # ------------------------------------------------------------------
    # 좌표 변환 · 라이다 필터 · 다중 섹터 개방도 · 후방 안전 확인 · BFS / A* / GPR
    # ------------------------------------------------------------------
    @staticmethod
    def _quat_to_yaw(q):
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    @staticmethod
    def _normalize_angle(rad):
        return math.atan2(math.sin(rad), math.cos(rad))

    def _transform_odom_to_map(self, ox, oy, oyaw, odom_frame, child_frame):
        src_frame = (odom_frame or 'odom').lstrip('/')
        if src_frame == self.map_frame or self.tf_buffer is None:
            return ox, oy, oyaw

        try:
            tf_msg = self.tf_buffer.lookup_transform(self.map_frame, src_frame, Time())
            tx = tf_msg.transform.translation.x
            ty = tf_msg.transform.translation.y
            tyaw = self._quat_to_yaw(tf_msg.transform.rotation)
            self.map_to_odom_tf = (tx, ty, tyaw)
            if not self.tf_ready_logged:
                self.tf_ready_logged = True
                self.get_logger().info(f'TF 좌표계 보정 활성화: {self.map_frame} -> {src_frame}')
        except Exception:
            pass

        if self.map_to_odom_tf is not None:
            tx, ty, tyaw = self.map_to_odom_tf
            cos_t, sin_t = math.cos(tyaw), math.sin(tyaw)
            mx = tx + cos_t * ox - sin_t * oy
            my = ty + sin_t * ox + cos_t * oy
            myaw = self._normalize_angle(oyaw + tyaw)
            return mx, my, myaw

        for candidate in (child_frame, self.robot_base_frame, 'base_link', 'base_footprint'):
            base_frame = (candidate or '').lstrip('/')
            if not base_frame:
                continue
            try:
                tf_msg = self.tf_buffer.lookup_transform(self.map_frame, base_frame, Time())
                mx = tf_msg.transform.translation.x
                my = tf_msg.transform.translation.y
                myaw = self._quat_to_yaw(tf_msg.transform.rotation)
                if not self.tf_ready_logged:
                    self.tf_ready_logged = True
                    self.get_logger().info(f'TF 좌표계 보정 활성화: {self.map_frame} -> {base_frame}')
                return mx, my, myaw
            except Exception:
                continue

        return ox, oy, oyaw

    @staticmethod
    def _dilate_mask(mask, steps):
        out = mask.copy()
        for _ in range(steps):
            nxt = out.copy()
            nxt[1:, :] |= out[:-1, :]
            nxt[:-1, :] |= out[1:, :]
            nxt[:, 1:] |= out[:, :-1]
            nxt[:, :-1] |= out[:, 1:]
            out = nxt
        return out

    def _get_sector_subset(self, msg, center_deg, half_width_deg):
        n = len(msg.ranges)
        if n == 0 or msg.angle_increment <= 0.0:
            return []
        c_rad = math.radians(center_deg)
        hw_rad = math.radians(half_width_deg)
        if msg.angle_min >= 0.0 and c_rad < 0.0:
            c_rad += 2.0 * math.pi
        idx_start = int(round((c_rad - hw_rad - msg.angle_min) / msg.angle_increment))
        idx_end = int(round((c_rad + hw_rad - msg.angle_min) / msg.angle_increment)) + 1
        if (msg.angle_min <= -math.pi + 0.05 or msg.angle_min >= 0.0) and (idx_start < 0 or idx_end > n):
            return [msg.ranges[i % n] for i in range(idx_start, idx_end)]
        return list(msg.ranges[max(0, idx_start):min(n, idx_end)])

    def _get_filtered_min(self, arr):
        valid = [
            r for r in arr
            if not math.isnan(r) and not math.isinf(r) and r > self.scan_min_valid_range
        ]
        if not valid:
            return 10.0
        valid.sort()
        if len(valid) >= 4:
            return float(sum(valid[1:4]) / 3.0)
        return float(valid[min(1, len(valid) - 1)])

    def _get_sector_dist(self, msg, center_deg, half_width_deg):
        return self._get_filtered_min(self._get_sector_subset(msg, center_deg, half_width_deg))

    def _get_sector_openness(self, msg, center_deg, half_width_deg, cap_range=3.0):
        """섹터 내 유효 빔의 평균 거리(상한 cap_range)를 계산해 개방도를 평가한다."""
        subset = self._get_sector_subset(msg, center_deg, half_width_deg)
        valid = [
            min(float(r), cap_range) for r in subset
            if not math.isnan(r) and not math.isinf(r) and r > self.scan_min_valid_range
        ]
        if not valid:
            return 0.0
        return float(sum(valid) / len(valid))

    def _choose_open_turn_dir(self):
        """YDLIDAR 화각(±110°) 다중 섹터 평균 개방도를 비교해 구석 출구 방향을 결정한다."""
        msg = self.latest_scan_msg
        if msg is None or not msg.ranges:
            return 1.0 if self.scan_left >= self.scan_right else -1.0
        left_scores = [self._get_sector_openness(msg, deg, 14.0) for deg in (35.0, 62.0, 90.0)]
        right_scores = [self._get_sector_openness(msg, deg, 14.0) for deg in (-35.0, -62.0, -90.0)]
        left_open = max(left_scores) + 0.5 * (sum(left_scores) / len(left_scores))
        right_open = max(right_scores) + 0.5 * (sum(right_scores) / len(right_scores))
        if abs(left_open - right_open) < 0.05:
            return 1.0 if self.scan_left >= self.scan_right else -1.0
        return 1.0 if left_open >= right_open else -1.0

    def _is_rear_clear(self, required_dist=0.28):
        """라이다 후방 거리와 /map 점유 격자를 함께 확인해 안전한 후진 여부를 판단한다."""
        if self.scan_rear < required_dist:
            return False
        msg = self.latest_map_msg
        if msg is None or msg.info.resolution <= 0.0:
            return True
        res, w, h = msg.info.resolution, msg.info.width, msg.info.height
        ox, oy = msg.info.origin.position.x, msg.info.origin.position.y
        grid = np.asarray(msg.data, dtype=np.int8).reshape((h, w))
        rear_yaw = self._normalize_angle(self.robot_yaw + math.pi)
        margin = max(1, int(math.ceil(0.12 / res)))
        for d in (0.18, required_dist):
            rx = self.robot_x + d * math.cos(rear_yaw)
            ry = self.robot_y + d * math.sin(rear_yaw)
            gx, gy = int((rx - ox) / res), int((ry - oy) / res)
            if not (0 <= gx < w and 0 <= gy < h):
                return False
            patch = grid[max(0, gy - margin):min(h, gy + margin + 1), max(0, gx - margin):min(w, gx + margin + 1)]
            if np.any(patch >= 65):
                return False
        return True

    def _compute_reachable_mask(self, start_cell, safe_free, free_mask, obstacle_mask, res):
        """벽을 건너뛰지 않도록 국소 자유공간으로 시드를 찾은 뒤 BFS 도달 영역과 거리를 계산한다."""
        h, w = safe_free.shape
        sx, sy = start_cell
        reachable = np.zeros((h, w), dtype=bool)
        dist_grid = np.full((h, w), np.inf, dtype=np.float32)
        queue = deque()

        if 0 <= sy < h and 0 <= sx < w and safe_free[sy, sx]:
            reachable[sy, sx] = True
            dist_grid[sy, sx] = 0.0
            queue.append((sy, sx))
        elif 0 <= sy < h and 0 <= sx < w:
            max_escape = self.inflate_cells + 3
            visited_local = np.zeros((h, w), dtype=bool)
            local_q = deque([(sy, sx, 0)])
            visited_local[sy, sx] = True
            while local_q:
                cy, cx, depth = local_q.popleft()
                if safe_free[cy, cx]:
                    reachable[cy, cx] = True
                    dist_grid[cy, cx] = depth * res
                    queue.append((cy, cx))
                    continue
                if depth >= max_escape:
                    continue
                for dy, dx in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                    ny, nx = cy + dy, cx + dx
                    if 0 <= ny < h and 0 <= nx < w and not visited_local[ny, nx]:
                        if free_mask[ny, nx] and not obstacle_mask[ny, nx]:
                            visited_local[ny, nx] = True
                            local_q.append((ny, nx, depth + 1))

        while queue:
            cy, cx = queue.popleft()
            next_d = dist_grid[cy, cx] + res
            if cy > 0 and safe_free[cy - 1, cx] and not reachable[cy - 1, cx]:
                reachable[cy - 1, cx] = True
                dist_grid[cy - 1, cx] = next_d
                queue.append((cy - 1, cx))
            if cy + 1 < h and safe_free[cy + 1, cx] and not reachable[cy + 1, cx]:
                reachable[cy + 1, cx] = True
                dist_grid[cy + 1, cx] = next_d
                queue.append((cy + 1, cx))
            if cx > 0 and safe_free[cy, cx - 1] and not reachable[cy, cx - 1]:
                reachable[cy, cx - 1] = True
                dist_grid[cy, cx - 1] = next_d
                queue.append((cy, cx - 1))
            if cx + 1 < w and safe_free[cy, cx + 1] and not reachable[cy, cx + 1]:
                reachable[cy, cx + 1] = True
                dist_grid[cy, cx + 1] = next_d
                queue.append((cy, cx + 1))

        return reachable, dist_grid

    def _run_astar(self, start_cell, goal_cell, walkable, free_mask, hard_obs_mask, penalty_grid):
        h, w = walkable.shape
        sx, sy = start_cell
        gx, gy = goal_cell
        if not (0 <= sx < w and 0 <= sy < h and 0 <= gx < w and 0 <= gy < h):
            return []

        local_walk = walkable.copy()
        local_penalty = penalty_grid.copy()

        # 로봇이 벽면 팽창 또는 가상 장애물 마진 안에 걸쳐 있을 경우 즉시 빠져나올 수 있도록 국소 개방
        if not local_walk[sy, sx]:
            escape_r = max(2, self.inflate_cells + 1)
            y0, y1 = max(0, sy - escape_r), min(h, sy + escape_r + 1)
            x0, x1 = max(0, sx - escape_r), min(w, sx + escape_r + 1)
            near_free = free_mask[y0:y1, x0:x1] & (~hard_obs_mask[y0:y1, x0:x1])
            newly_opened = near_free & (~local_walk[y0:y1, x0:x1])
            local_walk[y0:y1, x0:x1] |= near_free
            local_penalty[y0:y1, x0:x1] = np.where(newly_opened, 6.0, local_penalty[y0:y1, x0:x1])
        else:
            y0, y1 = max(0, sy - 1), min(h, sy + 2)
            x0, x1 = max(0, sx - 1), min(w, sx + 2)
            local_walk[y0:y1, x0:x1] |= (free_mask[y0:y1, x0:x1] & (~hard_obs_mask[y0:y1, x0:x1]))
        local_walk[sy, sx] = True

        if not local_walk[gy, gx]:
            found_goal = None
            for r in range(1, 4):
                for dy in range(-r, r + 1):
                    for dx in range(-r, r + 1):
                        ny, nx = gy + dy, gx + dx
                        if 0 <= ny < h and 0 <= nx < w and local_walk[ny, nx]:
                            found_goal = (nx, ny)
                            break
                    if found_goal is not None:
                        break
                if found_goal is not None:
                    break
            if found_goal is None:
                return []
            gx, gy = found_goal

        if (sx, sy) == (gx, gy):
            return [(sx, sy)]

        neighbors = (
            (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
            (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142),
        )
        g_score = np.full((h, w), np.inf, dtype=np.float32)
        g_score[sy, sx] = 0.0
        came_from = {}
        closed = np.zeros((h, w), dtype=bool)
        open_heap = [(math.hypot(gx - sx, gy - sy), 0.0, sx, sy)]
        expansions = 0

        while open_heap:
            _, cur_g, cx, cy = heapq.heappop(open_heap)
            if closed[cy, cx]:
                continue
            closed[cy, cx] = True
            if cx == gx and cy == gy:
                path = [(cx, cy)]
                while (cx, cy) in came_from:
                    cx, cy = came_from[(cx, cy)]
                    path.append((cx, cy))
                path.reverse()
                return path
            expansions += 1
            if expansions > 40000:
                return []
            for dx, dy, step_cost in neighbors:
                nx, ny = cx + dx, cy + dy
                if nx < 0 or nx >= w or ny < 0 or ny >= h:
                    continue
                if closed[ny, nx] or not local_walk[ny, nx]:
                    continue
                if dx != 0 and dy != 0 and not (local_walk[cy, nx] and local_walk[ny, cx]):
                    continue
                tentative_g = cur_g + step_cost + float(local_penalty[ny, nx])
                if tentative_g < g_score[ny, nx]:
                    g_score[ny, nx] = tentative_g
                    came_from[(nx, ny)] = (cx, cy)
                    heapq.heappush(open_heap, (tentative_g + math.hypot(gx - nx, gy - ny), tentative_g, nx, ny))
        return []

    def _compute_coverage_gpr_variance(self, query_pts):
        m = len(query_pts)
        if m == 0:
            return np.zeros(0, dtype=np.float64)
        sf2 = self.gpr_sigma_f ** 2
        if not self.gpr_points:
            return np.full(m, sf2, dtype=np.float64)
        X = np.asarray(self.gpr_points, dtype=np.float64)
        n = len(X)
        inv_2l2 = 1.0 / (2.0 * (self.gpr_l ** 2))
        sq_xx = np.sum((X[:, None, :] - X[None, :, :]) ** 2, axis=-1)
        K = sf2 * np.exp(-sq_xx * inv_2l2) + ((self.gpr_sigma_n ** 2) + 1e-6) * np.eye(n)
        sq_qx = np.sum((query_pts[:, None, :] - X[None, :, :]) ** 2, axis=-1)
        K_star = sf2 * np.exp(-sq_qx * inv_2l2)
        try:
            L = np.linalg.cholesky(K)
            v = np.linalg.solve(L, K_star.T)
            var = sf2 - np.sum(v ** 2, axis=0)
        except np.linalg.LinAlgError:
            var = sf2 - np.sum((K_star @ np.linalg.pinv(K)) * K_star, axis=1)
        return np.clip(var, 0.0, sf2)

    # ------------------------------------------------------------------
    # 블랙리스트 & 임시 가상 장애물 관리
    # ------------------------------------------------------------------
    def _prune_blacklist(self, now):
        self.blacklist = [
            (bx, by, ts) for (bx, by, ts) in self.blacklist
            if (now - ts) < self.blacklist_expire_sec
        ]

    def _add_blacklist(self, pt, now):
        if pt is not None:
            self.blacklist.append((float(pt[0]), float(pt[1]), now))

    def _is_blacklisted(self, x, y):
        return any(math.hypot(x - bx, y - by) < self.blacklist_radius for bx, by, _ in self.blacklist)

    def _prune_virtual_obstacles(self, now):
        self.virtual_obstacles = [
            (vx, vy, ts) for (vx, vy, ts) in self.virtual_obstacles
            if (now - ts) < self.virtual_obs_expire_sec
        ]

    def _add_virtual_obstacle(self, vx, vy, now):
        """막힌 길목 좌표를 임시 가상 장애물로 등록해 A*가 다른 통로로 우회하도록 유도한다."""
        for idx, (ox, oy, _) in enumerate(self.virtual_obstacles):
            if math.hypot(vx - ox, vy - oy) < 0.16:
                self.virtual_obstacles[idx] = (float(vx), float(vy), now)
                return
        self.virtual_obstacles.append((float(vx), float(vy), now))
        if len(self.virtual_obstacles) > 20:
            self.virtual_obstacles.pop(0)

    def _build_virtual_obstacle_mask(self, h, w, ox, oy, res):
        mask = np.zeros((h, w), dtype=bool)
        if not self.virtual_obstacles:
            return mask
        rad_cells = max(1, int(math.ceil(self.virtual_obs_radius / res)))
        rad_sq = rad_cells * rad_cells
        for vx, vy, _ in self.virtual_obstacles:
            gx = int((vx - ox) / res)
            gy = int((vy - oy) / res)
            y0, y1 = max(0, gy - rad_cells), min(h, gy + rad_cells + 1)
            x0, x1 = max(0, gx - rad_cells), min(w, gx + rad_cells + 1)
            if x0 >= x1 or y0 >= y1:
                continue
            yy, xx = np.ogrid[y0:y1, x0:x1]
            disk = ((yy - gy) ** 2 + (xx - gx) ** 2) <= rad_sq
            mask[y0:y1, x0:x1] |= disk
        return mask

    # ------------------------------------------------------------------
    # 센서 콜백 및 20Hz Pure Pursuit 루프
    # ------------------------------------------------------------------
    def odom_cb(self, msg):
        ox = msg.pose.pose.position.x
        oy = msg.pose.pose.position.y
        oyaw = self._quat_to_yaw(msg.pose.pose.orientation)
        mx, my, myaw = self._transform_odom_to_map(ox, oy, oyaw, msg.header.frame_id, msg.child_frame_id)
        with self.state_lock:
            self.robot_x, self.robot_y, self.robot_yaw = mx, my, myaw
            self.odom_received = True
            if self.nav_active:
                if not self.gpr_points or all(
                    math.hypot(mx - px, my - py) >= self.gpr_min_point_sep for px, py in self.gpr_points
                ):
                    self.gpr_points.append((mx, my))

    def scan_cb(self, msg):
        if not msg.ranges:
            return
        front = self._get_sector_dist(msg, 0.0, 32.0)
        left = self._get_sector_dist(msg, 60.0, 28.0)
        right = self._get_sector_dist(msg, -60.0, 28.0)
        rear = min(self._get_sector_dist(msg, 160.0, 20.0), self._get_sector_dist(msg, -160.0, 20.0))
        with self.state_lock:
            self.latest_scan_msg = msg
            self.scan_front, self.scan_left, self.scan_right, self.scan_rear = front, left, right, rear

    def map_cb(self, msg):
        with self.state_lock:
            self.latest_map_msg = msg
            if not self.nav_active or not self.odom_received:
                return
            now = time.monotonic()
            self._prune_blacklist(now)
            self._prune_virtual_obstacles(now)

            if self.target_point is not None and (now - self.last_map_plan_time) < self.map_plan_cooldown:
                return
            self.last_map_plan_time = now

            w, h, res = msg.info.width, msg.info.height, msg.info.resolution
            if res <= 0.0 or w == 0 or h == 0:
                return
            ox, oy = msg.info.origin.position.x, msg.info.origin.position.y
            grid = np.asarray(msg.data, dtype=np.int8).reshape((h, w))

            free_mask = (grid >= 0) & (grid <= self.map_free_max_value)
            unknown_mask = (grid == -1)
            obstacle_mask = (grid >= 65)
            hard_obs_mask = self._dilate_mask(obstacle_mask, 1)
            obs_inflated = self._dilate_mask(obstacle_mask, self.inflate_cells)
            virtual_mask = self._build_virtual_obstacle_mask(h, w, ox, oy, res)

            safe_free = free_mask & (~obs_inflated) & (~virtual_mask)
            pen_mask = self._dilate_mask(obstacle_mask, self.penalty_cells)
            penalty_grid = np.where((pen_mask | virtual_mask) & (~obs_inflated), 2.5, 0.0).astype(np.float32)

            start_cell = (int((self.robot_x - ox) / res), int((self.robot_y - oy) / res))
            reachable, dist_grid = self._compute_reachable_mask(
                start_cell, safe_free, free_mask, obstacle_mask, res
            )

            stride = max(1, int(round(self.gpr_eval_spacing / res)))
            ry, rx = np.where(reachable[::stride, ::stride])
            if len(rx) > 0:
                eval_gx, eval_gy = rx * stride, ry * stride
                eval_pts = np.stack([ox + (eval_gx + 0.5) * res, oy + (eval_gy + 0.5) * res], axis=-1)
                variances = self._compute_coverage_gpr_variance(eval_pts)
                self.gpr_viz_cache = (eval_pts, variances)
            else:
                eval_gx = eval_gy = np.array([], dtype=np.int32)
                eval_pts = np.zeros((0, 2), dtype=np.float64)
                variances = np.zeros(0, dtype=np.float64)
                self.gpr_viz_cache = None

            # 기존 목표 유지 중: 벽 너머 오도착을 막기 위해 BFS 실제 이동 거리로 도착 및 진척도 판정
            if self.target_point is not None:
                tgx = int((self.target_point[0] - ox) / res)
                tgy = int((self.target_point[1] - oy) / res)
                dist_euclid = math.hypot(self.target_point[0] - self.robot_x, self.target_point[1] - self.robot_y)

                curr_path_dist = float('inf')
                if 0 <= tgx < w and 0 <= tgy < h:
                    patch_d = dist_grid[max(0, tgy - 1):min(h, tgy + 2), max(0, tgx - 1):min(w, tgx + 2)]
                    finite_d = patch_d[np.isfinite(patch_d)]
                    if len(finite_d) > 0:
                        curr_path_dist = float(np.min(finite_d))

                reached_by_path_end = (
                    bool(self.current_path)
                    and dist_euclid < self.goal_arrival_tol
                    and math.hypot(self.current_path[-1][0] - self.robot_x, self.current_path[-1][1] - self.robot_y) < 0.28
                )
                reached_by_bfs = (
                    dist_euclid < self.goal_arrival_tol
                    and curr_path_dist < (self.goal_arrival_tol + 0.35)
                )

                if reached_by_bfs or reached_by_path_end:
                    self.get_logger().info(f'목표 도달 완료! 다음 구역 탐색 ({self.phase})')
                    if self.phase == 'PATROL_GPR' and self.patrol_dwell_sec > 0.0:
                        self.dwell_until = now + self.patrol_dwell_sec
                    self.target_point = None
                    self.current_path = []
                    self.astar_fail_count = 0
                    self.target_avoid_count = 0
                    self.best_target_dist = float('inf')
                    self._publish_plan_msg([])
                else:
                    metric_dist = curr_path_dist if math.isfinite(curr_path_dist) else dist_euclid
                    if metric_dist < self.best_target_dist - 0.25:
                        self.best_target_dist = metric_dist
                        self.last_progress_time = now
                        self.target_avoid_count = 0

                    if ((now - self.last_progress_time) > self.progress_timeout_sec
                            or (now - self.target_lock_time) > self.absolute_target_timeout_sec):
                        self.get_logger().info(f'[{self.phase}] 목표 진척 시간 초과 -> 블랙리스트 등록')
                        self._add_blacklist(self.target_point, now)
                        self.target_point = None
                        self.current_path = []
                        self.astar_fail_count = 0
                        self.target_avoid_count = 0
                        self.best_target_dist = float('inf')
                    else:
                        cell_path = self._run_astar(
                            start_cell, (tgx, tgy), safe_free, free_mask, hard_obs_mask, penalty_grid
                        )
                        if cell_path:
                            self.astar_fail_count = 0
                            self.current_path = [
                                (ox + (cx + 0.5) * res, oy + (cy + 0.5) * res) for cx, cy in cell_path
                            ]
                            self._publish_plan_msg(self.current_path)
                            return
                        self.astar_fail_count += 1
                        if self.astar_fail_count < 3:
                            return
                        self.get_logger().info(f'[{self.phase}] 우회 경로 없음(A* 3회 실패) -> 목표 블랙리스트 등록')
                        self._add_blacklist(self.target_point, now)
                        self.target_point = None
                        self.current_path = []
                        self.astar_fail_count = 0
                        self.target_avoid_count = 0
                        self.best_target_dist = float('inf')

            # 새 목표 선정
            candidates = []
            if self.phase == 'EXPLORE_FRONTIER':
                frontier_mask = reachable & self._dilate_mask(unknown_mask, 2)
                fy, fx = np.where(frontier_mask)
                if len(fx) > 3:
                    step = max(1, len(fx) // 200)
                    for idx in range(0, len(fx), step):
                        gx_i, gy_i = int(fx[idx]), int(fy[idx])
                        wx_i, wy_i = ox + (gx_i + 0.5) * res, oy + (gy_i + 0.5) * res
                        path_d = float(dist_grid[gy_i, gx_i])
                        if not math.isfinite(path_d) or path_d < 0.45 or path_d > 16.0 or self._is_blacklisted(wx_i, wy_i):
                            continue
                        angle_diff = abs(
                            self._normalize_angle(math.atan2(wy_i - self.robot_y, wx_i - self.robot_x) - self.robot_yaw)
                        )
                        candidates.append((path_d + 0.8 * angle_diff, gx_i, gy_i, wx_i, wy_i))
                if candidates:
                    self.no_frontier_count = 0
                else:
                    if self.virtual_obstacles:
                        self.get_logger().warning('[구석 탈출 폴백] 가상 장애물이 출구를 막아 즉시 초기화합니다.')
                        self.virtual_obstacles.clear()
                        self.last_map_plan_time = 0.0
                        return
                    self.no_frontier_count += 1
                    if self.no_frontier_count >= 6:
                        self.no_frontier_count = 0
                        self.blacklist.clear()
                        self.frontier_completed_event = True
                        if self.requested_mode == 'frontier':
                            return
                        self.phase = 'PATROL_GPR'
                        self.get_logger().warning(
                            f'[Phase 2 전환] 1차 매핑 완료 -> Cost-aware GPR 순찰({self.patrol_cycle}회차) 시작'
                        )
                    else:
                        return

            if self.phase == 'PATROL_GPR':
                for i in range(len(eval_pts)):
                    v = float(variances[i])
                    if v < self.gpr_var_threshold:
                        continue
                    wx_i, wy_i = float(eval_pts[i, 0]), float(eval_pts[i, 1])
                    gx_i, gy_i = int(eval_gx[i]), int(eval_gy[i])
                    path_d = float(dist_grid[gy_i, gx_i])
                    if not math.isfinite(path_d) or path_d < 0.50 or self._is_blacklisted(wx_i, wy_i):
                        continue
                    score = v / ((path_d / 0.22) + 2.0)
                    candidates.append((-score, gx_i, gy_i, wx_i, wy_i))
                if not candidates:
                    if self.virtual_obstacles:
                        self.get_logger().warning('[구석 탈출 폴백] 가상 장애물이 순찰 경로를 막아 즉시 초기화합니다.')
                        self.virtual_obstacles.clear()
                        self.last_map_plan_time = 0.0
                        return
                    if self.blacklist:
                        self.blacklist.clear()
                        return
                    self.patrol_cycle += 1
                    self.gpr_points = [(self.robot_x, self.robot_y)]
                    self.blacklist.clear()
                    self.get_logger().warning(f'[전 구역 순찰 완료] {self.patrol_cycle}회차 정기 순찰 시작')
                    return

            candidates.sort(key=lambda item: item[0])
            diverse = []
            for item in candidates:
                if all(math.hypot(item[3] - d[3], item[4] - d[4]) >= 0.50 for d in diverse):
                    diverse.append(item)
                    if len(diverse) >= 12:
                        break

            for _, gx_i, gy_i, wx_i, wy_i in diverse:
                cell_path = self._run_astar(
                    start_cell, (gx_i, gy_i), safe_free, free_mask, hard_obs_mask, penalty_grid
                )
                if cell_path:
                    self.target_point = (wx_i, wy_i)
                    self.target_lock_time = now
                    self.last_progress_time = now
                    self.best_target_dist = float(dist_grid[gy_i, gx_i])
                    self.astar_fail_count = 0
                    self.target_avoid_count = 0
                    self.current_path = [(ox + (cx + 0.5) * res, oy + (cy + 0.5) * res) for cx, cy in cell_path]
                    self._publish_plan_msg(self.current_path)
                    self.get_logger().info(
                        f'[{self.phase}] 새 목표: ({wx_i:.2f}, {wy_i:.2f}), 거리={self.best_target_dist:.2f}m'
                    )
                    return

            if self.virtual_obstacles:
                self.get_logger().warning('[구석 탈출 폴백] 후보 A* 전체 실패 -> 가상 장애물 즉시 초기화')
                self.virtual_obstacles.clear()
                self.last_map_plan_time = 0.0
                return

            if diverse:
                self._add_blacklist((diverse[0][3], diverse[0][4]), now)

    def _trigger_escape_maneuver(self, now, register_virtual_obs=True):
        """U자 벽면 핑퐁을 막고 가장 넓게 열린 출구 쪽으로 탈출 후진·회전을 예약한다."""
        if (now - self.last_avoid_time) > self.avoid_dir_lock_sec:
            self.turn_dir = self._choose_open_turn_dir()
        self.last_avoid_time = now

        if register_virtual_obs:
            if self.scan_front < self.front_avoid_dist:
                obs_angle = self.robot_yaw
                obs_dist = max(0.22, min(self.scan_front, 0.35))
            elif self.scan_left < self.side_avoid_dist:
                obs_angle = self.robot_yaw + math.radians(60.0)
                obs_dist = max(0.22, min(self.scan_left, 0.32))
            else:
                obs_angle = self.robot_yaw - math.radians(60.0)
                obs_dist = max(0.22, min(self.scan_right, 0.32))
            vx = self.robot_x + obs_dist * math.cos(obs_angle)
            vy = self.robot_y + obs_dist * math.sin(obs_angle)
            self._add_virtual_obstacle(vx, vy, now)

        rear_safe = self._is_rear_clear(0.28)
        self.recovery_steps = 10 if rear_safe else 0   # 0.5초 후진 (약 7.5cm)
        self.recovery_turn_steps = 22                  # 1.1초 회전 (0.85 rad/s)
        self.last_map_plan_time = 0.0                  # 즉시 A* 우회 경로 재계산

    def control_loop(self):
        with self.state_lock:
            if not self.nav_active or not self.odom_received or self.latest_scan_msg is None:
                return
            now = time.monotonic()
            twist = Twist()

            # 0. Phase 2 거점 짧은 정지(Move-and-Sniff) 대기
            if now < self.dwell_until:
                self.stuck_check_time = now
                self.prev_angular_z = 0.0
                self.cmd_pub.publish(twist)
                return

            # 1. 비상 후진 복구
            if self.recovery_steps > 0:
                if not self._is_rear_clear(0.26):
                    self.recovery_steps = 0
                else:
                    self.recovery_steps -= 1
                    twist.linear.x = -0.15
                    self.prev_angular_z = 0.0
                    self.cmd_pub.publish(twist)
                    return

            # 2. 비상 회전 복구
            if self.recovery_turn_steps > 0:
                self.recovery_turn_steps -= 1
                twist.angular.z = self.turn_dir * 0.85
                self.prev_angular_z = twist.angular.z
                self.cmd_pub.publish(twist)
                return

            # 3. 물리적 끼임 감지
            if self.stuck_check_time is None:
                self.stuck_check_time = now
                self.stuck_check_x, self.stuck_check_y, self.stuck_check_yaw = (
                    self.robot_x, self.robot_y, self.robot_yaw
                )
            elif (now - self.stuck_check_time) >= 2.5:
                moved = math.hypot(self.robot_x - self.stuck_check_x, self.robot_y - self.stuck_check_y)
                turned = abs(self._normalize_angle(self.robot_yaw - self.stuck_check_yaw))
                self.stuck_check_time = now
                self.stuck_check_x, self.stuck_check_y, self.stuck_check_yaw = (
                    self.robot_x, self.robot_y, self.robot_yaw
                )
                if moved < 0.06 and turned < math.radians(15.0) and self.target_point is not None:
                    self.get_logger().warning('[주행 끼임 감지] 목표 블랙리스트 및 탈출 복구')
                    self._add_blacklist(self.target_point, now)
                    self.target_point = None
                    self.current_path = []
                    self.target_avoid_count = 0
                    self._trigger_escape_maneuver(now, register_virtual_obs=True)
                    return

            # 4. 초근접 긴급 회피: 정면이 0.45m 이상 뚫렸으면 측면 근접만으로 회피 발동 금지(구석 탈출 허용)
            side_too_close = (
                (self.scan_left < self.side_avoid_dist or self.scan_right < self.side_avoid_dist)
                and self.scan_front < self.side_avoid_front_gate
            )
            if self.scan_front < self.front_avoid_dist or side_too_close:
                if (now - self.last_avoid_log_time) >= 1.5:
                    self.last_avoid_log_time = now
                    self.get_logger().info(
                        f'[긴급 회피 #{self.target_avoid_count + 1}] F={self.scan_front:.2f}, '
                        f'L={self.scan_left:.2f}, R={self.scan_right:.2f}'
                    )
                if self.target_point is not None:
                    self.target_avoid_count += 1
                    if self.target_avoid_count >= self.max_target_avoid_hits:
                        self.get_logger().warning(
                            f'동일 목표에서 {self.target_avoid_count}회 연속 회피 -> 목표 블랙리스트 등록 후 전환'
                        )
                        self._add_blacklist(self.target_point, now)
                        self.target_point = None
                        self.current_path = []
                        self.target_avoid_count = 0
                self._trigger_escape_maneuver(now, register_virtual_obs=True)
                self.cmd_pub.publish(Twist())
                return

            # 5. 경로가 비어 있을 때는 맹목 전진하지 않고 정지 대기 (새 /map 계획 대기)
            if not self.current_path:
                self.prev_angular_z = 0.0
                self.cmd_pub.publish(twist)
                return

            closest_idx = min(
                range(len(self.current_path)),
                key=lambda i: math.hypot(self.current_path[i][0] - self.robot_x, self.current_path[i][1] - self.robot_y),
            )

            # 경로 끝단 도달 시 맴돌지 않고 즉시 정지 후 다음 목표 재계획 유도
            end_dist = math.hypot(
                self.current_path[-1][0] - self.robot_x,
                self.current_path[-1][1] - self.robot_y,
            )
            if end_dist <= 0.25 and (len(self.current_path) - 1 - closest_idx) <= 6:
                self.last_map_plan_time = 0.0
                self.prev_angular_z = 0.0
                self.cmd_pub.publish(twist)
                return

            lookahead_pt = self.current_path[-1]
            for i in range(closest_idx, len(self.current_path)):
                if math.hypot(
                    self.current_path[i][0] - self.robot_x,
                    self.current_path[i][1] - self.robot_y,
                ) >= self.lookahead_dist:
                    lookahead_pt = self.current_path[i]
                    break

            target_yaw = math.atan2(lookahead_pt[1] - self.robot_y, lookahead_pt[0] - self.robot_x)
            alpha = self._normalize_angle(target_yaw - self.robot_yaw)

            if abs(alpha) > math.radians(65.0):
                twist.linear.x = 0.0
                raw_angular = max(-self.explore_max_angular, min(self.explore_max_angular, 1.4 * alpha))
            else:
                base_speed = self.phase1_max_speed if self.phase == 'EXPLORE_FRONTIER' else self.phase2_max_speed
                angle_scale = max(0.45, math.cos(alpha))
                front_scale = 1.0 if self.scan_front >= 0.65 else max(0.42, (self.scan_front - 0.28) / 0.37)
                twist.linear.x = max(self.explore_min_speed, min(base_speed, base_speed * min(angle_scale, front_scale)))
                pp_angular = 1.35 * alpha
                if self.scan_front < 0.58:
                    if self.scan_front < 0.45:
                        self.last_map_plan_time = 0.0
                    avoid_dir = self._choose_open_turn_dir()
                    w = min(1.0, max(0.0, (0.58 - self.scan_front) / 0.28))
                    raw_angular = (1.0 - 0.70 * w) * pp_angular + (0.70 * w) * (avoid_dir * self.explore_max_angular)
                else:
                    raw_angular = pp_angular
                # 구석 출구 주행 중 측면 벽에서 부드럽게 밀어내기
                if self.scan_right < 0.42:
                    raw_angular += 1.10 * (0.42 - self.scan_right)
                if self.scan_left < 0.42:
                    raw_angular -= 1.10 * (0.42 - self.scan_left)

            smoothed = (0.45 * self.prev_angular_z) + (0.55 * raw_angular)
            twist.angular.z = max(-self.explore_max_angular, min(self.explore_max_angular, smoothed))
            self.prev_angular_z = twist.angular.z
            self.cmd_pub.publish(twist)

    def _publish_plan_msg(self, world_path):
        path_msg = Path()
        path_msg.header.frame_id = self.map_frame
        path_msg.header.stamp = self.get_clock().now().to_msg()
        for wx, wy in world_path:
            ps = PoseStamped()
            ps.header = path_msg.header
            ps.pose.position.x = float(wx)
            ps.pose.position.y = float(wy)
            ps.pose.orientation.w = 1.0
            path_msg.poses.append(ps)
        self.plan_pub.publish(path_msg)

    def publish_markers(self):
        with self.state_lock:
            active = self.nav_active
            cache = self.gpr_viz_cache
            target = self.target_point
            phase = self.phase
            v_obs = list(self.virtual_obstacles)

        if not active:
            if self.viz_active:
                ma = MarkerArray()
                m = Marker()
                m.header.frame_id = self.map_frame
                m.action = Marker.DELETEALL
                ma.markers.append(m)
                self.gpr_marker_pub.publish(ma)
                self.viz_active = False
            return

        self.viz_active = True
        now_stamp = self.get_clock().now().to_msg()
        ma = MarkerArray()

        hm = Marker()
        hm.header.frame_id = self.map_frame
        hm.header.stamp = now_stamp
        hm.ns = 'gpr_variance_heatmap'
        hm.id = 1001
        if cache is not None and len(cache[0]) > 0:
            pts, variances = cache
            hm.type = Marker.CUBE_LIST
            hm.action = Marker.ADD
            hm.pose.orientation.w = 1.0
            hm.scale.x = hm.scale.y = 0.22
            hm.scale.z = 0.03
            hm.color.a = 1.0
            for (px, py), var in zip(pts, variances):
                v = float(var)
                if v < self.gpr_var_threshold:
                    continue
                norm = min(1.0, max(0.0, (v - self.gpr_var_threshold) / (1.0 - self.gpr_var_threshold + 1e-6)))
                hm.points.append(Point(x=float(px), y=float(py), z=0.03))
                hm.colors.append(ColorRGBA(r=1.0, g=float(0.65 * (1.0 - norm)), b=0.10, a=float(0.25 + 0.55 * norm)))
            if not hm.points:
                hm.action = Marker.DELETE
        else:
            hm.action = Marker.DELETE
        ma.markers.append(hm)

        tm = Marker()
        tm.header.frame_id = self.map_frame
        tm.header.stamp = now_stamp
        tm.ns = 'explore_target'
        tm.id = 1002
        if target is not None:
            tm.type = Marker.SPHERE
            tm.action = Marker.ADD
            tm.pose.position.x = float(target[0])
            tm.pose.position.y = float(target[1])
            tm.pose.position.z = 0.16
            tm.pose.orientation.w = 1.0
            tm.scale.x = tm.scale.y = tm.scale.z = 0.24
            if phase == 'EXPLORE_FRONTIER':
                tm.color.r, tm.color.g, tm.color.b, tm.color.a = 0.10, 0.85, 1.0, 0.95
            else:
                tm.color.r, tm.color.g, tm.color.b, tm.color.a = 1.0, 0.60, 0.05, 0.95
        else:
            tm.action = Marker.DELETE
        ma.markers.append(tm)

        vm = Marker()
        vm.header.frame_id = self.map_frame
        vm.header.stamp = now_stamp
        vm.ns = 'virtual_obstacles'
        vm.id = 1003
        if v_obs:
            vm.type = Marker.SPHERE_LIST
            vm.action = Marker.ADD
            vm.pose.orientation.w = 1.0
            vm.scale.x = vm.scale.y = self.virtual_obs_radius * 2.0
            vm.scale.z = 0.04
            vm.color.r, vm.color.g, vm.color.b, vm.color.a = 0.95, 0.15, 0.20, 0.65
            for vx, vy, _ in v_obs:
                vm.points.append(Point(x=float(vx), y=float(vy), z=0.05))
        else:
            vm.action = Marker.DELETE
        ma.markers.append(vm)

        self.gpr_marker_pub.publish(ma)


def main(args=None):
    rclpy.init(args=args)
    node = NavigationActionServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node._stop_motion()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
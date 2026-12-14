from collections import deque
import heapq
import math
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from geometry_msgs.msg import Point, PoseStamped, Twist
from std_msgs.msg import ColorRGBA, Float32MultiArray, UInt16
from visualization_msgs.msg import Marker, MarkerArray

try:
    import tf2_ros
except ImportError:
    tf2_ros = None


class SmoothCoverageExplorer(Node):
    """경량 A* + Cost-aware GPR 순찰 엔진과 SCD30 GP+Gradient 가스 역추적을 통합한 노드.

    - Phase 1 (EXPLORE_FRONTIER): BFS 도달 가능 프론티어 개척 + 8방향 A* + 20Hz Pure Pursuit
    - Phase 2 (PATROL_GPR): 방문 좌표 (x, y) 기반 2D RBF GPR 분산과 BFS 실제 경로 거리로
      Cost-aware 사각지대 순찰 수행 (전 구역 완료 시 리셋 후 정기 순찰 반복)
    - Phase 3 (SCD30 Gas Source Seeking): 임계값 지속 감지 시 즉시 주행 인터럽트 ->
      1차 정지 측정 -> 지연 보상 역순 복귀 2차 측정 -> GP+Gradient 3~8차 정지 측정 ->
      최고 농도 지점 복귀(직선 장애물 시 A* 우회) -> 카메라 정면 정렬(PROBE_ALIGN_SOURCE) 후 정지
    """

    def __init__(self):
        """ROS 연결, TF 보정, A*·GPR 주행 파라미터, SCD30 역추적 파라미터와 타이머를 초기화한다."""
        super().__init__('auto_explorer')

        scan_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)

        # 입력: 라이다(/scan), SLAM 격자(/map), 휠/IMU 자세(/odom)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_cb, scan_qos)
        self.map_sub = self.create_subscription(OccupancyGrid, '/map', self.map_cb, 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_cb, 10)

        # 출력: 속도 명령(/cmd_vel), A* 경로(/plan), Phase 1·2 히트맵(/gpr_markers), Phase 3 마커(/coverage_markers)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.plan_pub = self.create_publisher(Path, '/plan', 10)
        self.gpr_marker_pub = self.create_publisher(MarkerArray, '/gpr_markers', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/coverage_markers', 10)

        # 좌표계(TF) 설정
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('robot_base_frame', 'base_link')
        # True: 팀원 원본과 동일하게 /gas/scd30/thresholds 수신 후 출발
        # False: SCD30 노드 없이 A* + GPR 주행만 단독 테스트할 때 즉시 출발
        self.declare_parameter('require_gas_threshold', True)

        # SCD30 CO2 기본 및 역순 복귀 파라미터 (팀원 12.11 기준 유지)
        self.declare_parameter('gas_co2_topic', '/gas/scd30/co2')
        self.declare_parameter('gas_threshold_topic', '/gas/scd30/thresholds')
        self.declare_parameter('gas_confirm_samples', 2)
        self.declare_parameter('gas_probe_settle_sec', 4.0)
        self.declare_parameter('gas_probe_sample_count', 4)
        self.declare_parameter('gas_total_measurements', 8)
        self.declare_parameter('gas_probe_arrival_tolerance', 0.05)
        self.declare_parameter('gas_probe_turn_tolerance', 0.08)
        self.declare_parameter('gas_probe_move_timeout_sec', 20.0)
        self.declare_parameter('gas_probe_max_speed', 0.16)
        self.declare_parameter('gas_probe_min_speed', 0.04)
        self.declare_parameter('gas_sensor_lag_sec', 4.0)
        self.declare_parameter('gas_odom_history_sec', 30.0)
        self.declare_parameter('gas_backtrack_waypoint_spacing', 0.25)
        self.declare_parameter('gas_backtrack_waypoint_tolerance', 0.15)
        self.declare_parameter('gas_backtrack_min_distance', 0.15)
        self.declare_parameter('gas_probe_rotate_clearance', 0.24)
        self.declare_parameter('gas_probe_move_clearance', 0.26)
        self.declare_parameter('scan_min_valid_range', 0.22)
        self.declare_parameter('gas_align_source_enabled', True)
        self.declare_parameter('gas_align_grid_radius', 1.5)

        # 가우시안 프로세스(GP) + Gradient 가스 역추적 파라미터 (팀원 12.11 기준 유지)
        self.declare_parameter('gp_length_scale', 0.55)
        self.declare_parameter('gp_signal_std', 250.0)
        self.declare_parameter('gp_noise_std', 30.0)
        self.declare_parameter('gp_beta_initial', 2.2)
        self.declare_parameter('gp_beta_final', 0.4)
        self.declare_parameter('gp_gradient_weight', 90.0)
        self.declare_parameter('gp_step_radii', [0.25, 0.45])
        self.declare_parameter('gp_candidate_angles_deg', 24)
        self.declare_parameter('gp_min_sample_separation', 0.15)
        self.declare_parameter('gp_obstacle_clearance', 0.26)
        self.declare_parameter('gp_fallback_step', 0.25)
        # Cartographer 빈 공간 확률 상한(0~45)을 반영해 경계 프론티어 단절 방지
        self.declare_parameter('map_free_max_value', 45)

        # RViz Phase 3 가스 역추적 전용 GP 격자 시각화 파라미터
        self.declare_parameter('gp_viz_grid_spacing', 0.25)
        self.declare_parameter('gp_viz_radius', 3.5)
        self.declare_parameter('gp_viz_uncertainty_ratio', 0.72)
        self.declare_parameter('gp_viz_prob_threshold', 0.30)

        self.map_frame = str(self.get_parameter('map_frame').value).lstrip('/')
        self.robot_base_frame = str(self.get_parameter('robot_base_frame').value).lstrip('/')
        self.require_gas_threshold = bool(self.get_parameter('require_gas_threshold').value)

        self.gas_co2_topic = str(self.get_parameter('gas_co2_topic').value)
        self.gas_threshold_topic = str(self.get_parameter('gas_threshold_topic').value)
        self.gas_baseline = None
        self.gas_co2_stop_threshold = None
        self.gas_co2_release_threshold = None

        self.gas_confirm_samples = int(self.get_parameter('gas_confirm_samples').value)
        self.gas_probe_settle_sec = float(self.get_parameter('gas_probe_settle_sec').value)
        self.gas_probe_sample_count = int(self.get_parameter('gas_probe_sample_count').value)
        self.gas_total_measurements = int(self.get_parameter('gas_total_measurements').value)
        self.gas_probe_arrival_tolerance = float(self.get_parameter('gas_probe_arrival_tolerance').value)
        self.gas_probe_turn_tolerance = float(self.get_parameter('gas_probe_turn_tolerance').value)
        self.gas_probe_move_timeout_sec = float(self.get_parameter('gas_probe_move_timeout_sec').value)
        self.gas_probe_max_speed = float(self.get_parameter('gas_probe_max_speed').value)
        self.gas_probe_min_speed = float(self.get_parameter('gas_probe_min_speed').value)
        self.gas_sensor_lag_sec = float(self.get_parameter('gas_sensor_lag_sec').value)
        self.gas_odom_history_sec = float(self.get_parameter('gas_odom_history_sec').value)
        self.gas_backtrack_waypoint_spacing = float(self.get_parameter('gas_backtrack_waypoint_spacing').value)
        self.gas_backtrack_waypoint_tolerance = float(self.get_parameter('gas_backtrack_waypoint_tolerance').value)
        self.gas_backtrack_min_distance = float(self.get_parameter('gas_backtrack_min_distance').value)
        self.gas_probe_rotate_clearance = float(self.get_parameter('gas_probe_rotate_clearance').value)
        self.gas_probe_move_clearance = float(self.get_parameter('gas_probe_move_clearance').value)
        self.scan_min_valid_range = float(self.get_parameter('scan_min_valid_range').value)
        self.gas_align_source_enabled = bool(self.get_parameter('gas_align_source_enabled').value)
        self.gas_align_grid_radius = float(self.get_parameter('gas_align_grid_radius').value)

        self.gp_length_scale = float(self.get_parameter('gp_length_scale').value)
        self.gp_signal_std = float(self.get_parameter('gp_signal_std').value)
        self.gp_noise_std = float(self.get_parameter('gp_noise_std').value)
        self.gp_beta_initial = float(self.get_parameter('gp_beta_initial').value)
        self.gp_beta_final = float(self.get_parameter('gp_beta_final').value)
        self.gp_gradient_weight = float(self.get_parameter('gp_gradient_weight').value)
        self.gp_step_radii = [float(r) for r in self.get_parameter('gp_step_radii').value]
        self.gp_candidate_angles_deg = int(self.get_parameter('gp_candidate_angles_deg').value)
        self.gp_min_sample_separation = float(self.get_parameter('gp_min_sample_separation').value)
        self.gp_obstacle_clearance = float(self.get_parameter('gp_obstacle_clearance').value)
        self.gp_fallback_step = float(self.get_parameter('gp_fallback_step').value)
        self.map_free_max_value = int(self.get_parameter('map_free_max_value').value)

        self.gp_viz_grid_spacing = float(self.get_parameter('gp_viz_grid_spacing').value)
        self.gp_viz_radius = float(self.get_parameter('gp_viz_radius').value)
        self.gp_viz_uncertainty_ratio = float(self.get_parameter('gp_viz_uncertainty_ratio').value)
        self.gp_viz_prob_threshold = float(self.get_parameter('gp_viz_prob_threshold').value)

        # 파라미터 유효성 검증
        if (self.gas_confirm_samples < 1 or self.gas_probe_sample_count < 1
                or self.gas_total_measurements < 2):
            raise ValueError('gas confirmation, sample count, and total measurements are invalid')
        if (self.gas_probe_settle_sec < 0.0
                or self.gas_probe_arrival_tolerance <= 0.0
                or self.gas_probe_turn_tolerance <= 0.0
                or self.gas_probe_move_timeout_sec <= 0.0):
            raise ValueError('gas probe tolerances and timeout are invalid')
        if (not 0.0 < self.gas_probe_min_speed <= self.gas_probe_max_speed
                or self.gas_sensor_lag_sec < 0.0
                or self.gas_odom_history_sec < self.gas_sensor_lag_sec
                or self.gas_backtrack_waypoint_spacing <= 0.0
                or self.gas_backtrack_waypoint_tolerance <= 0.0
                or self.gas_backtrack_min_distance < 0.0
                or self.gas_probe_rotate_clearance <= 0.0
                or self.gas_probe_move_clearance <= 0.0
                or self.scan_min_valid_range < 0.0
                or self.gas_align_grid_radius <= 0.0):
            raise ValueError('gas probe speed, clearance, or align parameters are invalid')
        if (self.gp_length_scale <= 0.0 or self.gp_signal_std <= 0.0
                or self.gp_noise_std <= 0.0 or not self.gp_step_radii
                or any(r <= 0.0 for r in self.gp_step_radii)
                or self.gp_candidate_angles_deg < 4
                or self.gp_min_sample_separation < 0.0
                or self.gp_obstacle_clearance < 0.0
                or not 0 <= self.map_free_max_value < 60):
            raise ValueError('Gaussian Process or map parameters are invalid')
        if (self.gp_viz_grid_spacing <= 0.0 or self.gp_viz_radius <= 0.0
                or not 0.0 <= self.gp_viz_uncertainty_ratio <= 1.0
                or not 0.0 <= self.gp_viz_prob_threshold <= 1.0):
            raise ValueError('GP visualization parameters are invalid')

        # ------------------------------------------------------------------
        # Phase 1·2 A* + Pure Pursuit + Cost-aware GPR 순찰 튜닝 변수
        # ------------------------------------------------------------------
        self.phase = 'EXPLORE_FRONTIER'    # 'EXPLORE_FRONTIER' | 'PATROL_GPR'
        self.patrol_cycle = 1
        self.no_frontier_count = 0

        # 주행 속도 및 Pure Pursuit 파라미터 (실물·시뮬레이션 공용 안정화 값)
        self.phase1_max_speed = 0.30       # 1차 매핑 선속도 (m/s)
        self.phase2_max_speed = 0.24       # 2차 순찰 선속도 (m/s)
        self.explore_min_speed = 0.11      # 최소 전진 속도 보장 (m/s)
        self.explore_max_angular = 0.90    # SLAM·카메라 흔들림 방지 최대 각속도 (rad/s)
        self.lookahead_dist = 0.42         # Pure Pursuit 전방 주시 거리 (m)
        self.goal_arrival_tol = 0.55       # Phase 1·2 목표 도착 판정 반경 (m)
        self.inflate_cells = 3             # A* 장애물 팽창 칸수 (3칸 ≈ 0.15m — 좁은 문 통과 허용)
        self.penalty_cells = 6             # 벽면 근접 소프트 페널티 반경 (6칸 ≈ 0.30m)
        self.map_plan_cooldown = 0.8       # map_cb BFS/A* 재계산 쿨다운 (sec)
        self.last_map_plan_time = 0.0

        # 스마트 블랙리스트 (반경 0.40m, 45초 만료, A* 3연속 실패 시 등록)
        self.blacklist = []                # [(x, y, created_mono_time), ...]
        self.blacklist_radius = 0.40
        self.blacklist_expire_sec = 45.0
        self.astar_fail_count = 0
        self.best_target_dist = float('inf')
        self.last_progress_time = 0.0
        self.progress_timeout_sec = 8.0
        self.absolute_target_timeout_sec = 35.0

        # Phase 2 사각지대 커버리지 GPR 모델 (방문 좌표 (x, y) 분산 전용 — 농도 노이즈 완전 분리)
        self.gpr_points = []               # [(x, y), ...]
        self.gpr_min_point_sep = 0.55      # 전체 기존 점 대비 최소 이격 거리 (m)
        self.gpr_l = 1.10                  # 커버리지 RBF 길이 척도 (m)
        self.gpr_sigma_f = 1.0
        self.gpr_sigma_n = 0.15
        self.gpr_var_threshold = 0.35      # 미방문 사각지대 판정 분산 하한
        self.gpr_eval_spacing = 0.60       # GPR 평가 격자 간격 (m)
        self.gpr_viz_cache = None          # (world_pts, variances)

        # A* 경로 및 20Hz 제어 상태
        self.current_path = []             # [(wx, wy), ...]
        self.target_point = None
        self.target_lock_time = 0.0

        self.scan_front = 10.0
        self.scan_left = 10.0
        self.scan_right = 10.0
        self.scan_rear = 10.0

        self.prev_angular_z = 0.0
        self.recovery_steps = 0
        self.recovery_turn_steps = 0
        self.turn_dir = 1.0
        self.stuck_check_time = None
        self.stuck_check_x = 0.0
        self.stuck_check_y = 0.0
        self.stuck_check_yaw = 0.0
        self.last_avoid_log_time = 0.0

        # ------------------------------------------------------------------
        # TF2 버퍼 및 리스너 (map -> odom / map -> base_link)
        # ------------------------------------------------------------------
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

        # ------------------------------------------------------------------
        # Phase 3 SCD30 가스 역추적 상태 머신 (팀원 12.11 로직 유지)
        # ------------------------------------------------------------------
        if self.require_gas_threshold:
            self.gas_state = 'INITIALIZING'
            self.get_logger().info(
                f'>>> {self.gas_threshold_topic} 에서 SCD30 characterization 임계값 수신 대기 중... <<<'
            )
        else:
            self.gas_state = 'EXPLORING'
            self.get_logger().warning(
                '>>> require_gas_threshold=False: 임계값 대기 없이 A*+GPR 탐색을 즉시 시작합니다! <<<'
            )

        self.gas_high_count = 0
        self.gas_low_count = 0
        self.gas_confirm_readings = []
        self.gas_probe_readings = []
        self.gas_probe_history = []
        self.gas_probe_center_co2 = 0.0
        self.gas_probe_best_co2 = 0.0
        self.gas_probe_best_position = None
        self.gas_probe_move_count = 0
        self.gas_probe_last_move_heading = 0.0
        self.gas_probe_settle_started = 0.0
        self.gas_probe_deadline = 0.0
        self.gas_probe_target_yaw = 0.0

        # 역추적 중 장애물 복구·재계획 및 최종 복귀 A* 경유점
        self.gas_probe_obstacle_hits = 0
        self.gas_probe_escape_steps = 0
        self.gas_probe_escape_attempts = 0
        self.gas_probe_replan_count = 0
        self.gas_probe_blocked_targets = []
        self.probe_approach_waypoints = []

        # Phase 3 GP 사후 모델 캐시 및 시각화 상태
        self.gp_model = None
        self.gp_last_candidates = []
        self.gp_predicted_peak = None
        self.gp_viz_active = False
        self.explore_viz_active = False

        # 최근 탐색 궤적(역순 복귀용) 및 최신 맵/라이다 캐시
        self.odom_history = deque()
        self.gas_backtrack_waypoints = []
        self.latest_map_msg = None
        self.latest_scan_msg = None

        # SCD30 CO2 및 임계값 구독
        self.gas_sub = self.create_subscription(
            UInt16, self.gas_co2_topic, self.gas_co2_cb, 10)
        threshold_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.threshold_sub = self.create_subscription(
            Float32MultiArray,
            self.gas_threshold_topic,
            self.threshold_cb,
            threshold_qos,
        )

        # 타이머: 20Hz Phase 1·2 Pure Pursuit 주행 루프 / 0.5초 RViz 마커 루프
        self.control_timer = self.create_timer(0.05, self.control_loop)
        self.marker_timer = self.create_timer(0.5, self.publish_markers)

        self.get_logger().info(
            f'[A*+GPR 순찰 & SCD30 GP+Gradient 역추적 통합 노드 시작] '
            f'(CO2 토픽: {self.gas_co2_topic}, 총 측정: {self.gas_total_measurements}회, '
            f'보폭: {self.gp_step_radii}, 정면정렬: {self.gas_align_source_enabled})'
        )

    # ==================================================================
    # 좌표 변환 및 기본 유틸리티
    # ==================================================================
    @staticmethod
    def _quat_to_yaw(q):
        """쿼터니언에서 평면 yaw 각도(rad)를 추출한다."""
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    @staticmethod
    def _normalize_angle(rad):
        """각도를 [-pi, pi] 범위로 정규화한다."""
        return math.atan2(math.sin(rad), math.cos(rad))

    def _transform_odom_to_map(self, ox, oy, oyaw, odom_frame, child_frame):
        """TF(`map->odom` 또는 `map->base_link`)를 이용해 로봇 자세를 `/map` 좌표계로 맞춘다."""
        src_frame = (odom_frame or 'odom').lstrip('/')
        if src_frame == self.map_frame or self.tf_buffer is None:
            return ox, oy, oyaw

        # 1순위: map -> odom TF
        try:
            tf_msg = self.tf_buffer.lookup_transform(self.map_frame, src_frame, Time())
            tx = tf_msg.transform.translation.x
            ty = tf_msg.transform.translation.y
            tyaw = self._quat_to_yaw(tf_msg.transform.rotation)
            self.map_to_odom_tf = (tx, ty, tyaw)
            if not self.tf_ready_logged:
                self.tf_ready_logged = True
                self.get_logger().info(
                    f'TF 좌표계 보정 활성화: {self.map_frame} -> {src_frame}'
                )
        except Exception:
            pass

        if self.map_to_odom_tf is not None:
            tx, ty, tyaw = self.map_to_odom_tf
            cos_t = math.cos(tyaw)
            sin_t = math.sin(tyaw)
            mx = tx + cos_t * ox - sin_t * oy
            my = ty + sin_t * ox + cos_t * oy
            myaw = self._normalize_angle(oyaw + tyaw)
            return mx, my, myaw

        # 2순위: map -> base_link 직접 TF 조회
        base_candidates = []
        for candidate in (child_frame, self.robot_base_frame, 'base_link', 'base_footprint'):
            clean = (candidate or '').lstrip('/')
            if clean and clean not in base_candidates:
                base_candidates.append(clean)
        for base_frame in base_candidates:
            try:
                tf_msg = self.tf_buffer.lookup_transform(self.map_frame, base_frame, Time())
                mx = tf_msg.transform.translation.x
                my = tf_msg.transform.translation.y
                myaw = self._quat_to_yaw(tf_msg.transform.rotation)
                if not self.tf_ready_logged:
                    self.tf_ready_logged = True
                    self.get_logger().info(
                        f'TF 좌표계 보정 활성화: {self.map_frame} -> {base_frame}'
                    )
                return mx, my, myaw
            except Exception:
                continue

        return ox, oy, oyaw

    @staticmethod
    def _dilate_mask(mask, steps):
        """가장자리 wrap-around 없이 bool 마스크를 상하좌우로 steps칸 팽창한다."""
        out = mask.copy()
        for _ in range(steps):
            nxt = out.copy()
            nxt[1:, :] |= out[:-1, :]
            nxt[:-1, :] |= out[1:, :]
            nxt[:, 1:] |= out[:, :-1]
            nxt[:, :-1] |= out[:, 1:]
            out = nxt
        return out

    # ==================================================================
    # Phase 1·2: BFS 도달 영역, 경량 8방향 A*, 커버리지 GPR 분산
    # ==================================================================
    def _compute_reachable_mask(self, start_cell, safe_free, res):
        """BFS 1회로 도달 가능 영역(reachable)과 실제 벽 우회 거리(dist_grid)를 동시 계산한다."""
        h, w = safe_free.shape
        sx, sy = start_cell
        reachable = np.zeros((h, w), dtype=bool)
        dist_grid = np.full((h, w), np.inf, dtype=np.float32)
        queue = deque()

        if 0 <= sy < h and 0 <= sx < w and safe_free[sy, sx]:
            reachable[sy, sx] = True
            dist_grid[sy, sx] = 0.0
            queue.append((sy, sx))
        else:
            for dy in range(-5, 6):
                for dx in range(-5, 6):
                    ny, nx = sy + dy, sx + dx
                    if 0 <= ny < h and 0 <= nx < w and safe_free[ny, nx]:
                        reachable[ny, nx] = True
                        dist_grid[ny, nx] = 0.0
                        queue.append((ny, nx))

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

    def _run_astar(self, start_cell, goal_cell, walkable, free_mask, penalty_grid):
        """8방향 격자 A*로 장애물·벽면 근접을 우회하는 경로 셀 리스트 [(gx, gy), ...]를 반환한다."""
        h, w = walkable.shape
        sx, sy = start_cell
        gx, gy = goal_cell

        if not (0 <= sx < w and 0 <= sy < h and 0 <= gx < w and 0 <= gy < h):
            return []

        # 로봇 중심 바로 주변 3x3(±1칸)만 팽창을 일시 해제해 출발 시 벽 스침 방지
        local_walk = walkable.copy()
        y0, y1 = max(0, sy - 1), min(h, sy + 2)
        x0, x1 = max(0, sx - 1), min(w, sx + 2)
        local_walk[y0:y1, x0:x1] |= free_mask[y0:y1, x0:x1]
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
        max_expansions = 40000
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
            if expansions > max_expansions:
                return []

            for dx, dy, step_cost in neighbors:
                nx, ny = cx + dx, cy + dy
                if nx < 0 or nx >= w or ny < 0 or ny >= h:
                    continue
                if closed[ny, nx] or not local_walk[ny, nx]:
                    continue
                if dx != 0 and dy != 0:
                    if not (local_walk[cy, nx] and local_walk[ny, cx]):
                        continue
                tentative_g = cur_g + step_cost + float(penalty_grid[ny, nx])
                if tentative_g < g_score[ny, nx]:
                    g_score[ny, nx] = tentative_g
                    came_from[(nx, ny)] = (cx, cy)
                    f_val = tentative_g + math.hypot(gx - nx, gy - ny)
                    heapq.heappush(open_heap, (f_val, tentative_g, nx, ny))

        return []

    def _plan_astar_world_path(self, start_xy, goal_xy, inflate_override=None):
        """최신 /map 위에서 start_xy -> goal_xy까지의 월드 좌표 A* 경로를 계산한다."""
        msg = self.latest_map_msg
        if msg is None or msg.info.resolution <= 0.0:
            return []

        w, h = msg.info.width, msg.info.height
        res = msg.info.resolution
        ox, oy = msg.info.origin.position.x, msg.info.origin.position.y
        grid = np.asarray(msg.data, dtype=np.int8).reshape((h, w))

        free_mask = (grid >= 0) & (grid <= self.map_free_max_value)
        obstacle_mask = (grid >= 65)
        inf_cells = self.inflate_cells if inflate_override is None else int(inflate_override)
        obs_inflated = self._dilate_mask(obstacle_mask, inf_cells)
        safe_free = free_mask & (~obs_inflated)

        pen_mask = self._dilate_mask(obstacle_mask, self.penalty_cells)
        penalty_grid = np.where(pen_mask & (~obs_inflated), 2.2, 0.0).astype(np.float32)

        sx = int((start_xy[0] - ox) / res)
        sy = int((start_xy[1] - oy) / res)
        gx = int((goal_xy[0] - ox) / res)
        gy = int((goal_xy[1] - oy) / res)

        cell_path = self._run_astar((sx, sy), (gx, gy), safe_free, free_mask, penalty_grid)
        if not cell_path:
            return []

        return [(ox + (cx + 0.5) * res, oy + (cy + 0.5) * res) for cx, cy in cell_path]

    def _compute_coverage_gpr_variance(self, query_pts):
        """Phase 2 사각지대 순찰용 2D RBF GPR 예측 분산(sigma^2)을 계산한다."""
        m = len(query_pts)
        if m == 0:
            return np.zeros(0, dtype=np.float64)
        sf2 = self.gpr_sigma_f ** 2
        if not self.gpr_points:
            return np.full(m, sf2, dtype=np.float64)

        X = np.asarray(self.gpr_points, dtype=np.float64)
        n = len(X)
        inv_2l2 = 1.0 / (2.0 * (self.gpr_l ** 2))

        diff_xx = X[:, None, :] - X[None, :, :]
        sq_xx = np.sum(diff_xx ** 2, axis=-1)
        K = sf2 * np.exp(-sq_xx * inv_2l2) + ((self.gpr_sigma_n ** 2) + 1e-6) * np.eye(n)

        diff_qx = query_pts[:, None, :] - X[None, :, :]
        sq_qx = np.sum(diff_qx ** 2, axis=-1)
        K_star = sf2 * np.exp(-sq_qx * inv_2l2)

        try:
            L = np.linalg.cholesky(K)
            v = np.linalg.solve(L, K_star.T)
            var = sf2 - np.sum(v ** 2, axis=0)
        except np.linalg.LinAlgError:
            K_inv = np.linalg.pinv(K)
            var = sf2 - np.sum((K_star @ K_inv) * K_star, axis=1)

        return np.clip(var, 0.0, sf2)

    def _publish_plan_msg(self, world_path):
        """A* 월드 경로를 RViz2 `/plan` 토픽으로 발행한다."""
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

    # ==================================================================
    # 스마트 블랙리스트 (45초 자동 만료, 0.40m 반경)
    # ==================================================================
    def _prune_blacklist(self, now):
        """만료 시간이 지난 블랙리스트 항목을 제거한다."""
        self.blacklist = [
            (bx, by, ts) for (bx, by, ts) in self.blacklist
            if (now - ts) < self.blacklist_expire_sec
        ]

    def _add_blacklist(self, pt, now):
        """막힌 목표 좌표를 블랙리스트에 타임스탬프와 함께 등록한다."""
        if pt is None:
            return
        self.blacklist.append((float(pt[0]), float(pt[1]), now))

    def is_blacklisted(self, x, y):
        """후보 좌표가 유효한 블랙리스트 반경(0.40m) 안인지 확인한다."""
        for bx, by, _ in self.blacklist:
            if math.hypot(x - bx, y - by) < self.blacklist_radius:
                return True
        return False

    # ==================================================================
    # RViz2 시각화 (Phase 1·2: /gpr_markers, Phase 3: /coverage_markers)
    # ==================================================================
    def _clear_gpr_markers(self):
        """Phase 1·2 GPR 히트맵 마커를 지운다."""
        ma = MarkerArray()
        m = Marker()
        m.header.frame_id = self.map_frame
        m.action = Marker.DELETEALL
        ma.markers.append(m)
        self.gpr_marker_pub.publish(ma)

    def _publish_explore_gpr_markers(self, now_stamp):
        """Phase 1·2 탐색 중 미방문 GPR 분산 히트맵과 현재 A* 목표를 `/gpr_markers`에 표시한다."""
        ma = MarkerArray()

        hm = Marker()
        hm.header.frame_id = self.map_frame
        hm.header.stamp = now_stamp
        hm.ns = 'gpr_variance_heatmap'
        hm.id = 1001
        if self.gpr_viz_cache is not None and len(self.gpr_viz_cache[0]) > 0:
            pts, variances = self.gpr_viz_cache
            hm.type = Marker.CUBE_LIST
            hm.action = Marker.ADD
            hm.pose.orientation.w = 1.0
            hm.scale.x = 0.22
            hm.scale.y = 0.22
            hm.scale.z = 0.03
            hm.color.a = 1.0
            for (px, py), var in zip(pts, variances):
                v = float(var)
                if v < self.gpr_var_threshold:
                    continue
                norm = min(1.0, max(0.0, (v - self.gpr_var_threshold) / (1.0 - self.gpr_var_threshold + 1e-6)))
                hm.points.append(Point(x=float(px), y=float(py), z=0.03))
                hm.colors.append(ColorRGBA(
                    r=1.0,
                    g=float(0.65 * (1.0 - norm)),
                    b=0.10,
                    a=float(0.25 + 0.55 * norm),
                ))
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
        if self.target_point is not None:
            tm.type = Marker.SPHERE
            tm.action = Marker.ADD
            tm.pose.position.x = float(self.target_point[0])
            tm.pose.position.y = float(self.target_point[1])
            tm.pose.position.z = 0.16
            tm.pose.orientation.w = 1.0
            tm.scale.x = 0.24
            tm.scale.y = 0.24
            tm.scale.z = 0.24
            if self.phase == 'EXPLORE_FRONTIER':
                tm.color.r, tm.color.g, tm.color.b, tm.color.a = 0.10, 0.85, 1.0, 0.95
            else:
                tm.color.r, tm.color.g, tm.color.b, tm.color.a = 1.0, 0.60, 0.05, 0.95
        else:
            tm.action = Marker.DELETE
        ma.markers.append(tm)

        self.gpr_marker_pub.publish(ma)

    def _build_gp_field_marker(self, stamp):
        """가스 역추적 중 주변 자유 공간에 미확인(빨강)·확률 존재(노랑)·확인완료(회색) 점군을 생성한다."""
        m = Marker()
        m.header.frame_id = self.map_frame
        m.header.stamp = stamp
        m.ns = 'gp_belief_grid'
        m.id = 9994

        msg = self.latest_map_msg
        if msg is None or msg.info.resolution <= 0.0:
            m.action = Marker.DELETE
            return m

        res = msg.info.resolution
        w, h = msg.info.width, msg.info.height
        ox, oy = msg.info.origin.position.x, msg.info.origin.position.y
        grid = np.asarray(msg.data, dtype=np.int8).reshape((h, w))

        stride = max(1, int(round(self.gp_viz_grid_spacing / res)))
        cx_idx = int((self.robot_x - ox) / res)
        cy_idx = int((self.robot_y - oy) / res)
        r_cells = int(math.ceil(self.gp_viz_radius / res))

        x0 = max(0, ((cx_idx - r_cells) // stride) * stride)
        x1 = min(w, cx_idx + r_cells + 1)
        y0 = max(0, ((cy_idx - r_cells) // stride) * stride)
        y1 = min(h, cy_idx + r_cells + 1)

        if x0 >= x1 or y0 >= y1:
            m.action = Marker.DELETE
            return m

        sub = grid[y0:y1:stride, x0:x1:stride]
        sy, sx = np.where((sub >= 0) & (sub <= self.map_free_max_value))
        if len(sx) == 0:
            m.action = Marker.DELETE
            return m

        gx = x0 + sx * stride
        gy = y0 + sy * stride
        wx = ox + (gx + 0.5) * res
        wy = oy + (gy + 0.5) * res

        dists = np.hypot(wx - self.robot_x, wy - self.robot_y)
        mask = dists <= self.gp_viz_radius
        wx, wy = wx[mask], wy[mask]
        if len(wx) == 0:
            m.action = Marker.DELETE
            return m

        pts = np.stack([wx, wy], axis=-1)
        m.type = Marker.SPHERE_LIST
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = 0.09
        m.scale.y = 0.09
        m.scale.z = 0.04
        m.color.a = 1.0

        if self.gp_model is None:
            for px, py in pts:
                m.points.append(Point(x=float(px), y=float(py), z=0.05))
                m.colors.append(ColorRGBA(r=0.95, g=0.15, b=0.15, a=0.80))
        else:
            mean_ppm, std_ppm = self._gp_predict_batch(pts)
            baseline = self.gp_model['baseline']
            excess = np.maximum(0.0, mean_ppm - baseline)
            trigger_span = (
                max(float(self.gas_co2_stop_threshold - baseline), 50.0)
                if self.gas_co2_stop_threshold is not None else 150.0
            )
            peak_excess = max(trigger_span, float(np.max(excess)) if len(excess) > 0 else trigger_span)
            prob_scores = excess / peak_excess
            uncert_ratios = std_ppm / self.gp_signal_std

            for (px, py), p_score, u_ratio in zip(pts, prob_scores, uncert_ratios):
                m.points.append(Point(x=float(px), y=float(py), z=0.05))
                if p_score >= self.gp_viz_prob_threshold:
                    intensity = min(
                        1.0,
                        max(0.0, (p_score - self.gp_viz_prob_threshold) / (1.0 - self.gp_viz_prob_threshold + 1e-6)),
                    )
                    m.colors.append(ColorRGBA(
                        r=1.0,
                        g=float(0.95 - 0.25 * intensity),
                        b=0.05,
                        a=float(0.75 + 0.20 * intensity),
                    ))
                elif u_ratio >= self.gp_viz_uncertainty_ratio:
                    m.colors.append(ColorRGBA(r=0.95, g=0.15, b=0.15, a=0.80))
                else:
                    m.colors.append(ColorRGBA(r=0.65, g=0.72, b=0.78, a=0.30))

        return m

    def publish_markers(self):
        """상태에 따라 Phase 1·2 히트맵(/gpr_markers) 또는 Phase 3 GP 마커(/coverage_markers)를 자동 전환 발행한다."""
        now = self.get_clock().now().to_msg()

        if self.gas_state == 'INITIALIZING':
            if self.gp_viz_active:
                self.clear_all_markers()
                self.gp_viz_active = False
            if self.explore_viz_active:
                self._clear_gpr_markers()
                self.explore_viz_active = False
            return

        if self.gas_state == 'EXPLORING':
            if self.gp_viz_active:
                self.clear_all_markers()
                self.gp_viz_active = False
            self.explore_viz_active = True
            self._publish_explore_gpr_markers(now)
            return

        if self.explore_viz_active:
            self._clear_gpr_markers()
            self.explore_viz_active = False

        self.gp_viz_active = True
        marker_array = MarkerArray()

        marker_array.markers.append(self._build_gp_field_marker(now))

        tm = Marker()
        tm.header.frame_id = self.map_frame
        tm.header.stamp = now
        tm.ns = 'current_target'
        tm.id = 9999
        show_target = (
            self.target_point is not None
            and self.gas_state in (
                'PROBE_BACKTRACK', 'PROBE_TURNING', 'PROBE_MOVING', 'PROBE_APPROACH'
            )
        )
        if show_target:
            tm.type = Marker.SPHERE
            tm.action = Marker.ADD
            tm.pose.position.x = float(self.target_point[0])
            tm.pose.position.y = float(self.target_point[1])
            tm.pose.position.z = 0.16
            tm.pose.orientation.w = 1.0
            tm.scale.x = 0.28
            tm.scale.y = 0.28
            tm.scale.z = 0.28
            tm.color.r = 0.05
            tm.color.g = 0.95
            tm.color.b = 0.20
            tm.color.a = 0.98
        else:
            tm.action = Marker.DELETE
        marker_array.markers.append(tm)

        bt = Marker()
        bt.header.frame_id = self.map_frame
        bt.header.stamp = now
        bt.ns = 'backtrack_path'
        bt.id = 9998
        if self.gas_backtrack_waypoints:
            bt.type = Marker.LINE_STRIP
            bt.action = Marker.ADD
            bt.scale.x = 0.05
            bt.color.r = 0.0
            bt.color.g = 0.85
            bt.color.b = 1.0
            bt.color.a = 0.9
            bt.points.append(Point(x=float(self.robot_x), y=float(self.robot_y), z=0.08))
            for wx, wy in self.gas_backtrack_waypoints:
                bt.points.append(Point(x=float(wx), y=float(wy), z=0.08))
        else:
            bt.action = Marker.DELETE
        marker_array.markers.append(bt)

        sm = Marker()
        sm.header.frame_id = self.map_frame
        sm.header.stamp = now
        sm.ns = 'gp_sample_points'
        sm.id = 9997
        if self.gas_probe_history:
            sm.type = Marker.CUBE_LIST
            sm.action = Marker.ADD
            sm.pose.orientation.w = 1.0
            sm.scale.x = 0.14
            sm.scale.y = 0.14
            sm.scale.z = 0.14
            sm.color.r = 0.10
            sm.color.g = 0.45
            sm.color.b = 1.0
            sm.color.a = 0.95
            for item in self.gas_probe_history:
                px, py = item['position']
                sm.points.append(Point(x=float(px), y=float(py), z=0.11))
        else:
            sm.action = Marker.DELETE
        marker_array.markers.append(sm)

        pm = Marker()
        pm.header.frame_id = self.map_frame
        pm.header.stamp = now
        pm.ns = 'gp_predicted_peak'
        pm.id = 9995
        if self.gp_predicted_peak is not None:
            pm.type = Marker.SPHERE
            pm.action = Marker.ADD
            pm.pose.position.x = float(self.gp_predicted_peak[0])
            pm.pose.position.y = float(self.gp_predicted_peak[1])
            pm.pose.position.z = 0.22
            pm.pose.orientation.w = 1.0
            pm.scale.x = 0.20
            pm.scale.y = 0.20
            pm.scale.z = 0.20
            pm.color.r = 0.75
            pm.color.g = 0.15
            pm.color.b = 1.0
            pm.color.a = 0.95
        else:
            pm.action = Marker.DELETE
        marker_array.markers.append(pm)

        self.marker_pub.publish(marker_array)

    def clear_all_markers(self):
        """Phase 3 마커(/coverage_markers)를 삭제한다."""
        marker_array = MarkerArray()
        m = Marker()
        m.header.frame_id = self.map_frame
        m.action = Marker.DELETEALL
        marker_array.markers.append(m)
        self.marker_pub.publish(marker_array)

    # ==================================================================
    # Phase 3: 역순 복귀, GP + 해석적 공간 Gradient, 안전 필터 (팀원 로직)
    # ==================================================================
    def _build_backtrack_waypoints(self, hit_time):
        """감지 시점(hit_time) 기준 lag_sec 전 위치까지 지나온 궤적을 역순 경유점으로 추출한다."""
        if self.gas_sensor_lag_sec <= 0.0 or not self.odom_history:
            return []

        target_time = hit_time - self.gas_sensor_lag_sec
        history = list(self.odom_history)

        start_idx = 0
        for idx in range(len(history) - 1, -1, -1):
            if history[idx][0] <= target_time:
                start_idx = idx
                break

        segment = history[start_idx:]
        if not segment:
            return []

        goal_x, goal_y = segment[0][1], segment[0][2]
        if math.hypot(goal_x - self.robot_x, goal_y - self.robot_y) < self.gas_backtrack_min_distance:
            return []

        waypoints = []
        last_x, last_y = self.robot_x, self.robot_y
        for _, px, py in reversed(segment):
            if math.hypot(px - last_x, py - last_y) >= self.gas_backtrack_waypoint_spacing:
                waypoints.append((px, py))
                last_x, last_y = px, py

        if not waypoints:
            waypoints.append((goal_x, goal_y))
        elif math.hypot(waypoints[-1][0] - goal_x, waypoints[-1][1] - goal_y) < self.gas_backtrack_waypoint_tolerance:
            waypoints[-1] = (goal_x, goal_y)
        else:
            waypoints.append((goal_x, goal_y))

        return waypoints

    def _compute_move_timeout(self, path_distance):
        """이동 거리에 비례해 타임아웃을 계산한다."""
        effective_speed = max(self.gas_probe_max_speed * 0.65, self.gas_probe_min_speed)
        estimated_sec = (path_distance / effective_speed) + 15.0
        return max(self.gas_probe_move_timeout_sec, estimated_sec)

    def _fit_gaussian_process(self):
        """누적된 정지 측정 이력(gas_probe_history)으로 2D RBF GP 사후 모델을 학습한다."""
        n = len(self.gas_probe_history)
        if n == 0:
            self.gp_model = None
            return None

        baseline = float(self.gas_baseline) if self.gas_baseline is not None else 0.0
        X = np.array([item['position'] for item in self.gas_probe_history], dtype=np.float64)
        y = np.array(
            [item['median_co2'] - baseline for item in self.gas_probe_history],
            dtype=np.float64,
        )
        noise_vars = np.array([
            max(self.gp_noise_std ** 2, float(item.get('std_co2', 0.0)) ** 2 + (0.5 * self.gp_noise_std) ** 2)
            for item in self.gas_probe_history
        ], dtype=np.float64)

        diff = X[:, None, :] - X[None, :, :]
        sq_dist = np.sum(diff ** 2, axis=-1)
        sf2 = self.gp_signal_std ** 2
        inv_2l2 = 1.0 / (2.0 * (self.gp_length_scale ** 2))
        K = sf2 * np.exp(-sq_dist * inv_2l2)
        K_noisy = K + np.diag(noise_vars)

        try:
            L = np.linalg.cholesky(K_noisy + 1e-6 * np.eye(n))
            alpha = np.linalg.solve(L.T, np.linalg.solve(L, y))
        except np.linalg.LinAlgError:
            L = None
            alpha = np.linalg.pinv(K_noisy + 1e-4 * np.eye(n)) @ y

        self.gp_model = {
            'X': X,
            'y': y,
            'alpha': alpha,
            'L': L,
            'K_noisy': K_noisy,
            'sf2': sf2,
            'l2': self.gp_length_scale ** 2,
            'baseline': baseline,
        }
        return self.gp_model

    def _gp_predict_batch(self, query_pts):
        """후보 좌표 배열 query_pts (M, 2)에서 GP 예측 평균(ppm)과 표준편차(ppm)를 계산한다."""
        model = self.gp_model
        if model is None or len(query_pts) == 0:
            return np.zeros(len(query_pts)), np.full(len(query_pts), self.gp_signal_std)

        X = model['X']
        diff = query_pts[:, None, :] - X[None, :, :]
        sq_dist = np.sum(diff ** 2, axis=-1)
        K_star = model['sf2'] * np.exp(-sq_dist / (2.0 * model['l2']))

        mean_excess = K_star @ model['alpha']
        mean_ppm = mean_excess + model['baseline']

        if model['L'] is not None:
            v = np.linalg.solve(model['L'], K_star.T)
            var = model['sf2'] - np.sum(v ** 2, axis=0)
        else:
            K_inv = np.linalg.pinv(model['K_noisy'])
            var = model['sf2'] - np.sum((K_star @ K_inv) * K_star, axis=1)

        std = np.sqrt(np.maximum(var, 1e-6))
        return mean_ppm, std

    def _gp_gradient_at(self, pt):
        """임의 위치 pt=(x, y)에서 GP 사후 평균의 해석적 공간 기울기 ∇μ(pt) [ppm/m]를 반환한다."""
        model = self.gp_model
        if model is None:
            return np.zeros(2, dtype=np.float64)

        p = np.asarray(pt, dtype=np.float64)
        diff = p[None, :] - model['X']
        sq_dist = np.sum(diff ** 2, axis=1)
        k_vec = model['sf2'] * np.exp(-sq_dist / (2.0 * model['l2']))
        weights = -(model['alpha'] * k_vec) / model['l2']
        grad = np.sum(weights[:, None] * diff, axis=0)
        return grad

    def _compute_source_facing_yaw(self):
        """주변 조밀 GP 격자 피크(장애물 위 포함)와 해석적 기울기로 카메라 정면 정렬 각도를 산출한다."""
        if self.gp_model is not None and len(self.gas_probe_history) >= 2:
            r = self.gas_align_grid_radius
            xs = np.linspace(self.robot_x - r, self.robot_x + r, 31)
            ys = np.linspace(self.robot_y - r, self.robot_y + r, 31)
            gx, gy = np.meshgrid(xs, ys)
            pts = np.stack([gx.ravel(), gy.ravel()], axis=-1)
            mean_ppm, _ = self._gp_predict_batch(pts)
            peak_idx = int(np.argmax(mean_ppm))
            peak_xy = (float(pts[peak_idx, 0]), float(pts[peak_idx, 1]))
            self.gp_predicted_peak = peak_xy

            dx = peak_xy[0] - self.robot_x
            dy = peak_xy[1] - self.robot_y
            if math.hypot(dx, dy) > 0.10:
                return math.atan2(dy, dx), f'GP 조밀 피크({peak_xy[0]:.2f}, {peak_xy[1]:.2f})'

            grad = self._gp_gradient_at((self.robot_x, self.robot_y))
            if float(np.linalg.norm(grad)) > 1e-4:
                return math.atan2(float(grad[1]), float(grad[0])), 'GP 공간 기울기'

            lowest = min(self.gas_probe_history, key=lambda item: item['median_co2'])
            lx, ly = lowest['position']
            dx_l = self.robot_x - lx
            dy_l = self.robot_y - ly
            if math.hypot(dx_l, dy_l) > 0.10:
                return math.atan2(dy_l, dx_l), '농도 상승 벡터'

        return self.robot_yaw, '현재 자세 유지'

    # ------------------------------------------------------------------
    # 라이다 필터링 (차체 반사 0.22m 무시 + 노이즈 빔 제거)
    # ------------------------------------------------------------------
    def _get_robust_min(self, arr):
        """Phase 3용: 차체 반사 하한과 1~2개 단일 노이즈 빔을 제외한 견고한 최소 거리를 반환한다."""
        valid = [
            r for r in arr
            if not math.isnan(r) and not math.isinf(r) and r > self.scan_min_valid_range
        ]
        if not valid:
            return 10.0
        valid.sort()
        return valid[min(2, len(valid) - 1)]

    def _get_filtered_min(self, arr):
        """Phase 1·2용: 1번째 튀는 노이즈 빔을 버리고 2~4번째 근접 빔 평균을 반환한다."""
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

    def _extract_sector_ranges(self, msg, center_deg, half_width_deg):
        """라이다 angle_min/angle_increment 기준으로 지정 각도 구간의 빔 리스트를 추출한다."""
        n = len(msg.ranges)
        if n == 0 or msg.angle_increment <= 0.0:
            return []
        c_rad = math.radians(center_deg)
        hw_rad = math.radians(half_width_deg)
        if msg.angle_min >= 0.0 and c_rad < 0.0:
            c_rad += 2.0 * math.pi

        idx_start = int(round((c_rad - hw_rad - msg.angle_min) / msg.angle_increment))
        idx_end = int(round((c_rad + hw_rad - msg.angle_min) / msg.angle_increment)) + 1

        if msg.angle_min <= -math.pi + 0.05 and (idx_start < 0 or idx_end > n):
            return [msg.ranges[i % n] for i in range(idx_start, idx_end)]
        if msg.angle_min >= 0.0 and (idx_start < 0 or idx_end > n):
            return [msg.ranges[i % n] for i in range(idx_start, idx_end)]
        return list(msg.ranges[max(0, idx_start):min(n, idx_end)])

    def _get_sector_dist(self, msg, center_deg, half_width_deg, explore_filter=False):
        """지정 각도 구간의 노이즈 필터링된 최소 거리를 반환한다."""
        subset = self._extract_sector_ranges(msg, center_deg, half_width_deg)
        if explore_filter:
            return self._get_filtered_min(subset)
        return self._get_robust_min(subset)

    def _is_point_safe_on_map(self, wx, wy, clearance=None):
        """/map 점유 격자 기준으로 후보 좌표가 자유 공간이며 장애물에서 떨어져 있는지 확인한다."""
        msg = self.latest_map_msg
        if msg is None:
            return True

        res = msg.info.resolution
        if res <= 0.0:
            return True
        w, h = msg.info.width, msg.info.height
        ox, oy = msg.info.origin.position.x, msg.info.origin.position.y

        gx = int((wx - ox) / res)
        gy = int((wy - oy) / res)
        if gx < 0 or gx >= w or gy < 0 or gy >= h:
            return False

        grid = np.asarray(msg.data, dtype=np.int8).reshape((h, w))
        cell_val = int(grid[gy, gx])
        if cell_val < 0 or cell_val > self.map_free_max_value:
            return False

        check_clearance = self.gp_obstacle_clearance if clearance is None else float(clearance)
        if check_clearance <= 0.0:
            return True

        margin = max(1, int(math.ceil(check_clearance / res)))
        x0 = max(0, gx - margin)
        x1 = min(w, gx + margin + 1)
        y0 = max(0, gy - margin)
        y1 = min(h, gy + margin + 1)
        patch = grid[y0:y1, x0:x1]
        if np.any(patch >= 65):
            return False

        return True

    def _is_path_clear_on_map(self, x0, y0, x1, y1, end_clearance=None):
        """현재 위치에서 목표 지점까지의 직선 경로와 최종 도착점이 모두 안전한지 확인한다."""
        final_clr = self.gp_obstacle_clearance if end_clearance is None else float(end_clearance)
        if not self._is_point_safe_on_map(x1, y1, clearance=final_clr):
            return False

        dist = math.hypot(x1 - x0, y1 - y0)
        steps = max(2, int(math.ceil(dist / 0.08)))
        mid_clearance = min(final_clr, 0.18)
        for i in range(1, steps):
            t = i / steps
            px = x0 + t * (x1 - x0)
            py = y0 + t * (y1 - y0)
            clr = 0.0 if (t * dist) < 0.14 else mid_clearance
            if not self._is_point_safe_on_map(px, py, clearance=clr):
                return False
        return True

    def _is_direction_clear_on_scan(self, target_yaw, required_dist, require_in_fov=False):
        """최신 /scan 기준 target_yaw 방향(±20도 부채꼴)에 required_dist 이상 여유가 있는지 확인한다."""
        msg = self.latest_scan_msg
        if msg is None or not msg.ranges or msg.angle_increment <= 0.0:
            return not require_in_fov

        rel_yaw = self._normalize_angle(target_yaw - self.robot_yaw)
        if msg.angle_min >= 0.0 and rel_yaw < 0.0:
            rel_yaw += 2.0 * math.pi

        if rel_yaw < msg.angle_min or rel_yaw > msg.angle_max:
            return not require_in_fov

        center_idx = int(round((rel_yaw - msg.angle_min) / msg.angle_increment))
        half_win = max(1, int(math.radians(20.0) / msg.angle_increment))
        start = max(0, center_idx - half_win)
        end = min(len(msg.ranges), center_idx + half_win + 1)
        return self._get_robust_min(msg.ranges[start:end]) >= required_dist

    def _is_probe_target_blocked(self, x, y):
        """이번 탐색 중 전진 장애물로 실패했던 목표 인근인지 확인한다."""
        return any(math.hypot(x - bx, y - by) < 0.22 for bx, by in self.gas_probe_blocked_targets)

    def _filter_gp_candidates(
        self, anchors, radii, min_sep, map_clearance, scan_margin, use_map=True
    ):
        """주어진 필터 강도로 안전 GP 후보점 목록과 탈락 사유 통계를 반환한다."""
        angles = np.linspace(0.0, 2.0 * math.pi, self.gp_candidate_angles_deg, endpoint=False)
        sampled_pts = [item['position'] for item in self.gas_probe_history]

        safe_candidates = []
        stats = {'total': 0, 'sep': 0, 'blocked': 0, 'map_fail': 0, 'scan_fail': 0}

        for anchor in anchors:
            for radius in radii:
                for theta in angles:
                    cx = float(anchor[0] + radius * math.cos(theta))
                    cy = float(anchor[1] + radius * math.sin(theta))
                    stats['total'] += 1

                    cand_dist = math.hypot(cx - self.robot_x, cy - self.robot_y)
                    if cand_dist < min_sep:
                        stats['sep'] += 1
                        continue
                    if any(math.hypot(cx - sx, cy - sy) < min_sep for sx, sy in sampled_pts):
                        stats['sep'] += 1
                        continue
                    if self._is_probe_target_blocked(cx, cy):
                        stats['blocked'] += 1
                        continue
                    if use_map and not self._is_path_clear_on_map(
                        self.robot_x, self.robot_y, cx, cy, end_clearance=map_clearance
                    ):
                        stats['map_fail'] += 1
                        continue

                    cand_heading = math.atan2(cy - self.robot_y, cx - self.robot_x)
                    if not self._is_direction_clear_on_scan(
                        cand_heading,
                        cand_dist + scan_margin,
                        require_in_fov=(not use_map),
                    ):
                        stats['scan_fail'] += 1
                        continue

                    safe_candidates.append((cx, cy))

        return safe_candidates, stats

    def _select_next_gp_target(self):
        """GP 예측 농도·신뢰도(불확실성)·공간 Gradient와 3단계 완화 필터로 다음 목표를 고른다."""
        model = self._fit_gaussian_process()
        if model is None:
            return None

        n_samples = len(self.gas_probe_history)
        curr_pos = np.array([self.robot_x, self.robot_y], dtype=np.float64)

        anchors = [curr_pos]
        if self.gas_probe_best_position is not None:
            best_pos = np.array(self.gas_probe_best_position, dtype=np.float64)
            if np.linalg.norm(best_pos - curr_pos) > 0.10:
                anchors.append(best_pos)

        filter_stage = '기본'
        safe_candidates, stats1 = self._filter_gp_candidates(
            anchors=anchors,
            radii=self.gp_step_radii,
            min_sep=self.gp_min_sample_separation,
            map_clearance=self.gp_obstacle_clearance,
            scan_margin=self.gas_probe_move_clearance,
            use_map=True,
        )

        if not safe_candidates:
            self.get_logger().warning(
                f'[GP 1차 후보 전멸] total={stats1["total"]}, sep={stats1["sep"]}, '
                f'blocked={stats1["blocked"]}, map_fail={stats1["map_fail"]}, '
                f'scan_fail={stats1["scan_fail"]} -> 2차 완화 조건 재탐색'
            )
            filter_stage = '완화(2차)'
            relaxed_radii = [0.20, 0.32, 0.45]
            safe_candidates, stats2 = self._filter_gp_candidates(
                anchors=anchors,
                radii=relaxed_radii,
                min_sep=min(self.gp_min_sample_separation, 0.12),
                map_clearance=min(self.gp_obstacle_clearance, 0.18),
                scan_margin=min(self.gas_probe_move_clearance, 0.18),
                use_map=True,
            )

            if not safe_candidates:
                self.get_logger().warning(
                    f'[GP 2차 후보 전멸] total={stats2["total"]}, sep={stats2["sep"]}, '
                    f'blocked={stats2["blocked"]}, map_fail={stats2["map_fail"]}, '
                    f'scan_fail={stats2["scan_fail"]} -> /scan 단독 안전 후보 재탐색'
                )
                filter_stage = '라이다단독(3차)'
                safe_candidates, stats3 = self._filter_gp_candidates(
                    anchors=[curr_pos],
                    radii=[0.22, 0.35],
                    min_sep=min(self.gp_min_sample_separation, 0.12),
                    map_clearance=0.0,
                    scan_margin=self.gas_probe_move_clearance,
                    use_map=False,
                )
                if not safe_candidates:
                    self.get_logger().warning(
                        f'[GP 3차 후보도 전멸] total={stats3["total"]}, '
                        f'sep={stats3["sep"]}, blocked={stats3["blocked"]}, '
                        f'scan_fail={stats3["scan_fail"]}'
                    )
                    self.gp_last_candidates = []
                    return None

        cand_arr = np.asarray(safe_candidates, dtype=np.float64)
        mean_ppm, std_ppm = self._gp_predict_batch(cand_arr)

        max_moves = max(1, self.gas_total_measurements - 1)
        progress = min(1.0, max(0.0, (n_samples - 2) / max(1, max_moves - 2)))
        beta = self.gp_beta_initial * (1.0 - progress) + self.gp_beta_final * progress

        grad_curr = self._gp_gradient_at(curr_pos)
        grad_norm = float(np.linalg.norm(grad_curr))
        grad_unit = (grad_curr / grad_norm) if grad_norm > 1e-6 else np.zeros(2)

        step_vecs = cand_arr - curr_pos[None, :]
        step_dists = np.linalg.norm(step_vecs, axis=1)
        step_units = step_vecs / np.maximum(step_dists[:, None], 1e-6)
        grad_align = step_units @ grad_unit

        sampled_pts = [item['position'] for item in self.gas_probe_history]
        ortho_bonus = np.zeros(len(cand_arr), dtype=np.float64)
        if n_samples == 2:
            p1 = np.asarray(sampled_pts[0], dtype=np.float64)
            p2 = np.asarray(sampled_pts[1], dtype=np.float64)
            line_vec = p2 - p1
            line_len = float(np.linalg.norm(line_vec))
            if line_len > 1e-4:
                line_unit = line_vec / line_len
                perpendicularity = 1.0 - np.abs(step_units @ line_unit)
                ortho_bonus = 0.35 * self.gp_signal_std * perpendicularity

        scores = mean_ppm + (beta * std_ppm) + (self.gp_gradient_weight * grad_align) + ortho_bonus

        best_idx = int(np.argmax(scores))
        peak_idx = int(np.argmax(mean_ppm))
        self.gp_predicted_peak = (float(cand_arr[peak_idx, 0]), float(cand_arr[peak_idx, 1]))
        self.gp_last_candidates = [
            (float(cand_arr[i, 0]), float(cand_arr[i, 1]), float(scores[i]))
            for i in range(len(cand_arr))
        ]

        chosen = (float(cand_arr[best_idx, 0]), float(cand_arr[best_idx, 1]))
        self.get_logger().warning(
            f'[GP 의사결정 #{n_samples + 1} | {filter_stage}({len(safe_candidates)}개)] '
            f'beta={beta:.2f}, |grad|={grad_norm:.1f} ppm/m | '
            f'선택 목표=({chosen[0]:.2f}, {chosen[1]:.2f}), '
            f'예측농도={mean_ppm[best_idx]:.0f}±{std_ppm[best_idx]:.0f} ppm, '
            f'추정피크=({self.gp_predicted_peak[0]:.2f}, {self.gp_predicted_peak[1]:.2f})'
        )
        return chosen

    # ==================================================================
    # 가스 임계값·CO2 콜백 및 Phase 3 상태 전이
    # ==================================================================
    def threshold_cb(self, msg):
        """characterization 노드가 발행한 기준선과 임계값을 받아 탐색을 시작한다."""
        if len(msg.data) < 3:
            self.get_logger().warning('임계값 메시지 길이가 부족합니다 (3개 값 필요).')
            return

        baseline = float(msg.data[0])
        stop_th = int(round(msg.data[1]))
        release_th = int(round(msg.data[2]))

        if not 0 <= release_th < stop_th:
            self.get_logger().warning(
                f'유효하지 않은 임계값 무시: stop={stop_th}, release={release_th}'
            )
            return

        self.gas_baseline = baseline
        self.gas_co2_stop_threshold = stop_th
        self.gas_co2_release_threshold = release_th

        if self.gas_state == 'INITIALIZING':
            self.gas_state = 'EXPLORING'
            self.get_logger().warning('================================================================')
            self.get_logger().warning(f'>>> SCD30 임계값 수신 완료! 기준 농도: {baseline:.0f} ppm')
            self.get_logger().warning(
                f'>>> 정지 임계값: {stop_th} ppm / 해제 임계값: {release_th} ppm'
            )
            self.get_logger().warning('>>> 이제 A* + Cost-aware GPR 자율 탐색을 시작합니다! <<<')
            self.get_logger().warning('================================================================')
        else:
            self.get_logger().info(
                f'SCD30 임계값 갱신: stop={stop_th} ppm, release={release_th} ppm'
            )

    def gas_co2_cb(self, msg):
        """CO2 ppm 입력으로 일시 감지/지속 감지를 나누고 정지 측정을 진행한다."""
        co2_value = int(msg.data)

        if self.gas_state == 'INITIALIZING':
            return
        if self.gas_co2_stop_threshold is None or self.gas_co2_release_threshold is None:
            return

        if self.gas_state == 'EXPLORING':
            if co2_value < self.gas_co2_stop_threshold:
                return
            hit_time = time.monotonic()
            self.gas_backtrack_waypoints = self._build_backtrack_waypoints(hit_time)
            self.gas_state = 'CONFIRMING'
            self.gas_high_count = 0
            self.gas_low_count = 0
            self.gas_confirm_readings.clear()
            self._clear_motion_state()
            self.cmd_pub.publish(Twist())
            self.get_logger().warning(
                f'SCD30 CO2 {co2_value} >= {self.gas_co2_stop_threshold}; '
                f'stopped for confirmation (phase={self.phase}, '
                f'backtrack waypoints={len(self.gas_backtrack_waypoints)})'
            )

        if self.gas_state == 'CONFIRMING':
            self.cmd_pub.publish(Twist())
            if co2_value >= self.gas_co2_stop_threshold:
                self.gas_high_count += 1
                self.gas_low_count = 0
                self.gas_confirm_readings.append(co2_value)
                self.gas_confirm_readings = self.gas_confirm_readings[-self.gas_confirm_samples:]
                if self.gas_high_count >= self.gas_confirm_samples:
                    self._begin_adaptive_search()
            elif co2_value <= self.gas_co2_release_threshold:
                self.gas_low_count += 1
                self.gas_high_count = 0
                self.gas_confirm_readings.clear()
                if self.gas_low_count >= self.gas_confirm_samples:
                    self.gas_state = 'EXPLORING'
                    self.gas_low_count = 0
                    self.gas_backtrack_waypoints.clear()
                    self.target_point = None
                    self.current_path = []
                    self.last_map_plan_time = 0.0
                    self.stuck_check_time = None
                    self.get_logger().info(
                        f'SCD30 CO2 returned below release threshold; '
                        f'resuming {self.phase}'
                    )
            else:
                self.gas_high_count = 0
                self.gas_low_count = 0
                self.gas_confirm_readings.clear()
            return

        if self.gas_state == 'PROBE_SETTLING':
            if time.monotonic() - self.gas_probe_settle_started < self.gas_probe_settle_sec:
                return
            self.gas_state = 'PROBE_SAMPLING'
            self.gas_probe_readings.clear()

        if self.gas_state == 'PROBE_SAMPLING':
            self.gas_probe_readings.append((co2_value, time.monotonic()))
            if len(self.gas_probe_readings) >= self.gas_probe_sample_count:
                self._process_probe_sample()

    def _clear_motion_state(self):
        """가스 확인·정지 전에 예약된 주행 경로 및 복구 동작을 모두 취소한다."""
        self.current_path = []
        self.recovery_steps = 0
        self.recovery_turn_steps = 0
        self.prev_angular_z = 0.0
        self.stuck_check_time = None
        self.gas_probe_obstacle_hits = 0
        self.gas_probe_escape_steps = 0
        self._publish_plan_msg([])

    def _reset_probe_recovery_for_new_step(self):
        """새로운 측정 목표 이동 시작 시 장애물 복구 카운터를 초기화한다."""
        self.gas_probe_obstacle_hits = 0
        self.gas_probe_escape_steps = 0
        self.gas_probe_escape_attempts = 0
        self.gas_probe_replan_count = 0

    def _begin_adaptive_search(self):
        """감지 위치를 기준점으로 기록하고 1번째 정지 샘플 측정을 준비한다."""
        self.cmd_pub.publish(Twist())
        self.target_point = None
        self.current_path = []
        self.probe_approach_waypoints.clear()
        self.get_logger().warning('================================================================')
        self.get_logger().warning(
            f'>>> SCD30 가스 농도 임계값 초과! GP+Gradient 역추적을 시작합니다 '
            f'(총 {self.gas_total_measurements}회 측정). <<<'
        )
        self.get_logger().warning(
            f'>>> [1/{self.gas_total_measurements}번째 위치] 정지 측정 대기 '
            f'({self.gas_probe_settle_sec:.0f}초 안정화 + {self.gas_probe_sample_count}개 샘플) <<<'
        )
        self.get_logger().warning('================================================================')

        self.gas_probe_center_co2 = float(np.median(self.gas_confirm_readings))
        self.gas_probe_best_co2 = 0.0
        self.gas_probe_best_position = None
        self.gas_probe_last_move_heading = self.robot_yaw
        self.gas_probe_move_count = 0
        self.gas_probe_history.clear()
        self.gas_probe_readings.clear()
        self.gas_probe_blocked_targets.clear()
        self._reset_probe_recovery_for_new_step()
        self.gp_model = None
        self.gp_last_candidates = []
        self.gp_predicted_peak = None
        self.gas_state = 'PROBE_SETTLING'
        self.gas_probe_settle_started = time.monotonic()

    def _start_backtrack_move(self):
        """1번째 측정 후 지나온 경로를 역순 복귀하여 2번째 지점으로 이동한다."""
        if not self.gas_backtrack_waypoints:
            self._start_fallback_forward_move()
            return

        total_dist = 0.0
        prev_x, prev_y = self.robot_x, self.robot_y
        for wx, wy in self.gas_backtrack_waypoints:
            total_dist += math.hypot(wx - prev_x, wy - prev_y)
            prev_x, prev_y = wx, wy

        self._reset_probe_recovery_for_new_step()
        self.gas_probe_move_count += 1
        self.target_point = self.gas_backtrack_waypoints[0]
        self.gas_probe_last_move_heading = math.atan2(
            self.target_point[1] - self.robot_y,
            self.target_point[0] - self.robot_x,
        )
        self.gas_state = 'PROBE_BACKTRACK'
        timeout_sec = self._compute_move_timeout(total_dist)
        self.gas_probe_deadline = time.monotonic() + timeout_sec

        final_x, final_y = self.gas_backtrack_waypoints[-1]
        self.get_logger().info(
            f'>>> [2/{self.gas_total_measurements}번째 위치(약 {self.gas_sensor_lag_sec:.1f}초 전 지점)로 역순 복귀 시작] '
            f'경유점 {len(self.gas_backtrack_waypoints)}개, 총거리 {total_dist:.2f}m, '
            f'목표: ({final_x:.2f}, {final_y:.2f})'
        )

    def _start_fallback_forward_move(self):
        """역순 복귀 경로가 짧거나 막혔을 때 장애물이 없는 안전한 방향을 전방위에서 탐색해 이동한다."""
        offsets_deg = [0, 30, -30, 60, -60, 90, -90, 120, -120, 150, -150, 180]
        candidate_steps = []
        for s in (self.gp_fallback_step, 0.35, 0.20):
            if s > 0.0 and s not in candidate_steps:
                candidate_steps.append(s)

        for use_map in (True, False):
            for step in candidate_steps:
                for deg in offsets_deg:
                    heading = self._normalize_angle(self.robot_yaw + math.radians(deg))
                    tx = self.robot_x + step * math.cos(heading)
                    ty = self.robot_y + step * math.sin(heading)
                    if self._is_probe_target_blocked(tx, ty):
                        continue
                    if use_map and not self._is_path_clear_on_map(
                        self.robot_x, self.robot_y, tx, ty, end_clearance=min(self.gp_obstacle_clearance, 0.20)
                    ):
                        continue
                    if self._is_direction_clear_on_scan(
                        heading, step + self.gas_probe_move_clearance, require_in_fov=(not use_map)
                    ):
                        tag = f'안전 방향 탐색({deg:+d}도)' if use_map else f'라이다 안전 방향({deg:+d}도)'
                        self._start_move_to_target((tx, ty), label=tag)
                        return

        self.get_logger().warning(
            '사방이 장애물로 막혀 대체 이동을 건너뛰고 현재 최고 농도 위치에서 종료합니다.'
        )
        self._finish_adaptive_search()

    def _start_move_to_target(self, target_xy, label='GP 목표', reset_replan=True):
        """지정된 목표 좌표 target_xy=(x, y)로 정렬 및 이동을 시작한다."""
        self.target_point = (float(target_xy[0]), float(target_xy[1]))
        self.gas_probe_move_count += 1
        self.gas_probe_obstacle_hits = 0
        self.gas_probe_escape_steps = 0
        self.gas_probe_escape_attempts = 0
        if reset_replan:
            self.gas_probe_replan_count = 0

        dx = self.target_point[0] - self.robot_x
        dy = self.target_point[1] - self.robot_y
        dist = math.hypot(dx, dy)
        heading = math.atan2(dy, dx) if dist > 1e-4 else self.robot_yaw
        self.gas_probe_last_move_heading = heading
        self.gas_probe_target_yaw = heading

        yaw_error = self._normalize_angle(heading - self.robot_yaw)
        timeout_sec = self._compute_move_timeout(dist)
        self.gas_probe_deadline = time.monotonic() + timeout_sec

        if abs(yaw_error) > self.gas_probe_turn_tolerance:
            self.gas_state = 'PROBE_TURNING'
        else:
            self.gas_state = 'PROBE_MOVING'

        self.get_logger().info(
            f'>>> [{self.gas_probe_move_count + 1}/{self.gas_total_measurements}번째 위치({label})로 이동 시작] '
            f'목표: ({self.target_point[0]:.2f}, {self.target_point[1]:.2f}), 거리: {dist:.2f}m'
        )

    def _start_source_alignment(self, reached_best=True):
        """실측 최고 농도 지점 도달 후 추정 누출원 방향으로 카메라 정면을 회전 정렬한다."""
        self.gas_backtrack_waypoints.clear()
        self.probe_approach_waypoints.clear()
        self.target_point = None
        self._clear_motion_state()
        self.cmd_pub.publish(Twist())

        if not self.gas_align_source_enabled:
            self._finish_probe_approach(reached=reached_best)
            return

        target_yaw, basis = self._compute_source_facing_yaw()
        yaw_error = self._normalize_angle(target_yaw - self.robot_yaw)
        if abs(yaw_error) <= self.gas_probe_turn_tolerance:
            self.get_logger().warning(
                f'>>> 카메라가 이미 추정 누출원({basis}) 방향을 향하고 있습니다 '
                f'(오차 {math.degrees(yaw_error):+.1f}도). <<<'
            )
            self._finish_probe_approach(reached=reached_best)
            return

        self.gas_probe_target_yaw = target_yaw
        self.gas_probe_deadline = time.monotonic() + 10.0
        self.gas_state = 'PROBE_ALIGN_SOURCE'
        self.get_logger().warning(
            f'>>> [최종 카메라 정면 정렬] 기준={basis}, '
            f'회전 필요 각도={math.degrees(yaw_error):+.1f}도 <<<'
        )

    def _handle_probe_obstacle(self, reason, front_dist, left_dist, right_dist, is_rotation=False):
        """역추적 중 장애물 근접 시 소폭 후진 탈출 또는 안전 우회 재계획을 시도한다."""
        self.cmd_pub.publish(Twist())
        self.gas_probe_obstacle_hits = 0
        self.get_logger().warning(
            f'[역추적 장애물 감지] {reason} '
            f'(front={front_dist:.2f}m, left={left_dist:.2f}m, right={right_dist:.2f}m)'
        )

        if self.gas_probe_escape_attempts < 1:
            rear_yaw = self._normalize_angle(self.robot_yaw + math.pi)
            rx = self.robot_x + 0.16 * math.cos(rear_yaw)
            ry = self.robot_y + 0.16 * math.sin(rear_yaw)
            if (self._is_point_safe_on_map(rx, ry, clearance=0.15)
                    and self._is_direction_clear_on_scan(rear_yaw, 0.28)):
                self.gas_probe_escape_attempts += 1
                self.gas_probe_escape_steps = 8
                self.gas_probe_deadline += 3.0
                self.get_logger().warning(
                    '>>> 회전·이동 공간 확보를 위해 잠시 후진한 뒤 역추적을 재개합니다. <<<'
                )
                return

        if self.gas_state == 'PROBE_BACKTRACK':
            self.gas_backtrack_waypoints.clear()
            if not is_rotation and self.target_point is not None:
                self.gas_probe_blocked_targets.append(self.target_point)
            self.gas_probe_move_count = max(0, self.gas_probe_move_count - 1)
            self.get_logger().warning(
                '역순 복귀가 장애물로 막혀 전방위 안전 방향 대체 탐색으로 전환합니다.'
            )
            self._start_fallback_forward_move()
            return

        if self.gas_state in ('PROBE_TURNING', 'PROBE_MOVING'):
            if not is_rotation and self.target_point is not None:
                self.gas_probe_blocked_targets.append(self.target_point)
            self.gas_probe_move_count = max(0, self.gas_probe_move_count - 1)
            if self.gas_probe_replan_count < 2:
                self.gas_probe_replan_count += 1
                if len(self.gas_probe_history) <= 1:
                    self._start_fallback_forward_move()
                    return
                alt_target = self._select_next_gp_target()
                if alt_target is not None:
                    self._start_move_to_target(
                        alt_target,
                        label=f'GP 안전 우회 목표 #{self.gas_probe_replan_count}',
                        reset_replan=False,
                    )
                    return

            self.get_logger().warning(
                '대체 안전 경로가 없어 현재까지의 실측 최고 농도 위치로 수렴 종료합니다.'
            )
            self._finish_adaptive_search()
            return

        if self.gas_state == 'PROBE_APPROACH':
            self._start_source_alignment(reached_best=False)
            return

        self._stop_adaptive_search(
            f'{reason} (front={front_dist:.2f}m, left={left_dist:.2f}m, right={right_dist:.2f}m)'
        )

    def _process_probe_sample(self):
        """정지 샘플을 기록하고, 총 측정 횟수 전까지 역순 복귀 또는 GP+Gradient 이동을 실행한다."""
        readings = self.gas_probe_readings
        values = [value for value, _ in readings]
        stamps = [stamp for _, stamp in readings]
        median_co2 = float(np.median(values))
        std_co2 = float(np.std(values))
        elapsed = max(stamps[-1] - stamps[0], 1e-3)
        co2_rate = (values[-1] - values[0]) / elapsed
        position = (self.robot_x, self.robot_y)

        self.gas_probe_history.append({
            'position': position,
            'time': stamps[-1],
            'median_co2': median_co2,
            'std_co2': std_co2,
            'rate_co2_per_sec': co2_rate,
        })
        self._fit_gaussian_process()

        if self.gas_probe_best_position is None or median_co2 > self.gas_probe_best_co2:
            self.gas_probe_best_co2 = median_co2
            self.gas_probe_best_position = position

        measured_count = len(self.gas_probe_history)
        self.get_logger().warning(
            f'[{measured_count}/{self.gas_total_measurements}번째 위치 측정 완료] '
            f'median={median_co2:.0f} ppm (std={std_co2:.1f}, rate={co2_rate:.1f} ppm/s) '
            f'@ ({position[0]:.2f}, {position[1]:.2f})'
        )

        if measured_count >= self.gas_total_measurements:
            self._finish_adaptive_search()
            return

        if measured_count == 1:
            if self.gas_backtrack_waypoints:
                self._start_backtrack_move()
            else:
                self.get_logger().info(
                    '복귀할 과거 이동 경로가 짧아 2번째 위치는 장애물이 없는 안전 방향으로 이동합니다.'
                )
                self._start_fallback_forward_move()
            return

        next_target = self._select_next_gp_target()
        if next_target is not None:
            self._start_move_to_target(next_target, label='GP+Gradient 최적 지점')
        else:
            self.get_logger().warning(
                '주변 안전 후보점을 찾지 못해 현재 최고 농도 위치로 수렴 종료합니다.'
            )
            self._finish_adaptive_search()

    def _build_approach_waypoints(self, best_pos):
        """최종 복귀(PROBE_APPROACH) 시 직선 장애물이 있으면 A* 우회 경유점을 생성한다."""
        if self._is_path_clear_on_map(self.robot_x, self.robot_y, best_pos[0], best_pos[1]):
            return [best_pos]

        raw_path = self._plan_astar_world_path((self.robot_x, self.robot_y), best_pos, inflate_override=3)
        if not raw_path:
            return [best_pos]

        self._publish_plan_msg(raw_path)
        waypoints = []
        last_x, last_y = self.robot_x, self.robot_y
        for wx, wy in raw_path:
            if math.hypot(wx - last_x, wy - last_y) >= 0.25:
                waypoints.append((wx, wy))
                last_x, last_y = wx, wy

        if not waypoints:
            waypoints.append(best_pos)
        elif math.hypot(waypoints[-1][0] - best_pos[0], waypoints[-1][1] - best_pos[1]) < 0.15:
            waypoints[-1] = best_pos
        else:
            waypoints.append(best_pos)

        self.get_logger().info(
            f'[최종 복귀 A* 우회 경로 생성] 경유점 {len(waypoints)}개 -> '
            f'({best_pos[0]:.2f}, {best_pos[1]:.2f})'
        )
        return waypoints

    def _finish_adaptive_search(self):
        """측정을 마치면 실측 최고 농도 위치로 복귀한 뒤 카메라 정면 정렬 후 최종 정지한다."""
        self.gas_backtrack_waypoints.clear()
        if self.gas_probe_best_position is None:
            self._stop_adaptive_search('no valid probe position')
            return

        best_pos = self.gas_probe_best_position
        distance = math.hypot(best_pos[0] - self.robot_x, best_pos[1] - self.robot_y)
        self.get_logger().warning(
            f'총 {len(self.gas_probe_history)}회 측정 완료! '
            f'실측 최고 농도={self.gas_probe_best_co2:.0f} ppm '
            f'@ ({best_pos[0]:.2f}, {best_pos[1]:.2f})'
        )
        if distance <= self.gas_probe_arrival_tolerance:
            self._start_source_alignment(reached_best=True)
            return

        self._reset_probe_recovery_for_new_step()
        self.probe_approach_waypoints = self._build_approach_waypoints(best_pos)
        self.target_point = self.probe_approach_waypoints[0]

        total_dist = 0.0
        px, py = self.robot_x, self.robot_y
        for wx, wy in self.probe_approach_waypoints:
            total_dist += math.hypot(wx - px, wy - py)
            px, py = wx, wy

        self.gas_state = 'PROBE_APPROACH'
        self.gas_probe_deadline = time.monotonic() + self._compute_move_timeout(total_dist)

    def _stop_adaptive_search(self, reason):
        """이동/센서 상태가 유효하지 않으면 현재 위치에서 최종 정지한다."""
        self.gas_state = 'GAS_STOPPED'
        self.target_point = None
        self.gas_backtrack_waypoints.clear()
        self.probe_approach_waypoints.clear()
        self._clear_motion_state()
        self.cmd_pub.publish(Twist())
        self.get_logger().error(f'Adaptive search stopped: {reason}')

    def _finish_probe_approach(self, reached, align_note=''):
        """최종 누출원 추정 지점에 도착·정렬하거나 timeout이 되면 정지 상태를 유지한다."""
        self.gas_state = 'GAS_STOPPED'
        self.target_point = None
        self.gas_backtrack_waypoints.clear()
        self.probe_approach_waypoints.clear()
        self._clear_motion_state()
        self.cmd_pub.publish(Twist())
        suffix = f' ({align_note})' if align_note else ''
        if reached:
            self.get_logger().error(
                f'Reached the best-measured gas source position and aligned; staying stopped{suffix}'
            )
        else:
            self.get_logger().error(
                f'Could not reach the best-measured position before timeout; staying stopped{suffix}'
            )

    def _update_probe_motion(self):
        """Phase 3 자세 기준 목표 도착/경유점 전환/정면 정렬 완료/timeout을 처리한다."""
        now = time.monotonic()

        if self.gas_state == 'PROBE_BACKTRACK':
            if not self.gas_backtrack_waypoints or self.target_point is None:
                self._stop_adaptive_search('backtrack waypoint list became empty')
                return
            distance = math.hypot(
                self.target_point[0] - self.robot_x,
                self.target_point[1] - self.robot_y)
            is_final = (len(self.gas_backtrack_waypoints) == 1)
            tol = (
                self.gas_probe_arrival_tolerance if is_final
                else self.gas_backtrack_waypoint_tolerance
            )
            if distance <= tol:
                if not is_final:
                    prev_wp = self.gas_backtrack_waypoints.pop(0)
                    self.target_point = self.gas_backtrack_waypoints[0]
                    seg_dx = self.target_point[0] - prev_wp[0]
                    seg_dy = self.target_point[1] - prev_wp[1]
                    if math.hypot(seg_dx, seg_dy) > 1e-4:
                        self.gas_probe_last_move_heading = math.atan2(seg_dy, seg_dx)
                else:
                    self.gas_backtrack_waypoints.clear()
                    self.gas_state = 'PROBE_SETTLING'
                    self.gas_probe_settle_started = now
                    self.gas_probe_readings.clear()
                    self._clear_motion_state()
                    self.cmd_pub.publish(Twist())
                    self.get_logger().warning(
                        f'>>> [{len(self.gas_probe_history) + 1}/{self.gas_total_measurements}번째 위치(역순 복귀 지점) 도착] '
                        f'센서 안정화 및 데이터 수집 중 ({self.gas_probe_settle_sec:.0f}초 대기 + '
                        f'{self.gas_probe_sample_count}개 샘플)'
                    )
            elif now >= self.gas_probe_deadline:
                self._stop_adaptive_search('timed out backtracking to delayed sample point')
            return

        if self.gas_state == 'PROBE_MOVING':
            if self.target_point is None:
                return
            distance = math.hypot(
                self.target_point[0] - self.robot_x,
                self.target_point[1] - self.robot_y)
            if distance <= self.gas_probe_arrival_tolerance:
                self.gas_state = 'PROBE_SETTLING'
                self.gas_probe_settle_started = now
                self.gas_probe_readings.clear()
                self._clear_motion_state()
                self.cmd_pub.publish(Twist())
                self.get_logger().warning(
                    f'>>> [{len(self.gas_probe_history) + 1}/{self.gas_total_measurements}번째 위치 도착] '
                    f'센서 안정화 및 데이터 수집 중 ({self.gas_probe_settle_sec:.0f}초 대기 + '
                    f'{self.gas_probe_sample_count}개 샘플)'
                )
            elif now >= self.gas_probe_deadline:
                self._stop_adaptive_search('timed out moving to GP sample point')
        elif self.gas_state == 'PROBE_TURNING':
            yaw_error = self._normalize_angle(self.gas_probe_target_yaw - self.robot_yaw)
            if abs(yaw_error) <= self.gas_probe_turn_tolerance:
                self.cmd_pub.publish(Twist())
                self.gas_state = 'PROBE_MOVING'
            elif now >= self.gas_probe_deadline:
                self._stop_adaptive_search('timed out turning to GP target heading')
        elif self.gas_state == 'PROBE_APPROACH':
            if self.target_point is None:
                return
            distance = math.hypot(
                self.target_point[0] - self.robot_x,
                self.target_point[1] - self.robot_y)
            is_final = (len(self.probe_approach_waypoints) <= 1)
            tol = self.gas_probe_arrival_tolerance if is_final else 0.15
            if distance <= tol:
                if not is_final:
                    self.probe_approach_waypoints.pop(0)
                    self.target_point = self.probe_approach_waypoints[0]
                else:
                    self.probe_approach_waypoints.clear()
                    self._start_source_alignment(reached_best=True)
            elif now >= self.gas_probe_deadline:
                self._start_source_alignment(reached_best=False)
        elif self.gas_state == 'PROBE_ALIGN_SOURCE':
            yaw_error = self._normalize_angle(self.gas_probe_target_yaw - self.robot_yaw)
            if abs(yaw_error) <= self.gas_probe_turn_tolerance:
                self._finish_probe_approach(reached=True, align_note='카메라 정면 정렬 완료')
            elif now >= self.gas_probe_deadline:
                self._finish_probe_approach(reached=True, align_note='정렬 시간 초과로 현 각도 정지')

    # ==================================================================
    # ROS 2 센서·지도 콜백 및 20Hz A* Pure Pursuit 제어 루프
    # ==================================================================
    def odom_cb(self, msg):
        """`/odom` 자세를 TF로 `/map` 좌표계에 맞춰 갱신하고 궤적·GPR 방문 좌표를 기록한다."""
        ox = msg.pose.pose.position.x
        oy = msg.pose.pose.position.y
        oyaw = self._quat_to_yaw(msg.pose.pose.orientation)
        self.robot_x, self.robot_y, self.robot_yaw = self._transform_odom_to_map(
            ox, oy, oyaw, msg.header.frame_id, msg.child_frame_id
        )
        self.odom_received = True

        if self.gas_state == 'EXPLORING':
            now = time.monotonic()
            # 1. 팀원 역순 복귀용 최근 30초 궤적 버퍼
            if (not self.odom_history
                    or (now - self.odom_history[-1][0]) >= 0.1
                    or math.hypot(
                        self.robot_x - self.odom_history[-1][1],
                        self.robot_y - self.odom_history[-1][2]) >= 0.05):
                self.odom_history.append((now, self.robot_x, self.robot_y))
            cutoff = now - self.gas_odom_history_sec
            while len(self.odom_history) > 1 and self.odom_history[0][0] < cutoff:
                self.odom_history.popleft()

            # 2. Phase 2 커버리지 GPR 방문 좌표 누적 (모든 기존 점과 0.55m 이상 이격 시에만 추가)
            if not self.gpr_points or all(
                math.hypot(self.robot_x - px, self.robot_y - py) >= self.gpr_min_point_sep
                for px, py in self.gpr_points
            ):
                self.gpr_points.append((self.robot_x, self.robot_y))

        self._update_probe_motion()

    def map_cb(self, msg):
        """`/map`을 저장하고, `EXPLORING`일 때 BFS + Cost-aware GPR + A*로 목표와 경로를 갱신한다."""
        self.latest_map_msg = msg

        if self.gas_state != 'EXPLORING' or not self.odom_received:
            return

        now = time.monotonic()
        self._prune_blacklist(now)

        # 목표가 정상 유지 중이면 0.8초 쿨다운으로 CPU 부하 절감
        if self.target_point is not None:
            dist_euclid = math.hypot(
                self.target_point[0] - self.robot_x,
                self.target_point[1] - self.robot_y,
            )
            if dist_euclid < self.goal_arrival_tol:
                self.get_logger().info(f'목표 도달 완료! 다음 구역을 탐색합니다. ({self.phase})')
                self.target_point = None
                self.current_path = []
                self.astar_fail_count = 0
                self.best_target_dist = float('inf')
                self._publish_plan_msg([])
            elif (now - self.last_map_plan_time) < self.map_plan_cooldown:
                return

        self.last_map_plan_time = now

        w, h = msg.info.width, msg.info.height
        res = msg.info.resolution
        if res <= 0.0 or w == 0 or h == 0:
            return
        ox, oy = msg.info.origin.position.x, msg.info.origin.position.y
        grid = np.asarray(msg.data, dtype=np.int8).reshape((h, w))

        # Cartographer 빈 공간(0~45)과 확정 장애물(>=65) 분리
        free_mask = (grid >= 0) & (grid <= self.map_free_max_value)
        unknown_mask = (grid == -1)
        obstacle_mask = (grid >= 65)

        obs_inflated = self._dilate_mask(obstacle_mask, self.inflate_cells)
        safe_free = free_mask & (~obs_inflated)
        pen_mask = self._dilate_mask(obstacle_mask, self.penalty_cells)
        penalty_grid = np.where(pen_mask & (~obs_inflated), 2.2, 0.0).astype(np.float32)

        sx = int((self.robot_x - ox) / res)
        sy = int((self.robot_y - oy) / res)
        start_cell = (sx, sy)

        reachable, dist_grid = self._compute_reachable_mask(start_cell, safe_free, res)

        # Phase 1·2 공용: 도달 가능 공간의 GPR 분산 캐시 갱신 (0.6m 간격)
        stride = max(1, int(round(self.gpr_eval_spacing / res)))
        sub_reach = reachable[::stride, ::stride]
        ry, rx = np.where(sub_reach)
        if len(rx) > 0:
            eval_gx = rx * stride
            eval_gy = ry * stride
            eval_wx = ox + (eval_gx + 0.5) * res
            eval_wy = oy + (eval_gy + 0.5) * res
            eval_pts = np.stack([eval_wx, eval_wy], axis=-1)
            variances = self._compute_coverage_gpr_variance(eval_pts)
            self.gpr_viz_cache = (eval_pts, variances)
        else:
            eval_gx = np.array([], dtype=np.int32)
            eval_gy = np.array([], dtype=np.int32)
            eval_pts = np.zeros((0, 2), dtype=np.float64)
            variances = np.zeros(0, dtype=np.float64)
            self.gpr_viz_cache = None

        # 기존 목표 유지 중이면 BFS 실제 이동 거리 기반 진척도 검사 + A* 경로 재계산
        if self.target_point is not None:
            tgx = int((self.target_point[0] - ox) / res)
            tgy = int((self.target_point[1] - oy) / res)
            if 0 <= tgx < w and 0 <= tgy < h and math.isfinite(float(dist_grid[tgy, tgx])):
                curr_path_dist = float(dist_grid[tgy, tgx])
            else:
                curr_path_dist = math.hypot(
                    self.target_point[0] - self.robot_x,
                    self.target_point[1] - self.robot_y,
                )

            if curr_path_dist < self.best_target_dist - 0.25:
                self.best_target_dist = curr_path_dist
                self.last_progress_time = now

            if ((now - self.last_progress_time) > self.progress_timeout_sec
                    or (now - self.target_lock_time) > self.absolute_target_timeout_sec):
                self.get_logger().info(
                    f'[{self.phase}] 목표 진척 없음 -> 블랙리스트 등록 후 새 목표 탐색'
                )
                self._add_blacklist(self.target_point, now)
                self.target_point = None
                self.current_path = []
                self.astar_fail_count = 0
                self.best_target_dist = float('inf')
            else:
                cell_path = self._run_astar(start_cell, (tgx, tgy), safe_free, free_mask, penalty_grid)
                if cell_path:
                    self.astar_fail_count = 0
                    self.current_path = [
                        (ox + (cx + 0.5) * res, oy + (cy + 0.5) * res)
                        for cx, cy in cell_path
                    ]
                    self._publish_plan_msg(self.current_path)
                    return

                self.astar_fail_count += 1
                if self.astar_fail_count < 3:
                    return
                self.get_logger().info(
                    f'[{self.phase}] A* 경로 3회 연속 단절 -> 블랙리스트 등록'
                )
                self._add_blacklist(self.target_point, now)
                self.target_point = None
                self.current_path = []
                self.astar_fail_count = 0
                self.best_target_dist = float('inf')

        # --------------------------------------------------------------
        # 새 목표 선정: Phase 1 (프론티어) -> Phase 2 (Cost-aware GPR 순찰)
        # --------------------------------------------------------------
        candidates = []

        if self.phase == 'EXPLORE_FRONTIER':
            # Cartographer 경계 완충 띠(1픽셀)를 넘어 미탐색(-1)과 맞닿도록 2칸 확장
            adj_unknown = self._dilate_mask(unknown_mask, 2)
            frontier_mask = reachable & adj_unknown
            fy, fx = np.where(frontier_mask)

            if len(fx) > 3:
                step = max(1, len(fx) // 200)
                for idx in range(0, len(fx), step):
                    gx_i, gy_i = int(fx[idx]), int(fy[idx])
                    wx_i = ox + (gx_i + 0.5) * res
                    wy_i = oy + (gy_i + 0.5) * res
                    path_d = float(dist_grid[gy_i, gx_i])
                    if not math.isfinite(path_d) or path_d < 0.45 or path_d > 16.0:
                        continue
                    if self.is_blacklisted(wx_i, wy_i):
                        continue
                    angle_to_p = math.atan2(wy_i - self.robot_y, wx_i - self.robot_x)
                    angle_diff = abs(self._normalize_angle(angle_to_p - self.robot_yaw))
                    cost = path_d + 0.8 * angle_diff
                    candidates.append((cost, gx_i, gy_i, wx_i, wy_i))

            if candidates:
                self.no_frontier_count = 0
            else:
                self.no_frontier_count += 1
                if self.no_frontier_count >= 6:
                    self.phase = 'PATROL_GPR'
                    self.no_frontier_count = 0
                    self.blacklist.clear()
                    self.get_logger().warning(
                        f'[Phase 2 전환] 1차 매핑 완료! Cost-aware GPR 사각지대 순찰({self.patrol_cycle}회차)을 시작합니다.'
                    )
                else:
                    return

        if self.phase == 'PATROL_GPR':
            v_avg = 0.22
            t_base = 2.0
            for i in range(len(eval_pts)):
                v = float(variances[i])
                if v < self.gpr_var_threshold:
                    continue
                wx_i, wy_i = float(eval_pts[i, 0]), float(eval_pts[i, 1])
                gx_i, gy_i = int(eval_gx[i]), int(eval_gy[i])
                path_d = float(dist_grid[gy_i, gx_i])
                if not math.isfinite(path_d) or path_d < 0.50 or self.is_blacklisted(wx_i, wy_i):
                    continue
                travel_time = path_d / v_avg
                cost_aware_score = v / (travel_time + t_base)
                candidates.append((-cost_aware_score, gx_i, gy_i, wx_i, wy_i))

            if not candidates:
                if self.blacklist:
                    self.blacklist.clear()
                    return
                self.patrol_cycle += 1
                self.gpr_points = [(self.robot_x, self.robot_y)]
                self.blacklist.clear()
                self.get_logger().warning(
                    f'[전 구역 GPR 사각지대 점검 완료] 기록을 초기화하고 {self.patrol_cycle}회차 정기 순찰을 시작합니다!'
                )
                return

        candidates.sort(key=lambda item: item[0])

        # 한 구석의 후보 12개만 검사하는 편중을 막기 위해 최소 0.50m 간격으로 대표 후보 12개 추출
        diverse_candidates = []
        for item in candidates:
            wx_i, wy_i = item[3], item[4]
            if all(math.hypot(wx_i - dx, wy_i - dy) >= 0.50 for _, _, _, dx, dy in diverse_candidates):
                diverse_candidates.append(item)
                if len(diverse_candidates) >= 12:
                    break

        for _, gx_i, gy_i, wx_i, wy_i in diverse_candidates:
            cell_path = self._run_astar(start_cell, (gx_i, gy_i), safe_free, free_mask, penalty_grid)
            if cell_path:
                self.target_point = (wx_i, wy_i)
                self.target_lock_time = now
                self.last_progress_time = now
                self.best_target_dist = float(dist_grid[gy_i, gx_i])
                self.astar_fail_count = 0
                self.current_path = [
                    (ox + (cx + 0.5) * res, oy + (cy + 0.5) * res)
                    for cx, cy in cell_path
                ]
                self._publish_plan_msg(self.current_path)
                self.get_logger().info(
                    f'[{self.phase}] 새 목표 설정: ({wx_i:.2f}, {wy_i:.2f}), '
                    f'실제 경로 거리={self.best_target_dist:.2f}m, A* 웨이포인트={len(self.current_path)}개'
                )
                return

        if diverse_candidates:
            self._add_blacklist((diverse_candidates[0][3], diverse_candidates[0][4]), now)

    def control_loop(self):
        """20Hz 타이머: `EXPLORING` 상태에서만 A* Pure Pursuit + 선제 조향 회피로 `/cmd_vel`을 발행한다."""
        if self.gas_state != 'EXPLORING':
            return
        if not self.odom_received or self.latest_scan_msg is None:
            return

        now = time.monotonic()
        twist = Twist()

        # 1. 예약된 비상 후진 복구 (후방 충돌 방지 확인 포함)
        if self.recovery_steps > 0:
            if self.scan_rear < 0.30:
                self.recovery_steps = 0
            else:
                self.recovery_steps -= 1
                twist.linear.x = -0.15
                twist.angular.z = 0.0
                self.prev_angular_z = 0.0
                self.cmd_pub.publish(twist)
                return

        # 2. 예약된 비상 회전 복구
        if self.recovery_turn_steps > 0:
            self.recovery_turn_steps -= 1
            twist.linear.x = 0.0
            twist.angular.z = self.turn_dir * 0.75
            self.prev_angular_z = twist.angular.z
            self.cmd_pub.publish(twist)
            return

        # 3. 끼임 감지 (2.5초간 이동 6cm 미만 AND 회전 15도 미만일 때만 발동 — 제자리 회전 오판 방지)
        if self.stuck_check_time is None:
            self.stuck_check_time = now
            self.stuck_check_x = self.robot_x
            self.stuck_check_y = self.robot_y
            self.stuck_check_yaw = self.robot_yaw
        elif (now - self.stuck_check_time) >= 2.5:
            moved_dist = math.hypot(self.robot_x - self.stuck_check_x, self.robot_y - self.stuck_check_y)
            turned_rad = abs(self._normalize_angle(self.robot_yaw - self.stuck_check_yaw))
            self.stuck_check_time = now
            self.stuck_check_x = self.robot_x
            self.stuck_check_y = self.robot_y
            self.stuck_check_yaw = self.robot_yaw

            if moved_dist < 0.06 and turned_rad < math.radians(15.0) and self.target_point is not None:
                self.get_logger().warning('[EXPLORING 끼임 감지] 목표 블랙리스트 등록 및 탈출 복구 실행')
                self._add_blacklist(self.target_point, now)
                self.target_point = None
                self.current_path = []
                self.last_map_plan_time = 0.0
                self.turn_dir = 1.0 if self.scan_left >= self.scan_right else -1.0
                self.recovery_steps = 7 if self.scan_rear >= 0.30 else 0
                self.recovery_turn_steps = 11
                return

        # 4. 초근접(0.30m 미만) 긴급 회피 + 즉시 A* 재계산 트리거
        if self.scan_front < 0.30 or self.scan_left < 0.22 or self.scan_right < 0.22:
            if (now - self.last_avoid_log_time) >= 2.0:
                self.last_avoid_log_time = now
                self.get_logger().info(
                    f'[탐색 긴급 회피] front={self.scan_front:.2f}m, '
                    f'left={self.scan_left:.2f}m, right={self.scan_right:.2f}m, rear={self.scan_rear:.2f}m'
                )
            self.turn_dir = 1.0 if self.scan_left >= self.scan_right else -1.0
            self.recovery_steps = 5 if self.scan_rear >= 0.30 else 0
            self.recovery_turn_steps = 9
            self.last_map_plan_time = 0.0  # 회피 직후 즉시 새 A* 경로 재계산
            return

        # 5. A* 경로 Pure Pursuit 추종 (경로가 아직 없으면 열린 공간으로 부드럽게 회전/전진)
        if not self.current_path:
            if self.scan_front < 0.55:
                twist.linear.x = 0.0
                twist.angular.z = 0.55 if self.scan_left >= self.scan_right else -0.55
            else:
                twist.linear.x = 0.14
                twist.angular.z = 0.20 if self.scan_left >= self.scan_right else -0.20
            self.prev_angular_z = twist.angular.z
            self.cmd_pub.publish(twist)
            return

        closest_idx = min(
            range(len(self.current_path)),
            key=lambda i: math.hypot(
                self.current_path[i][0] - self.robot_x,
                self.current_path[i][1] - self.robot_y,
            ),
        )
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

        # 각도 오차가 65도 초과면 제자리 회전으로 먼저 정렬
        if abs(alpha) > math.radians(65.0):
            twist.linear.x = 0.0
            raw_angular = max(-self.explore_max_angular, min(self.explore_max_angular, 1.4 * alpha))
        else:
            base_speed = (
                self.phase1_max_speed if self.phase == 'EXPLORE_FRONTIER'
                else self.phase2_max_speed
            )
            angle_scale = max(0.45, math.cos(alpha))
            front_scale = 1.0 if self.scan_front >= 0.65 else max(0.42, (self.scan_front - 0.28) / 0.37)
            linear_v = base_speed * min(angle_scale, front_scale)
            twist.linear.x = max(self.explore_min_speed, min(base_speed, linear_v))

            pp_angular = 1.35 * alpha

            # 전방 중거리(0.30~0.62m) 장애물 감지 시 부딪히기 전에 넓은 쪽으로 부드럽게 조향 회피
            if self.scan_front < 0.62:
                if self.scan_front < 0.48:
                    self.last_map_plan_time = 0.0  # 지도에 새로 잡힌 장애물 우회 즉시 재계산
                avoid_dir = 1.0 if self.scan_left >= self.scan_right else -1.0
                avoid_weight = min(1.0, max(0.0, (0.62 - self.scan_front) / 0.32))
                avoid_angular = avoid_dir * self.explore_max_angular
                raw_angular = (1.0 - 0.75 * avoid_weight) * pp_angular + (0.75 * avoid_weight) * avoid_angular
            else:
                raw_angular = pp_angular

            # 좌우 벽면/문턱 중앙 유지 반발 보정
            if self.scan_right < 0.42:
                raw_angular += 0.75 * (0.42 - self.scan_right)
            if self.scan_left < 0.42:
                raw_angular -= 0.75 * (0.42 - self.scan_left)

        smoothed_angular = (0.45 * self.prev_angular_z) + (0.55 * raw_angular)
        twist.angular.z = max(-self.explore_max_angular, min(self.explore_max_angular, smoothed_angular))
        self.prev_angular_z = twist.angular.z
        self.cmd_pub.publish(twist)

    def scan_cb(self, msg):
        """`/scan`을 갱신하고, `EXPLORING` 이외(대기 및 Phase 3 가스 역추적) 상태의 `/cmd_vel`을 제어한다."""
        self.latest_scan_msg = msg
        if not msg.ranges:
            return

        # 전방 ±32도로 넓혀 직사각형 LIMO 차체의 앞모서리 충돌을 선제 감지
        self.scan_front = self._get_sector_dist(msg, 0.0, 32.0, explore_filter=True)
        self.scan_left = self._get_sector_dist(msg, 60.0, 28.0, explore_filter=True)
        self.scan_right = self._get_sector_dist(msg, -60.0, 28.0, explore_filter=True)
        rear_pos = self._get_sector_dist(msg, 160.0, 20.0, explore_filter=True)
        rear_neg = self._get_sector_dist(msg, -160.0, 20.0, explore_filter=True)
        self.scan_rear = min(rear_pos, rear_neg)

        # EXPLORING 상태의 /cmd_vel은 20Hz control_loop()가 단독 점유
        if self.gas_state == 'EXPLORING':
            return

        if self.gas_state in (
            'INITIALIZING', 'CONFIRMING', 'PROBE_SETTLING', 'PROBE_SAMPLING', 'GAS_STOPPED'):
            self.cmd_pub.publish(Twist())
            return

        # 아래부터는 팀원 12.11 Phase 3 정밀 저속 제어 로직 유지
        front_dist = self._get_sector_dist(msg, 0.0, 20.0, explore_filter=False)
        left_dist = self._get_sector_dist(msg, 55.0, 30.0, explore_filter=False)
        right_dist = self._get_sector_dist(msg, -55.0, 30.0, explore_filter=False)

        if self.gas_state == 'PROBE_ALIGN_SOURCE':
            if min(front_dist, left_dist, right_dist) < self.gas_probe_rotate_clearance:
                self.gas_probe_obstacle_hits += 1
                self.cmd_pub.publish(Twist())
                if self.gas_probe_obstacle_hits >= 3:
                    self._finish_probe_approach(reached=True, align_note='인근 장애물로 현 각도 정지')
                return
            self.gas_probe_obstacle_hits = 0
            yaw_error = self._normalize_angle(self.gas_probe_target_yaw - self.robot_yaw)
            twist = Twist()
            raw_z = max(-0.35, min(0.35, 1.2 * yaw_error))
            if abs(raw_z) < 0.12:
                raw_z = 0.12 if yaw_error >= 0.0 else -0.12
            twist.angular.z = raw_z
            self.cmd_pub.publish(twist)
            return

        if self.gas_state in ('PROBE_TURNING', 'PROBE_BACKTRACK', 'PROBE_MOVING', 'PROBE_APPROACH'):
            if self.gas_probe_escape_steps > 0:
                self.gas_probe_escape_steps -= 1
                twist = Twist()
                twist.linear.x = -0.10
                self.cmd_pub.publish(twist)
                return

        if self.gas_state == 'PROBE_TURNING':
            if min(front_dist, left_dist, right_dist) < self.gas_probe_rotate_clearance:
                self.gas_probe_obstacle_hits += 1
                self.cmd_pub.publish(Twist())
                if self.gas_probe_obstacle_hits >= 3:
                    self._handle_probe_obstacle(
                        'obstacle too close to safely rotate in place',
                        front_dist, left_dist, right_dist,
                        is_rotation=True,
                    )
                return
            self.gas_probe_obstacle_hits = 0
            yaw_error = self._normalize_angle(self.gas_probe_target_yaw - self.robot_yaw)
            twist = Twist()
            twist.angular.z = max(-0.4, min(0.4, 1.2 * yaw_error))
            self.cmd_pub.publish(twist)
            return

        if self.gas_state == 'PROBE_BACKTRACK':
            if self.target_point is None:
                self.cmd_pub.publish(Twist())
                return
            dx = self.target_point[0] - self.robot_x
            dy = self.target_point[1] - self.robot_y
            distance = math.hypot(dx, dy)
            target_yaw = math.atan2(dy, dx)
            yaw_error = self._normalize_angle(target_yaw - self.robot_yaw)
            is_final = (len(self.gas_backtrack_waypoints) <= 1)
            turn_thresh = self.gas_probe_turn_tolerance if is_final else 0.35

            twist = Twist()
            if abs(yaw_error) > turn_thresh:
                if min(front_dist, left_dist, right_dist) < self.gas_probe_rotate_clearance:
                    self.gas_probe_obstacle_hits += 1
                    self.cmd_pub.publish(Twist())
                    if self.gas_probe_obstacle_hits >= 3:
                        self._handle_probe_obstacle(
                            'obstacle too close to rotate during backtrack',
                            front_dist, left_dist, right_dist,
                            is_rotation=True,
                        )
                    return
                self.gas_probe_obstacle_hits = 0
                twist.angular.z = max(-0.4, min(0.4, 1.1 * yaw_error))
            else:
                if front_dist < self.gas_probe_move_clearance:
                    self.gas_probe_obstacle_hits += 1
                    self.cmd_pub.publish(Twist())
                    if self.gas_probe_obstacle_hits >= 3:
                        self._handle_probe_obstacle(
                            'obstacle too close during backtrack movement',
                            front_dist, left_dist, right_dist,
                            is_rotation=False,
                        )
                    return
                self.gas_probe_obstacle_hits = 0
                if is_final:
                    twist.linear.x = min(
                        self.gas_probe_max_speed,
                        max(self.gas_probe_min_speed, 0.6 * distance))
                else:
                    twist.linear.x = min(
                        self.gas_probe_max_speed,
                        max(0.06, self.gas_probe_max_speed * math.cos(yaw_error)))
                twist.angular.z = max(-0.30, min(0.30, 1.0 * yaw_error))
            self.cmd_pub.publish(twist)
            return

        if self.gas_state in ('PROBE_MOVING', 'PROBE_APPROACH'):
            if self.target_point is None:
                self.cmd_pub.publish(Twist())
                return
            dx = self.target_point[0] - self.robot_x
            dy = self.target_point[1] - self.robot_y
            distance = math.hypot(dx, dy)
            target_yaw = math.atan2(dy, dx)
            yaw_error = self._normalize_angle(target_yaw - self.robot_yaw)
            is_final = (
                self.gas_state == 'PROBE_MOVING'
                or len(self.probe_approach_waypoints) <= 1
            )
            turn_thresh = self.gas_probe_turn_tolerance if is_final else 0.35

            twist = Twist()
            if abs(yaw_error) > turn_thresh:
                if min(front_dist, left_dist, right_dist) < self.gas_probe_rotate_clearance:
                    self.gas_probe_obstacle_hits += 1
                    self.cmd_pub.publish(Twist())
                    if self.gas_probe_obstacle_hits >= 3:
                        self._handle_probe_obstacle(
                            'obstacle too close to align during GP probe',
                            front_dist, left_dist, right_dist,
                            is_rotation=True,
                        )
                    return
                self.gas_probe_obstacle_hits = 0
                twist.angular.z = max(-0.4, min(0.4, 1.1 * yaw_error))
            else:
                if front_dist < self.gas_probe_move_clearance:
                    self.gas_probe_obstacle_hits += 1
                    self.cmd_pub.publish(Twist())
                    if self.gas_probe_obstacle_hits >= 3:
                        self._handle_probe_obstacle(
                            'obstacle too close during GP probe movement',
                            front_dist, left_dist, right_dist,
                            is_rotation=False,
                        )
                    return
                self.gas_probe_obstacle_hits = 0
                if is_final:
                    twist.linear.x = min(
                        self.gas_probe_max_speed,
                        max(self.gas_probe_min_speed, 0.6 * distance))
                else:
                    twist.linear.x = min(
                        self.gas_probe_max_speed,
                        max(0.06, self.gas_probe_max_speed * math.cos(yaw_error)))
                twist.angular.z = max(-0.25, min(0.25, 0.9 * yaw_error))
            self.cmd_pub.publish(twist)


def main(args=None):
    """탐색 노드를 시작하고 종료 시 마지막 0 속도 명령을 발행한다."""
    rclpy.init(args=args)
    node = SmoothCoverageExplorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.cmd_pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
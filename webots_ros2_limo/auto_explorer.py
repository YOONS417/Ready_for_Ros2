from collections import deque
import math
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid, Odometry
from geometry_msgs.msg import Point, Twist
from std_msgs.msg import ColorRGBA, Float32MultiArray, UInt16
from visualization_msgs.msg import Marker, MarkerArray

try:
    import tf2_ros
except ImportError:
    tf2_ros = None

#12.11 20:22
class SmoothCoverageExplorer(Node):
    """실시간 지도 frontier를 탐색하고 SCD30 CO2 신호를 따라 역추적 이동을 수행한다.

    입력은 `/scan` 장애물 거리, `/map` SLAM 점유격자, `/odom` 자세(+TF `map` 보정),
    `/gas/scd30/co2` 이산화탄소 농도(ppm), `/gas/scd30/thresholds` 임계값이다.
    지속 감지 시 1번째 정지 측정 -> 과거 경유점 역순 복귀 후 2번째 정지 측정을
    수행하고, 이후 위치는 가우시안 프로세스(GP) 예측 농도·신뢰도·공간 Gradient와
    점유 격자·라이다 장애물 정보를 결합해 스스로 목표 지점을 선정하며 누출원에 근접한다.
    모든 측정을 마친 뒤 실측 최고 농도 지점으로 이동해 추정 누출원 방향으로 카메라를
    정면 정렬(`PROBE_ALIGN_SOURCE`)하고 최종 정지한다.
    """

    def __init__(self):
        """ROS 연결, TF 보정, 가스 정지 기준, GP 역추적 파라미터와 마커 타이머를 초기화한다."""
        super().__init__('auto_explorer')

        scan_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)

        # 입력: 라이다 거리 배열(/scan), SLAM 격자(/map), 휠/IMU 추정 자세(/odom).
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_cb, scan_qos)
        self.map_sub = self.create_subscription(OccupancyGrid, '/map', self.map_cb, 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        # 출력: 탐색 속도 명령(/cmd_vel). 가스 정지 시 이 노드가 0 속도를 발행한다.
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # 좌표계(TF) 설정: /map 격자와 로봇 좌표를 일치시키기 위해 map->odom TF를 사용한다.
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('robot_base_frame', 'base_link')

        # SCD30 CO2 기본 및 역순 복귀 파라미터 (좁은 테스트 트랙 최적화 기본값)
        self.declare_parameter('gas_co2_topic', '/gas/scd30/co2')
        self.declare_parameter('gas_threshold_topic', '/gas/scd30/thresholds')
        self.declare_parameter('gas_confirm_samples', 2)
        self.declare_parameter('gas_probe_settle_sec', 4.0)          # 좁은 보폭 기준 안정화 시간 (sec)
        self.declare_parameter('gas_probe_sample_count', 4)          # 정지 측정 샘플 수
        self.declare_parameter('gas_total_measurements', 8)          # 1(초기) + 1(역순복귀) + 6(GP 탐색) = 총 8회
        self.declare_parameter('gas_probe_arrival_tolerance', 0.05)
        self.declare_parameter('gas_probe_turn_tolerance', 0.08)
        self.declare_parameter('gas_probe_move_timeout_sec', 20.0)
        self.declare_parameter('gas_probe_max_speed', 0.16)
        self.declare_parameter('gas_probe_min_speed', 0.04)
        self.declare_parameter('gas_sensor_lag_sec', 4.0)            # 좁은 트랙 과도 복귀 방지 (sec)
        self.declare_parameter('gas_odom_history_sec', 30.0)
        self.declare_parameter('gas_backtrack_waypoint_spacing', 0.25)
        self.declare_parameter('gas_backtrack_waypoint_tolerance', 0.15)
        self.declare_parameter('gas_backtrack_min_distance', 0.15)
        self.declare_parameter('gas_probe_rotate_clearance', 0.24)   # 역추적 제자리 회전 최소 여유 (m)
        self.declare_parameter('gas_probe_move_clearance', 0.26)     # 역추적 직진 전방 최소 여유 (m)
        self.declare_parameter('scan_min_valid_range', 0.22)         # LIMO 차체·전방 배선 반경(0.22m) 무시 하한
        self.declare_parameter('gas_align_source_enabled', True)     # 최종 정지 전 카메라 정면 회전 정렬 활성화
        self.declare_parameter('gas_align_grid_radius', 1.5)         # 정면 정렬용 GP 조밀 피크 탐색 반경 (m)

        # 가우시안 프로세스(GP) + Gradient 탐색 파라미터 (좁은 공간 해상도 최적화)
        self.declare_parameter('gp_length_scale', 0.55)              # RBF 커널 공간 길이 척도 (m)
        self.declare_parameter('gp_signal_std', 250.0)               # 신호 사전 표준편차 (ppm)
        self.declare_parameter('gp_noise_std', 30.0)                 # 센서 기본 관측 노이즈 (ppm)
        self.declare_parameter('gp_beta_initial', 2.2)               # 3번째 위치(N=2 공선성 해소) 불확실성 가중치
        self.declare_parameter('gp_beta_final', 0.4)                 # 후반부(수렴 단계) 불확실성 가중치
        self.declare_parameter('gp_gradient_weight', 90.0)           # 공간 Gradient 방향 정렬 가중치 (ppm)
        self.declare_parameter('gp_step_radii', [0.25, 0.45])        # 좁은 환경 후보 반경 목록 (m)
        self.declare_parameter('gp_candidate_angles_deg', 24)        # 원주 방향 후보 분할 수 (15도 간격)
        self.declare_parameter('gp_min_sample_separation', 0.15)     # 이미 측정한 지점과 최소 이격 거리 (m)
        self.declare_parameter('gp_obstacle_clearance', 0.26)        # 장애물 셀로부터 최소 안전 거리 (m)
        self.declare_parameter('gp_fallback_step', 0.25)             # 역순 복귀 불가 시 대체 이동 거리 (m)
        self.declare_parameter('map_free_max_value', 35)             # Cartographer 자유 공간 허용 상한 (0~35)

        # RViz 가스 역추적 전용 GP 격자 시각화 파라미터
        self.declare_parameter('gp_viz_grid_spacing', 0.25)          # 점 간격 (m)
        self.declare_parameter('gp_viz_radius', 3.5)                 # 로봇 주변 표시 반경 (m)
        self.declare_parameter('gp_viz_uncertainty_ratio', 0.72)     # 빨간색(미확인) 판정 불확실성 비율
        self.declare_parameter('gp_viz_prob_threshold', 0.30)        # 노란색(확률 존재) 판정 기준

        self.map_frame = str(self.get_parameter('map_frame').value).lstrip('/')
        self.robot_base_frame = str(self.get_parameter('robot_base_frame').value).lstrip('/')

        self.gas_co2_topic = str(
            self.get_parameter('gas_co2_topic').value)
        self.gas_threshold_topic = str(
            self.get_parameter('gas_threshold_topic').value)
        self.gas_baseline = None
        self.gas_co2_stop_threshold = None
        self.gas_co2_release_threshold = None

        self.gas_confirm_samples = int(
            self.get_parameter('gas_confirm_samples').value)
        self.gas_probe_settle_sec = float(
            self.get_parameter('gas_probe_settle_sec').value)
        self.gas_probe_sample_count = int(
            self.get_parameter('gas_probe_sample_count').value)
        self.gas_total_measurements = int(
            self.get_parameter('gas_total_measurements').value)
        self.gas_probe_arrival_tolerance = float(
            self.get_parameter('gas_probe_arrival_tolerance').value)
        self.gas_probe_turn_tolerance = float(
            self.get_parameter('gas_probe_turn_tolerance').value)
        self.gas_probe_move_timeout_sec = float(
            self.get_parameter('gas_probe_move_timeout_sec').value)
        self.gas_probe_max_speed = float(
            self.get_parameter('gas_probe_max_speed').value)
        self.gas_probe_min_speed = float(
            self.get_parameter('gas_probe_min_speed').value)
        self.gas_sensor_lag_sec = float(
            self.get_parameter('gas_sensor_lag_sec').value)
        self.gas_odom_history_sec = float(
            self.get_parameter('gas_odom_history_sec').value)
        self.gas_backtrack_waypoint_spacing = float(
            self.get_parameter('gas_backtrack_waypoint_spacing').value)
        self.gas_backtrack_waypoint_tolerance = float(
            self.get_parameter('gas_backtrack_waypoint_tolerance').value)
        self.gas_backtrack_min_distance = float(
            self.get_parameter('gas_backtrack_min_distance').value)
        self.gas_probe_rotate_clearance = float(
            self.get_parameter('gas_probe_rotate_clearance').value)
        self.gas_probe_move_clearance = float(
            self.get_parameter('gas_probe_move_clearance').value)
        self.scan_min_valid_range = float(
            self.get_parameter('scan_min_valid_range').value)
        self.gas_align_source_enabled = bool(
            self.get_parameter('gas_align_source_enabled').value)
        self.gas_align_grid_radius = float(
            self.get_parameter('gas_align_grid_radius').value)

        self.gp_length_scale = float(
            self.get_parameter('gp_length_scale').value)
        self.gp_signal_std = float(
            self.get_parameter('gp_signal_std').value)
        self.gp_noise_std = float(
            self.get_parameter('gp_noise_std').value)
        self.gp_beta_initial = float(
            self.get_parameter('gp_beta_initial').value)
        self.gp_beta_final = float(
            self.get_parameter('gp_beta_final').value)
        self.gp_gradient_weight = float(
            self.get_parameter('gp_gradient_weight').value)
        self.gp_step_radii = [
            float(r) for r in self.get_parameter('gp_step_radii').value
        ]
        self.gp_candidate_angles_deg = int(
            self.get_parameter('gp_candidate_angles_deg').value)
        self.gp_min_sample_separation = float(
            self.get_parameter('gp_min_sample_separation').value)
        self.gp_obstacle_clearance = float(
            self.get_parameter('gp_obstacle_clearance').value)
        self.gp_fallback_step = float(
            self.get_parameter('gp_fallback_step').value)
        self.map_free_max_value = int(
            self.get_parameter('map_free_max_value').value)

        self.gp_viz_grid_spacing = float(
            self.get_parameter('gp_viz_grid_spacing').value)
        self.gp_viz_radius = float(
            self.get_parameter('gp_viz_radius').value)
        self.gp_viz_uncertainty_ratio = float(
            self.get_parameter('gp_viz_uncertainty_ratio').value)
        self.gp_viz_prob_threshold = float(
            self.get_parameter('gp_viz_prob_threshold').value)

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
                or not 0 <= self.map_free_max_value < 50):
            raise ValueError('Gaussian Process or map parameters are invalid')
        if (self.gp_viz_grid_spacing <= 0.0 or self.gp_viz_radius <= 0.0
                or not 0.0 <= self.gp_viz_uncertainty_ratio <= 1.0
                or not 0.0 <= self.gp_viz_prob_threshold <= 1.0):
            raise ValueError('GP visualization parameters are invalid')

        # TF2 버퍼 및 리스너 (map -> odom 좌표 변환용)
        self.tf_buffer = tf2_ros.Buffer() if tf2_ros is not None else None
        self.tf_listener = (
            tf2_ros.TransformListener(self.tf_buffer, self)
            if self.tf_buffer is not None else None
        )
        self.map_to_odom_tf = None        # (tx, ty, tyaw) 캐시
        self.tf_ready_logged = False

        self.gas_state = 'INITIALIZING'
        self.get_logger().info(
            f'>>> {self.gas_threshold_topic} 에서 SCD30 characterization 임계값 수신 대기 중... <<<'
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

        # 역추적 중 장애물 복구 및 재계획 상태
        self.gas_probe_obstacle_hits = 0
        self.gas_probe_escape_steps = 0
        self.gas_probe_escape_attempts = 0
        self.gas_probe_replan_count = 0
        self.gas_probe_blocked_targets = []

        # GP 사후 모델 캐시 및 후보 시각화용 데이터
        self.gp_model = None
        self.gp_last_candidates = []      # [(x, y, score), ...]
        self.gp_predicted_peak = None     # (x, y)
        self.gp_viz_active = False        # 가스 역추적 중에만 RViz 마커 표시

        # 최근 탐색 궤적(타임스탬프, x, y) 및 역순 복귀 경유점 목록
        self.odom_history = deque()
        self.gas_backtrack_waypoints = []

        # 최신 OccupancyGrid 및 LaserScan 캐시 (역추적 장애물 이중 검사 및 시각화용)
        self.latest_map_msg = None
        self.latest_scan_msg = None

        # SCD30 시리얼 브리지의 UInt16 CO2 ppm 토픽을 받아 임계값과 비교한다.
        self.gas_sub = self.create_subscription(
            UInt16, self.gas_co2_topic, self.gas_co2_cb, 10)

        # characterization 노드가 늦게/먼저 실행돼도 마지막 임계값을 수신하도록 TRANSIENT_LOCAL 설정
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

        # RViz2 가시화를 위한 MarkerArray 퍼블리셔
        self.marker_pub = self.create_publisher(MarkerArray, '/coverage_markers', 10)

        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_yaw = 0.0

        self.mode = 'EXPLORE_FRONTIER'
        self.patrol_cycle = 1
        self.sensor_radius = 1.5  # 가스 센서 감지 반경 (1.5m)

        self.target_point = None
        self.target_lock_time = 0.0
        self.blacklist = []
        self.visited_breadcrumbs = []

        self.prev_angular_z = 0.0
        self.last_check_x = 0.0
        self.last_check_y = 0.0
        self.stuck_counter = 0
        self.backup_steps = 0
        self.turn_steps = 0
        self.turn_dir = 1.0
        self.last_avoid_log_time = 0.0

        # 0.5초마다 RViz 마커 업데이트 (가스 역추적 상태일 때만 발행)
        self.marker_timer = self.create_timer(0.5, self.publish_markers)

        self.get_logger().info(
            f'[SCD30 + GP/Gradient] 프론티어 탐색 노드를 시작합니다! '
            f'(CO2 토픽: {self.gas_co2_topic}, 총 측정 횟수: {self.gas_total_measurements}회, '
            f'보폭: {self.gp_step_radii}, 정면정렬: {self.gas_align_source_enabled})'
        )

    @staticmethod
    def _quat_to_yaw(q):
        """쿼터니언에서 평면 yaw 각도(rad)를 추출한다."""
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def _transform_odom_to_map(self, ox, oy, oyaw, odom_frame, child_frame):
        """TF(`map->odom` 또는 `map->base_link`)를 이용해 로봇 자세를 `/map` 좌표계로 맞춘다."""
        src_frame = (odom_frame or 'odom').lstrip('/')
        if src_frame == self.map_frame or self.tf_buffer is None:
            return ox, oy, oyaw

        # 1순위: map -> odom TF로 고주파 /odom 자세를 부드럽게 map 좌표계로 변환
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
            myaw = math.atan2(math.sin(oyaw + tyaw), math.cos(oyaw + tyaw))
            return mx, my, myaw

        # 2순위: map -> base_link 직접 TF 조회 (provide_odom_frame=false & published_frame=base_link 등)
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
            # 감지 직후 ~ 1차 측정 완료 전: 주변 자유 공간 전체를 미확인(빨간색)으로 표시
            for px, py in pts:
                m.points.append(Point(x=float(px), y=float(py), z=0.05))
                m.colors.append(ColorRGBA(r=0.95, g=0.15, b=0.15, a=0.80))
        else:
            # GP 역추적 단계: 예측 평균(확률)과 표준편차(미확인 불확실성)로 색 분류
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
        """가스 역추적 상태일 때만 GP 상태 점군, 다음 목표(초록), 경로, 측정점을 발행한다."""
        if self.gas_state in ('INITIALIZING', 'EXPLORING'):
            if self.gp_viz_active:
                self.clear_all_markers()
                self.gp_viz_active = False
            return

        self.gp_viz_active = True
        marker_array = MarkerArray()
        now = self.get_clock().now().to_msg()

        # 1. 주변 공간 상태 격자 점군 (빨강: 미확인 / 노랑: 확률 존재 / 회색: 저확률 확인완료)
        marker_array.markers.append(self._build_gp_field_marker(now))

        # 2. 다음 이동 위치 (역추적 이동 상태일 때만 선명한 초록색 구 표시)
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

        # 3. 역순 복귀 경유점 경로 (하늘색 선)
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

        # 4. 정지 측정 완료 지점들 (파란색 큐브)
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

        # 5. GP 사후 평균이 예측한 누출원 피크 위치 (보라색 구)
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
        """순찰 회차를 초기화하거나 일반 탐색 복귀 시 RViz의 이전 마커를 삭제한다."""
        marker_array = MarkerArray()
        m = Marker()
        m.header.frame_id = self.map_frame
        m.action = Marker.DELETEALL
        marker_array.markers.append(m)
        self.marker_pub.publish(marker_array)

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

    # ------------------------------------------------------------------
    # 가우시안 프로세스 (GP) + 해석적 공간 Gradient 모델
    # ------------------------------------------------------------------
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

            # 피크와 로봇이 겹친 경우 실측 저농도->최고농도 벡터 방향으로 정렬
            lowest = min(self.gas_probe_history, key=lambda item: item['median_co2'])
            lx, ly = lowest['position']
            dx_l = self.robot_x - lx
            dy_l = self.robot_y - ly
            if math.hypot(dx_l, dy_l) > 0.10:
                return math.atan2(dy_l, dx_l), '농도 상승 벡터'

        return self.robot_yaw, '현재 자세 유지'

    def _get_robust_min(self, arr):
        """자체 차체/배선 반사 하한과 1~2개 단일 노이즈 빔을 제외한 견고한 최소 거리를 반환한다."""
        valid = [
            r for r in arr
            if not math.isnan(r) and not math.isinf(r) and r > self.scan_min_valid_range
        ]
        if not valid:
            return 10.0
        valid.sort()
        return valid[min(2, len(valid) - 1)]

    def _get_sector_dist(self, msg, center_deg, half_width_deg):
        """라이다 angle_min/angle_increment 기준으로 지정 각도 구간의 최소 거리를 계산한다."""
        n = len(msg.ranges)
        if n == 0 or msg.angle_increment <= 0.0:
            return 10.0
        c_rad = math.radians(center_deg)
        hw_rad = math.radians(half_width_deg)
        if msg.angle_min >= 0.0 and c_rad < 0.0:
            c_rad += 2.0 * math.pi

        idx_start = int(round((c_rad - hw_rad - msg.angle_min) / msg.angle_increment))
        idx_end = int(round((c_rad + hw_rad - msg.angle_min) / msg.angle_increment)) + 1

        if msg.angle_min <= -math.pi + 0.05 and (idx_start < 0 or idx_end > n):
            subset = [msg.ranges[i % n] for i in range(idx_start, idx_end)]
        else:
            subset = msg.ranges[max(0, idx_start):min(n, idx_end)]
        return self._get_robust_min(subset)

    def _is_point_safe_on_map(self, wx, wy, clearance=None):
        """/map 점유 격자 기준으로 후보 좌표가 자유 공간(0~35)이며 장애물에서 충분히 떨어져 있는지 확인한다."""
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
        # Cartographer 점유 격자에서 미탐색(-1)과 장애물(>map_free_max_value)만 제외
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
        if np.any(patch > 50):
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
            # 벽 옆에서 바깥쪽으로 빠져나올 수 있도록 출발 직후 14cm 구간은 자유 셀 여부만 확인
            clr = 0.0 if (t * dist) < 0.14 else mid_clearance
            if not self._is_point_safe_on_map(px, py, clearance=clr):
                return False
        return True

    def _is_direction_clear_on_scan(self, target_yaw, required_dist, require_in_fov=False):
        """최신 /scan 기준 target_yaw 방향(±20도 부채꼴)에 required_dist 이상 여유가 있는지 확인한다."""
        msg = self.latest_scan_msg
        if msg is None or not msg.ranges or msg.angle_increment <= 0.0:
            return not require_in_fov

        rel_yaw = math.atan2(
            math.sin(target_yaw - self.robot_yaw),
            math.cos(target_yaw - self.robot_yaw),
        )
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
        """GP 예측 농도·신뢰도(불확실성)·공간 Gradient와 2단계 완화 필터로 다음 목표를 고른다."""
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

        # 1차 필터: 기본 안전 여유 조건
        filter_stage = '기본'
        safe_candidates, stats1 = self._filter_gp_candidates(
            anchors=anchors,
            radii=self.gp_step_radii,
            min_sep=self.gp_min_sample_separation,
            map_clearance=self.gp_obstacle_clearance,
            scan_margin=self.gas_probe_move_clearance,
            use_map=True,
        )

        # 2차 필터: 1차 후보가 전멸하면 보폭과 장애물 여유를 완화해 재탐색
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

            # 3차 최후 수단: /map 미매핑·드리프트로 map_fail만 걸린 경우 /scan 단독 여유로 재탐색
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

    # ------------------------------------------------------------------
    # 콜백 및 상태 전이 로직
    # ------------------------------------------------------------------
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
            self.get_logger().warning('>>> 이제 프론티어 탐색 주행을 시작합니다! <<<')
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
            self.get_logger().warning(
                f'SCD30 CO2 {co2_value} >= {self.gas_co2_stop_threshold}; '
                f'stopped for confirmation (backtrack waypoints={len(self.gas_backtrack_waypoints)})')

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
                    self.get_logger().info(
                        'SCD30 CO2 returned below release threshold; '
                        'resuming frontier exploration')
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
        """가스 확인 정지 전에 예약된 후진/회전 복구 동작을 취소한다."""
        self.backup_steps = 0
        self.turn_steps = 0
        self.prev_angular_z = 0.0
        self.gas_probe_obstacle_hits = 0
        self.gas_probe_escape_steps = 0

    def _reset_probe_recovery_for_new_step(self):
        """새로운 측정 목표 이동 시작 시 장애물 복구 카운터를 초기화한다."""
        self.gas_probe_obstacle_hits = 0
        self.gas_probe_escape_steps = 0
        self.gas_probe_escape_attempts = 0
        self.gas_probe_replan_count = 0

    def _begin_adaptive_search(self):
        """감지 위치를 기준점으로 기록하고 1번째 정지 샘플 측정을 준비한다."""
        self.cmd_pub.publish(Twist())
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

        # 1차: /map + /scan 이중 검사, 2차: /scan 단독 검사
        for use_map in (True, False):
            for step in candidate_steps:
                for deg in offsets_deg:
                    heading = math.atan2(
                        math.sin(self.robot_yaw + math.radians(deg)),
                        math.cos(self.robot_yaw + math.radians(deg)),
                    )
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

        yaw_error = math.atan2(
            math.sin(heading - self.robot_yaw),
            math.cos(heading - self.robot_yaw))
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
        self.target_point = None
        self._clear_motion_state()
        self.cmd_pub.publish(Twist())

        if not self.gas_align_source_enabled:
            self._finish_probe_approach(reached=reached_best)
            return

        target_yaw, basis = self._compute_source_facing_yaw()
        yaw_error = math.atan2(
            math.sin(target_yaw - self.robot_yaw),
            math.cos(target_yaw - self.robot_yaw),
        )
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
        """역추적 중 장애물 근접 시 즉시 종료 대신 소폭 후진 탈출 또는 안전 우회 재계획을 시도한다."""
        self.cmd_pub.publish(Twist())
        self.gas_probe_obstacle_hits = 0
        self.get_logger().warning(
            f'[역추적 장애물 감지] {reason} '
            f'(front={front_dist:.2f}m, left={left_dist:.2f}m, right={right_dist:.2f}m)'
        )

        # 1단계: 회전/이동 공간 확보를 위해 뒤쪽 16cm 지점이 안전하다면 1회 소폭 후진 시도
        if self.gas_probe_escape_attempts < 1:
            rear_yaw = math.atan2(
                math.sin(self.robot_yaw + math.pi),
                math.cos(self.robot_yaw + math.pi),
            )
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

        # 2단계: 역순 복귀 중 막혔다면 전방위 안전 방향 대체 탐색으로 전환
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

        # 3단계: GP 목표 이동/회전 중 막혔다면 해당 지점을 제외하고 최대 2회 안전 후보 재계획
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

        # 4단계: 최종 복귀(PROBE_APPROACH) 중 장애물에 막히면 현재 위치에서 정면 정렬 후 종료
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
        # 매 측정 직후 GP 사후 모델을 갱신해 RViz 확률 점군을 즉시 업데이트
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

    def _finish_adaptive_search(self):
        """측정을 마치면 실측 최고 농도 위치로 이동한 뒤 카메라 정면 정렬 후 최종 정지한다."""
        self.gas_backtrack_waypoints.clear()
        if self.gas_probe_best_position is None:
            self._stop_adaptive_search('no valid probe position')
            return

        distance = math.hypot(
            self.gas_probe_best_position[0] - self.robot_x,
            self.gas_probe_best_position[1] - self.robot_y)
        self.get_logger().warning(
            f'총 {len(self.gas_probe_history)}회 측정 완료! '
            f'실측 최고 농도={self.gas_probe_best_co2:.0f} ppm '
            f'@ ({self.gas_probe_best_position[0]:.2f}, {self.gas_probe_best_position[1]:.2f})'
        )
        if distance <= self.gas_probe_arrival_tolerance:
            self._start_source_alignment(reached_best=True)
            return

        self._reset_probe_recovery_for_new_step()
        self.target_point = self.gas_probe_best_position
        self.gas_state = 'PROBE_APPROACH'
        self.gas_probe_deadline = (
            time.monotonic() + self._compute_move_timeout(distance))

    def _stop_adaptive_search(self, reason):
        """이동/센서 상태가 유효하지 않으면 현재 위치에서 최종 정지한다."""
        self.gas_state = 'GAS_STOPPED'
        self.target_point = None
        self.gas_backtrack_waypoints.clear()
        self._clear_motion_state()
        self.cmd_pub.publish(Twist())
        self.get_logger().error(f'Adaptive search stopped: {reason}')

    def _finish_probe_approach(self, reached, align_note=''):
        """최종 누출원 추정 지점에 도착·정렬하거나 timeout이 되면 정지 상태를 유지한다."""
        self.gas_state = 'GAS_STOPPED'
        self.target_point = None
        self.gas_backtrack_waypoints.clear()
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
        """자세 기준 목표 도착/경유점 전환/정면 정렬 완료/timeout을 처리한다."""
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
            yaw_error = math.atan2(
                math.sin(self.gas_probe_target_yaw - self.robot_yaw),
                math.cos(self.gas_probe_target_yaw - self.robot_yaw))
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
            if distance <= self.gas_probe_arrival_tolerance:
                self._start_source_alignment(reached_best=True)
            elif now >= self.gas_probe_deadline:
                self._start_source_alignment(reached_best=False)
        elif self.gas_state == 'PROBE_ALIGN_SOURCE':
            yaw_error = math.atan2(
                math.sin(self.gas_probe_target_yaw - self.robot_yaw),
                math.cos(self.gas_probe_target_yaw - self.robot_yaw))
            if abs(yaw_error) <= self.gas_probe_turn_tolerance:
                self._finish_probe_approach(reached=True, align_note='카메라 정면 정렬 완료')
            elif now >= self.gas_probe_deadline:
                self._finish_probe_approach(reached=True, align_note='정렬 시간 초과로 현 각도 정지')

    def odom_cb(self, msg):
        """`/odom` 자세를 TF로 `/map` 좌표계에 맞춰 갱신하고 궤적 버퍼에 저장한다."""
        ox = msg.pose.pose.position.x
        oy = msg.pose.pose.position.y
        oyaw = self._quat_to_yaw(msg.pose.pose.orientation)
        self.robot_x, self.robot_y, self.robot_yaw = self._transform_odom_to_map(
            ox, oy, oyaw, msg.header.frame_id, msg.child_frame_id
        )

        if self.gas_state == 'EXPLORING':
            now = time.monotonic()
            if (not self.odom_history
                    or (now - self.odom_history[-1][0]) >= 0.1
                    or math.hypot(
                        self.robot_x - self.odom_history[-1][1],
                        self.robot_y - self.odom_history[-1][2]) >= 0.05):
                self.odom_history.append((now, self.robot_x, self.robot_y))
            cutoff = now - self.gas_odom_history_sec
            while len(self.odom_history) > 1 and self.odom_history[0][0] < cutoff:
                self.odom_history.popleft()

        if not self.visited_breadcrumbs or math.hypot(
            self.robot_x - self.visited_breadcrumbs[-1][0],
            self.robot_y - self.visited_breadcrumbs[-1][1]
        ) > 0.5:
            self.visited_breadcrumbs.append((self.robot_x, self.robot_y))
        self._update_probe_motion()

    def is_blacklisted(self, x, y):
        """실패한 목표 주변 1.1m 안에 후보 좌표가 있는지 확인한다."""
        for bx, by in self.blacklist:
            if math.hypot(x - bx, y - by) < 1.1:
                return True
        return False

    def is_covered_by_sensor(self, x, y):
        """후보 좌표가 기존 방문 위치의 1.5m 센서 커버리지 안인지 확인한다."""
        for vx, vy in self.visited_breadcrumbs:
            if math.hypot(x - vx, y - vy) < self.sensor_radius:
                return True
        return False

    def map_cb(self, msg):
        """`/map`을 저장하고 탐색 상태일 때 다음 프론티어 목표를 고른다."""
        self.latest_map_msg = msg

        if self.gas_state != 'EXPLORING':
            return

        now = time.time()

        if self.target_point is not None:
            dist_to_target = math.hypot(
                self.target_point[0] - self.robot_x,
                self.target_point[1] - self.robot_y
            )
            if dist_to_target < 0.8:
                self.get_logger().info(f'목표 도달 완료! 다음 구역으로 이동합니다. ({self.mode})')
                self.target_point = None
            elif now - self.target_lock_time > 7.0:
                self.blacklist.append(self.target_point)
                self.target_point = None
            else:
                return

        w, h = msg.info.width, msg.info.height
        res = msg.info.resolution
        ox, oy = msg.info.origin.position.x, msg.info.origin.position.y
        grid = np.array(msg.data, dtype=np.int8).reshape((h, w))

        free_mask = (grid >= 0) & (grid <= self.map_free_max_value)
        unknown_mask = (grid == -1)
        obstacle_mask = (grid > 50)

        obs_near = obstacle_mask.copy()
        for _ in range(6):
            obs_near |= (
                np.roll(obs_near, 1, axis=0) | np.roll(obs_near, -1, axis=0) |
                np.roll(obs_near, 1, axis=1) | np.roll(obs_near, -1, axis=1)
            )
        safe_free_mask = free_mask & (~obs_near)

        up = np.roll(unknown_mask, -1, axis=0)
        down = np.roll(unknown_mask, 1, axis=0)
        left = np.roll(unknown_mask, -1, axis=1)
        right = np.roll(unknown_mask, 1, axis=1)

        frontier_mask = safe_free_mask & (up | down | left | right)
        fy, fx = np.where(frontier_mask)

        best_target = None
        best_score = -999.0

        if len(fx) > 12:
            self.mode = 'EXPLORE_FRONTIER'
            wx = ox + (fx + 0.5) * res
            wy = oy + (fy + 0.5) * res
            dists = np.hypot(wx - self.robot_x, wy - self.robot_y)

            for i in range(0, len(wx), 5):
                d = dists[i]
                if d < 1.2 or d > 7.0 or self.is_blacklisted(wx[i], wy[i]):
                    continue
                angle_to_p = math.atan2(wy[i] - self.robot_y, wx[i] - self.robot_x)
                angle_diff = abs(math.atan2(math.sin(angle_to_p - self.robot_yaw), math.cos(angle_to_p - self.robot_yaw)))
                score = -abs(d - 2.5) - (1.5 * angle_diff)
                if score > best_score:
                    best_score = score
                    best_target = (wx[i], wy[i])

        if best_target is None:
            if self.mode == 'EXPLORE_FRONTIER':
                self.mode = 'PATROL_UNCOVERED'
                self.blacklist.clear()
                self.get_logger().info(
                    f'[Phase 2 전환] 1차 맵핑 완료! 미탐색 사각지대({self.patrol_cycle}회차)를 탐색합니다.'
                )

            sy, sx = np.where(safe_free_mask)
            if len(sx) == 0:
                return

            for i in range(0, len(sx), 15):
                px = ox + (sx[i] + 0.5) * res
                py = oy + (sy[i] + 0.5) * res
                d = math.hypot(px - self.robot_x, py - self.robot_y)

                if d < 1.0 or self.is_blacklisted(px, py) or self.is_covered_by_sensor(px, py):
                    continue

                angle_to_p = math.atan2(py - self.robot_y, px - self.robot_x)
                angle_diff = abs(math.atan2(math.sin(angle_to_p - self.robot_yaw), math.cos(angle_to_p - self.robot_yaw)))
                score = -d - (1.0 * angle_diff)
                if score > best_score:
                    best_score = score
                    best_target = (px, py)

            if best_target is None:
                self.patrol_cycle += 1
                self.clear_all_markers()
                self.visited_breadcrumbs.clear()
                self.visited_breadcrumbs.append((self.robot_x, self.robot_y))
                self.blacklist.clear()
                self.get_logger().info(
                    f'[전 구역 스캔 완료] 마커를 초기화하고 {self.patrol_cycle}회차 정기 순찰을 시작합니다!'
                )
                return

        self.target_point = best_target
        self.target_lock_time = now
        self.get_logger().info(f'[{self.mode}] 새 목표 설정: ({best_target[0]:.2f}, {best_target[1]:.2f})')

    def scan_cb(self, msg):
        """`/scan` 거리와 현재 목표를 이용해 한 번의 `/cmd_vel`을 계산한다."""
        self.latest_scan_msg = msg

        if self.gas_state in (
            'INITIALIZING', 'CONFIRMING', 'PROBE_SETTLING', 'PROBE_SAMPLING', 'GAS_STOPPED'):
            self.cmd_pub.publish(Twist())
            return

        if not msg.ranges:
            return

        front_dist = self._get_sector_dist(msg, 0.0, 20.0)
        left_dist = self._get_sector_dist(msg, 55.0, 30.0)
        right_dist = self._get_sector_dist(msg, -55.0, 30.0)

        # 최종 카메라 정면 회전 정렬 상태
        if self.gas_state == 'PROBE_ALIGN_SOURCE':
            if min(front_dist, left_dist, right_dist) < self.gas_probe_rotate_clearance:
                self.gas_probe_obstacle_hits += 1
                self.cmd_pub.publish(Twist())
                if self.gas_probe_obstacle_hits >= 3:
                    self._finish_probe_approach(reached=True, align_note='인근 장애물로 현 각도 정지')
                return
            self.gas_probe_obstacle_hits = 0
            yaw_error = math.atan2(
                math.sin(self.gas_probe_target_yaw - self.robot_yaw),
                math.cos(self.gas_probe_target_yaw - self.robot_yaw))
            twist = Twist()
            raw_z = max(-0.35, min(0.35, 1.2 * yaw_error))
            if abs(raw_z) < 0.12:
                raw_z = 0.12 if yaw_error >= 0.0 else -0.12
            twist.angular.z = raw_z
            self.cmd_pub.publish(twist)
            return

        # 역추적 중 공간 확보용 단기 후진 탈출 스텝 실행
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
            yaw_error = math.atan2(
                math.sin(self.gas_probe_target_yaw - self.robot_yaw),
                math.cos(self.gas_probe_target_yaw - self.robot_yaw))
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
            yaw_error = math.atan2(
                math.sin(target_yaw - self.robot_yaw),
                math.cos(target_yaw - self.robot_yaw))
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
            yaw_error = math.atan2(
                math.sin(target_yaw - self.robot_yaw),
                math.cos(target_yaw - self.robot_yaw))
            twist = Twist()
            if abs(yaw_error) > self.gas_probe_turn_tolerance:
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
                twist.linear.x = min(
                    self.gas_probe_max_speed,
                    max(self.gas_probe_min_speed, 0.6 * distance))
                twist.angular.z = max(-0.20, min(0.20, 0.9 * yaw_error))
            self.cmd_pub.publish(twist)
            return

        sector_angles = [-0.85, -0.42, 0.0, 0.42, 0.85]
        sectors = [
            self._get_sector_dist(msg, math.degrees(ang), 12.0)
            for ang in sector_angles
        ]
        open_space_angle = sector_angles[int(np.argmax(sectors))]

        twist = Twist()

        if self.backup_steps > 0:
            self.backup_steps -= 1
            twist.linear.x = -0.24
            twist.linear.y = 0.14 if self.turn_dir > 0 else -0.14
            twist.angular.z = 0.0
            self.prev_angular_z = 0.0
            self.cmd_pub.publish(twist)
            return

        if self.turn_steps > 0:
            self.turn_steps -= 1
            twist.linear.x = 0.0
            twist.angular.z = self.turn_dir * 0.85
            self.prev_angular_z = twist.angular.z
            self.cmd_pub.publish(twist)
            return

        self.stuck_counter += 1
        if self.stuck_counter >= 15:
            moved_dist = math.hypot(self.robot_x - self.last_check_x, self.robot_y - self.last_check_y)
            self.last_check_x = self.robot_x
            self.last_check_y = self.robot_y
            self.stuck_counter = 0

            if moved_dist < 0.05:
                if self.target_point is not None:
                    self.blacklist.append(self.target_point)
                    self.target_point = None
                self.turn_dir = 1.0 if left_dist >= right_dist else -1.0
                self.backup_steps = 12
                self.turn_steps = 12
                return

        if front_dist < 0.38 or left_dist < 0.24 or right_dist < 0.24:
            now_mono = time.monotonic()
            if now_mono - self.last_avoid_log_time >= 2.0:
                self.last_avoid_log_time = now_mono
                self.get_logger().info(
                    f'[탐색 장애물 회피 후진] front={front_dist:.2f}m, '
                    f'left={left_dist:.2f}m, right={right_dist:.2f}m'
                )
            self.turn_dir = 1.0 if left_dist >= right_dist else -1.0
            self.backup_steps = 8
            self.turn_steps = 10
            return

        if front_dist < 0.75:
            twist.linear.x = 0.08
            raw_angular = 0.85 if left_dist >= right_dist else -0.85
        else:
            twist.linear.x = 0.26
            if self.target_point is not None:
                tx, ty = self.target_point
                target_yaw = math.atan2(ty - self.robot_y, tx - self.robot_x)
                angle_err = math.atan2(math.sin(target_yaw - self.robot_yaw), math.cos(target_yaw - self.robot_yaw))
                raw_angular = (0.60 * angle_err) + (0.40 * open_space_angle)
            else:
                raw_angular = 0.65 * open_space_angle

            if right_dist < 0.55:
                raw_angular += 0.55 * (0.55 - right_dist)
            if left_dist < 0.55:
                raw_angular -= 0.55 * (0.55 - left_dist)

        smoothed_angular = (0.55 * self.prev_angular_z) + (0.45 * raw_angular)
        twist.angular.z = max(-0.75, min(0.75, smoothed_angular))
        self.prev_angular_z = twist.angular.z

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
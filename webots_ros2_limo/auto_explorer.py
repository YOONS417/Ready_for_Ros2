from collections import deque
import math
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid, Odometry
from geometry_msgs.msg import Point, Twist
from std_msgs.msg import Float32MultiArray, UInt16
from visualization_msgs.msg import Marker, MarkerArray


class SmoothCoverageExplorer(Node):
    """실시간 지도 frontier를 탐색하고 SCD30 CO2 신호를 따라 역추적 이동을 수행한다.

    입력은 `/scan` 장애물 거리, `/map` SLAM 점유격자, `/odom` 자세,
    `/gas/scd30/co2` 이산화탄소 농도(ppm), `/gas/scd30/thresholds` 임계값이다.
    지속 감지 시 1번째 정지 측정 -> 과거 경유점 역순 복귀 후 2번째 정지 측정을
    수행하고, 3~6번째 위치는 가우시안 프로세스(GP) 예측 농도·신뢰도·공간 Gradient와
    점유 격자 장애물 정보를 결합해 스스로 목표 지점을 선정하며 누출원에 근접한다.
    """

    def __init__(self):
        """ROS 연결, 가스 정지 기준, GP 역추적 파라미터와 마커 타이머를 초기화한다."""
        super().__init__('auto_explorer')

        scan_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)

        # 입력: 라이다 거리 배열(/scan), SLAM 격자(/map), 휠/IMU 추정 자세(/odom).
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_cb, scan_qos)
        self.map_sub = self.create_subscription(OccupancyGrid, '/map', self.map_cb, 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        # 출력: 탐색 속도 명령(/cmd_vel). 가스 정지 시 이 노드가 0 속도를 발행한다.
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # SCD30 CO2 기본 및 역순 복귀 파라미터 (단위: ppm, m, sec)
        self.declare_parameter('gas_co2_topic', '/gas/scd30/co2')
        self.declare_parameter('gas_threshold_topic', '/gas/scd30/thresholds')
        self.declare_parameter('gas_confirm_samples', 2)
        self.declare_parameter('gas_probe_settle_sec', 6.0)
        self.declare_parameter('gas_probe_sample_count', 5)
        self.declare_parameter('gas_total_measurements', 6)  # 1(초기) + 1(역순복귀) + 4(GP 탐색) = 총 6회
        self.declare_parameter('gas_probe_arrival_tolerance', 0.05)
        self.declare_parameter('gas_probe_turn_tolerance', 0.08)
        self.declare_parameter('gas_probe_move_timeout_sec', 20.0)
        self.declare_parameter('gas_probe_max_speed', 0.16)
        self.declare_parameter('gas_probe_min_speed', 0.04)
        self.declare_parameter('gas_sensor_lag_sec', 5.0)
        self.declare_parameter('gas_odom_history_sec', 30.0)
        self.declare_parameter('gas_backtrack_waypoint_spacing', 0.25)
        self.declare_parameter('gas_backtrack_waypoint_tolerance', 0.15)
        self.declare_parameter('gas_backtrack_min_distance', 0.15)

        # 가우시안 프로세스(GP) + Gradient 탐색 파라미터
        self.declare_parameter('gp_length_scale', 0.9)           # RBF 커널 공간 길이 척도 (m)
        self.declare_parameter('gp_signal_std', 250.0)           # 신호 사전 표준편차 (ppm)
        self.declare_parameter('gp_noise_std', 30.0)             # 센서 기본 관측 노이즈 (ppm)
        self.declare_parameter('gp_beta_initial', 2.2)           # 3번째 위치(N=2 공선성 해소) 불확실성 가중치
        self.declare_parameter('gp_beta_final', 0.4)             # 후반부(수렴 단계) 불확실성 가중치
        self.declare_parameter('gp_gradient_weight', 90.0)       # 공간 Gradient 방향 정렬 가중치 (ppm)
        self.declare_parameter('gp_step_radii', [0.35, 0.65])    # 후보 반경 목록 (m)
        self.declare_parameter('gp_candidate_angles_deg', 24)    # 원주 방향 후보 분할 수 (15도 간격)
        self.declare_parameter('gp_min_sample_separation', 0.18) # 이미 측정한 지점과 최소 이격 거리 (m)
        self.declare_parameter('gp_obstacle_clearance', 0.32)    # 장애물 셀로부터 최소 안전 거리 (m)
        self.declare_parameter('gp_fallback_step', 0.35)         # GP 후보 생성 불가 시 대체 이동 거리 (m)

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
                or self.gas_backtrack_min_distance < 0.0):
            raise ValueError('gas probe speed or backtrack parameters are invalid')
        if (self.gp_length_scale <= 0.0 or self.gp_signal_std <= 0.0
                or self.gp_noise_std <= 0.0 or not self.gp_step_radii
                or any(r <= 0.0 for r in self.gp_step_radii)
                or self.gp_candidate_angles_deg < 4
                or self.gp_min_sample_separation < 0.0
                or self.gp_obstacle_clearance < 0.0):
            raise ValueError('Gaussian Process parameters are invalid')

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

        # GP 사후 모델 캐시 및 후보 시각화용 데이터
        self.gp_model = None
        self.gp_last_candidates = []      # [(x, y, score), ...]
        self.gp_predicted_peak = None     # (x, y)

        # 최근 탐색 궤적(타임스탬프, x, y) 및 역순 복귀 경유점 목록
        self.odom_history = deque()
        self.gas_backtrack_waypoints = []

        # 최신 OccupancyGrid 캐시 (GP 후보 장애물 필터링용)
        self.latest_map_msg = None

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

        # 0.5초마다 RViz 마커 업데이트
        self.marker_timer = self.create_timer(0.5, self.publish_markers)

        self.get_logger().info(
            f'[SCD30 + GP/Gradient] 프론티어 탐색 노드를 시작합니다! '
            f'(CO2 토픽: {self.gas_co2_topic}, 총 측정 횟수: {self.gas_total_measurements}회)'
        )

    def publish_markers(self):
        """방문 궤적, 역추적 경유점, GP 측정 지점·후보·추정 피크를 RViz에 발행한다."""
        marker_array = MarkerArray()
        now = self.get_clock().now().to_msg()

        # 1. 지나온 궤적(가스 센서 감지 반경)을 초록색 반투명 원판으로 표시
        for i, (vx, vy) in enumerate(self.visited_breadcrumbs):
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = now
            m.ns = 'sensor_coverage'
            m.id = i
            m.type = Marker.CYLINDER
            m.action = Marker.ADD
            m.pose.position.x = float(vx)
            m.pose.position.y = float(vy)
            m.pose.position.z = 0.01
            m.pose.orientation.w = 1.0
            m.scale.x = self.sensor_radius * 2.0
            m.scale.y = self.sensor_radius * 2.0
            m.scale.z = 0.02
            m.color.r = 0.1
            m.color.g = 0.9
            m.color.b = 0.3
            m.color.a = 0.18
            marker_array.markers.append(m)

        # 2. 현재 향하고 있는 목표 지점을 노란색 구(Sphere)로 표시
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
            tm.color.a = 0.9
            marker_array.markers.append(tm)

        # 3. 역순 복귀 경유점 경로를 하늘색 선(LINE_STRIP)으로 표시
        bt = Marker()
        bt.header.frame_id = 'map'
        bt.header.stamp = now
        bt.ns = 'backtrack_path'
        bt.id = 9998
        if self.gas_backtrack_waypoints:
            bt.type = Marker.LINE_STRIP
            bt.action = Marker.ADD
            bt.scale.x = 0.06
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

        # 4. 정지 측정 완료 지점들 (주황색 큐브)
        sm = Marker()
        sm.header.frame_id = 'map'
        sm.header.stamp = now
        sm.ns = 'gp_sample_points'
        sm.id = 9997
        if self.gas_probe_history:
            sm.type = Marker.CUBE_LIST
            sm.action = Marker.ADD
            sm.scale.x = 0.14
            sm.scale.y = 0.14
            sm.scale.z = 0.14
            sm.color.r = 1.0
            sm.color.g = 0.45
            sm.color.b = 0.0
            sm.color.a = 0.95
            for item in self.gas_probe_history:
                px, py = item['position']
                sm.points.append(Point(x=float(px), y=float(py), z=0.10))
        else:
            sm.action = Marker.DELETE
        marker_array.markers.append(sm)

        # 5. GP가 평가한 국소 후보점들 (보라색 작은 점군)
        cm = Marker()
        cm.header.frame_id = 'map'
        cm.header.stamp = now
        cm.ns = 'gp_candidates'
        cm.id = 9996
        if self.gp_last_candidates:
            cm.type = Marker.SPHERE_LIST
            cm.action = Marker.ADD
            cm.scale.x = 0.07
            cm.scale.y = 0.07
            cm.scale.z = 0.07
            cm.color.r = 0.7
            cm.color.g = 0.3
            cm.color.b = 1.0
            cm.color.a = 0.65
            for cx, cy, _ in self.gp_last_candidates:
                cm.points.append(Point(x=float(cx), y=float(cy), z=0.06))
        else:
            cm.action = Marker.DELETE
        marker_array.markers.append(cm)

        # 6. GP 사후 평균이 예측한 누출원 피크 위치 (빨간색 구)
        pm = Marker()
        pm.header.frame_id = 'map'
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
            pm.scale.x = 0.24
            pm.scale.y = 0.24
            pm.scale.z = 0.24
            pm.color.r = 1.0
            pm.color.g = 0.1
            pm.color.b = 0.1
            pm.color.a = 0.95
        else:
            pm.action = Marker.DELETE
        marker_array.markers.append(pm)

        self.marker_pub.publish(marker_array)

    def clear_all_markers(self):
        """순찰 회차를 초기화할 때 RViz의 이전 coverage 마커를 삭제한다."""
        marker_array = MarkerArray()
        m = Marker()
        m.header.frame_id = 'map'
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

    def _is_point_safe_on_map(self, wx, wy):
        """/map 점유 격자 기준으로 후보 좌표가 자유 공간이며 장애물에서 충분히 떨어져 있는지 확인한다."""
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
        if cell_val != 0:
            return False

        margin = max(1, int(math.ceil(self.gp_obstacle_clearance / res)))
        x0 = max(0, gx - margin)
        x1 = min(w, gx + margin + 1)
        y0 = max(0, gy - margin)
        y1 = min(h, gy + margin + 1)
        patch = grid[y0:y1, x0:x1]
        if np.any(patch > 50):
            return False

        return True

    def _select_next_gp_target(self):
        """GP 예측 농도·신뢰도(불확실성)·공간 Gradient를 결합해 다음 측정 목표 좌표를 고른다."""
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

        raw_candidates = []
        angles = np.linspace(0.0, 2.0 * math.pi, self.gp_candidate_angles_deg, endpoint=False)
        for anchor in anchors:
            for radius in self.gp_step_radii:
                for theta in angles:
                    cx = float(anchor[0] + radius * math.cos(theta))
                    cy = float(anchor[1] + radius * math.sin(theta))
                    raw_candidates.append((cx, cy))

        sampled_pts = [item['position'] for item in self.gas_probe_history]
        safe_candidates = []
        for cx, cy in raw_candidates:
            if math.hypot(cx - self.robot_x, cy - self.robot_y) < self.gp_min_sample_separation:
                continue
            if any(math.hypot(cx - sx, cy - sy) < self.gp_min_sample_separation for sx, sy in sampled_pts):
                continue
            if not self._is_point_safe_on_map(cx, cy):
                continue
            safe_candidates.append((cx, cy))

        if not safe_candidates:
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
            f'[GP 의사결정 #{n_samples + 1}] beta={beta:.2f}, |grad|={grad_norm:.1f} ppm/m | '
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
            f'>>> [2/{self.gas_total_measurements}번째 위치(약 {self.gas_sensor_lag_sec:.0f}초 전 지점)로 역순 복귀 시작] '
            f'경유점 {len(self.gas_backtrack_waypoints)}개, 총거리 {total_dist:.2f}m, '
            f'목표: ({final_x:.2f}, {final_y:.2f})'
        )

    def _start_fallback_forward_move(self):
        """역순 복귀 경로가 짧거나 GP 후보가 없을 때 현재 방향으로 소폭 전진한다."""
        self.gas_probe_last_move_heading = self.robot_yaw
        target = (
            self.robot_x + self.gp_fallback_step * math.cos(self.robot_yaw),
            self.robot_y + self.gp_fallback_step * math.sin(self.robot_yaw),
        )
        self._start_move_to_target(target, label='대체 전방 탐색')

    def _start_move_to_target(self, target_xy, label='GP 목표'):
        """지정된 목표 좌표 target_xy=(x, y)로 정렬 및 이동을 시작한다."""
        self.target_point = (float(target_xy[0]), float(target_xy[1]))
        self.gas_probe_move_count += 1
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

    def _process_probe_sample(self):
        """정지 샘플 5개를 기록하고, 총 6회 측정 전까지 역순 복귀 또는 GP+Gradient 이동을 실행한다."""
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
            self._fit_gaussian_process()
            self._finish_adaptive_search()
            return

        if measured_count == 1:
            if self.gas_backtrack_waypoints:
                self._start_backtrack_move()
            else:
                self.get_logger().info(
                    '복귀할 과거 이동 경로가 짧아 2번째 위치는 전방 근거리 지점으로 이동합니다.'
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
        """총 6회 측정을 마치면 실측 최고 농도 위치로 이동해 최종 정지한다."""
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
            self._finish_probe_approach(reached=True)
            return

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

    def _finish_probe_approach(self, reached):
        """최종 누출원 추정 지점에 도착하거나 timeout이 되면 정지 상태를 유지한다."""
        self.gas_state = 'GAS_STOPPED'
        self.target_point = None
        self.gas_backtrack_waypoints.clear()
        self._clear_motion_state()
        self.cmd_pub.publish(Twist())
        if reached:
            self.get_logger().error(
                'Reached the best-measured gas source position; staying stopped')
        else:
            self.get_logger().error(
                'Could not reach the best-measured position before timeout; '
                'staying stopped')

    def _update_probe_motion(self):
        """Odometry 기준 목표 도착/경유점 전환/timeout을 처리해 측정 또는 정지 상태로 넘긴다."""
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
                self._finish_probe_approach(reached=True)
            elif now >= self.gas_probe_deadline:
                self._finish_probe_approach(reached=False)

    def odom_cb(self, msg):
        """`/odom` 자세를 갱신하고 최근 궤적 버퍼 및 방문 목록에 저장한다."""
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.robot_yaw = math.atan2(siny_cosp, cosy_cosp)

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

        free_mask = (grid == 0)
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
                    f'[Phase 2 전환] 1차 맵핑 완료! 초록색 마커가 닿지 않은 사각지대({self.patrol_cycle}회차)를 탐색합니다.'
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
        if self.gas_state in (
            'INITIALIZING', 'CONFIRMING', 'PROBE_SETTLING', 'PROBE_SAMPLING', 'GAS_STOPPED'):
            self.cmd_pub.publish(Twist())
            return

        n = len(msg.ranges)
        if n == 0:
            return
        c = n // 2

        def get_clean(arr):
            valid = [r for r in arr if not math.isnan(r) and not math.isinf(r) and r > 0.02]
            return valid if valid else [10.0]

        front_dist = min(get_clean(msg.ranges[max(0, c - 35) : min(n, c + 35)]))
        left_dist = min(get_clean(msg.ranges[min(n, c + 35) : min(n, c + 105)]))
        right_dist = min(get_clean(msg.ranges[max(0, c - 105) : max(0, c - 35)]))

        if self.gas_state == 'PROBE_TURNING':
            if min(front_dist, left_dist, right_dist) < 0.25:
                self._stop_adaptive_search(
                    'obstacle too close to safely rotate in place')
                return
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
                if min(front_dist, left_dist, right_dist) < 0.20:
                    self._stop_adaptive_search(
                        'obstacle too close to rotate during backtrack')
                    return
                twist.angular.z = max(-0.4, min(0.4, 1.1 * yaw_error))
            else:
                if front_dist < 0.30:
                    self._stop_adaptive_search(
                        'obstacle too close during backtrack movement')
                    return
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
                if min(front_dist, left_dist, right_dist) < 0.20:
                    self._stop_adaptive_search(
                        'obstacle too close to align during GP probe')
                    return
                twist.angular.z = max(-0.4, min(0.4, 1.1 * yaw_error))
            else:
                if front_dist < 0.30:
                    self._stop_adaptive_search(
                        'obstacle too close during GP probe movement')
                    return
                twist.linear.x = min(
                    self.gas_probe_max_speed,
                    max(self.gas_probe_min_speed, 0.6 * distance))
                twist.angular.z = max(-0.20, min(0.20, 0.9 * yaw_error))
            self.cmd_pub.publish(twist)
            return

        sectors = [
            np.mean(get_clean(msg.ranges[max(0, c - 100) : max(0, c - 60)])),
            np.mean(get_clean(msg.ranges[max(0, c - 60) : max(0, c - 20)])),
            np.mean(get_clean(msg.ranges[max(0, c - 20) : min(n, c + 20)])),
            np.mean(get_clean(msg.ranges[min(n, c + 20) : min(n, c + 60)])),
            np.mean(get_clean(msg.ranges[min(n, c + 60) : min(n, c + 100)]))
        ]
        sector_angles = [-0.85, -0.42, 0.0, 0.42, 0.85]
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
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
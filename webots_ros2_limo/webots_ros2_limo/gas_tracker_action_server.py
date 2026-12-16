#!/usr/bin/env python3
"""Phase 3(SCD30 GP+Gradient 가스 역추적 + A* 최고점 복귀 + 카메라 정면 정렬) Action/Service Server.

- Action Server : /track_gas_source  (limo_gas_interfaces/action/TrackGasSource)
- Service Server: /gas/reset_tracker (std_srvs/srv/Trigger)
- Topics (Sub)  : /scan, /map, /odom, /tf, /gas/scd30/co2, /gas/scd30/thresholds
- Topics (Pub)  : /cmd_vel (파라미터 cmd_vel_topic), /coverage_markers, /plan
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
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time

from geometry_msgs.msg import Point, PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import ColorRGBA, Float32MultiArray, UInt16
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from limo_gas_interfaces.action import TrackGasSource

try:
    import tf2_ros
except ImportError:
    tf2_ros = None


class GasTrackerActionServer(Node):
    """2D RBF GP + 해석적 공간 기울기 기반 SCD30 가스 누출원 역추적 Action/Service 서버."""

    def __init__(self):
        super().__init__('gas_tracker_action_server')
        self.cb_group = ReentrantCallbackGroup()
        self.state_lock = threading.RLock()

        # 파라미터 선언 (auto_explorer Phase 3 파라미터 100% 호환)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('robot_base_frame', 'base_link')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('gas_co2_topic', '/gas/scd30/co2')
        self.declare_parameter('gas_threshold_topic', '/gas/scd30/thresholds')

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
        self.declare_parameter('gas_align_min_peak_dist', 0.22)
        self.declare_parameter('gas_align_use_lidar_object', True)

        self.declare_parameter('gp_length_scale', 0.65)
        self.declare_parameter('gp_signal_std', 250.0)
        self.declare_parameter('gp_noise_std', 30.0)
        self.declare_parameter('gp_beta_initial', 0.80)
        self.declare_parameter('gp_beta_final', 0.10)
        self.declare_parameter('gp_gradient_weight', 110.0)
        self.declare_parameter('gp_step_radii', [0.28, 0.45, 0.62])
        self.declare_parameter('gp_candidate_angles_deg', 24)
        self.declare_parameter('gp_min_sample_separation', 0.18)
        self.declare_parameter('gp_trend_saturation_radius', 0.85)
        self.declare_parameter('gp_obstacle_clearance', 0.26)
        self.declare_parameter('gp_fallback_step', 0.25)
        self.declare_parameter('map_free_max_value', 45)

        self.declare_parameter('gp_viz_grid_spacing', 0.25)
        self.declare_parameter('gp_viz_radius', 3.5)
        self.declare_parameter('gp_viz_uncertainty_ratio', 0.72)
        self.declare_parameter('gp_viz_prob_threshold', 0.30)

        self.map_frame = str(self.get_parameter('map_frame').value).lstrip('/')
        self.robot_base_frame = str(self.get_parameter('robot_base_frame').value).lstrip('/')
        self.cmd_vel_topic = str(self.get_parameter('cmd_vel_topic').value)
        self.gas_co2_topic = str(self.get_parameter('gas_co2_topic').value)
        self.gas_threshold_topic = str(self.get_parameter('gas_threshold_topic').value)

        self.default_settle_sec = float(self.get_parameter('gas_probe_settle_sec').value)
        self.default_sample_count = int(self.get_parameter('gas_probe_sample_count').value)
        self.default_total_measurements = int(self.get_parameter('gas_total_measurements').value)
        self.default_lag_sec = float(self.get_parameter('gas_sensor_lag_sec').value)
        self.default_align_enabled = bool(self.get_parameter('gas_align_source_enabled').value)

        self.gas_probe_settle_sec = self.default_settle_sec
        self.gas_probe_sample_count = self.default_sample_count
        self.gas_total_measurements = self.default_total_measurements
        self.gas_sensor_lag_sec = self.default_lag_sec
        self.gas_align_source_enabled = self.default_align_enabled

        self.gas_probe_arrival_tolerance = float(self.get_parameter('gas_probe_arrival_tolerance').value)
        self.gas_probe_turn_tolerance = float(self.get_parameter('gas_probe_turn_tolerance').value)
        self.gas_probe_move_timeout_sec = float(self.get_parameter('gas_probe_move_timeout_sec').value)
        self.gas_probe_max_speed = float(self.get_parameter('gas_probe_max_speed').value)
        self.gas_probe_min_speed = float(self.get_parameter('gas_probe_min_speed').value)
        self.gas_odom_history_sec = float(self.get_parameter('gas_odom_history_sec').value)
        self.gas_backtrack_waypoint_spacing = float(self.get_parameter('gas_backtrack_waypoint_spacing').value)
        self.gas_backtrack_waypoint_tolerance = float(self.get_parameter('gas_backtrack_waypoint_tolerance').value)
        self.gas_backtrack_min_distance = float(self.get_parameter('gas_backtrack_min_distance').value)
        self.gas_probe_rotate_clearance = float(self.get_parameter('gas_probe_rotate_clearance').value)
        self.gas_probe_move_clearance = float(self.get_parameter('gas_probe_move_clearance').value)
        self.scan_min_valid_range = float(self.get_parameter('scan_min_valid_range').value)
        self.gas_align_grid_radius = float(self.get_parameter('gas_align_grid_radius').value)
        self.gas_align_min_peak_dist = float(self.get_parameter('gas_align_min_peak_dist').value)
        self.gas_align_use_lidar_object = bool(self.get_parameter('gas_align_use_lidar_object').value)

        self.gp_length_scale = float(self.get_parameter('gp_length_scale').value)
        self.gp_signal_std = float(self.get_parameter('gp_signal_std').value)
        self.gp_noise_std = float(self.get_parameter('gp_noise_std').value)
        self.gp_beta_initial = float(self.get_parameter('gp_beta_initial').value)
        self.gp_beta_final = float(self.get_parameter('gp_beta_final').value)
        self.gp_gradient_weight = float(self.get_parameter('gp_gradient_weight').value)
        self.gp_step_radii = [float(r) for r in self.get_parameter('gp_step_radii').value]
        self.gp_candidate_angles_deg = int(self.get_parameter('gp_candidate_angles_deg').value)
        self.gp_min_sample_separation = float(self.get_parameter('gp_min_sample_separation').value)
        self.gp_trend_saturation_radius = float(self.get_parameter('gp_trend_saturation_radius').value)
        self.gp_obstacle_clearance = float(self.get_parameter('gp_obstacle_clearance').value)
        self.gp_fallback_step = float(self.get_parameter('gp_fallback_step').value)
        self.map_free_max_value = int(self.get_parameter('map_free_max_value').value)

        self.gp_viz_grid_spacing = float(self.get_parameter('gp_viz_grid_spacing').value)
        self.gp_viz_radius = float(self.get_parameter('gp_viz_radius').value)
        self.gp_viz_uncertainty_ratio = float(self.get_parameter('gp_viz_uncertainty_ratio').value)
        self.gp_viz_prob_threshold = float(self.get_parameter('gp_viz_prob_threshold').value)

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

        # 가스 센서 및 역추적 내부 상태
        self.gas_baseline = 0.0
        self.gas_co2_stop_threshold = None
        self.gas_co2_release_threshold = None
        self.latest_co2 = 0.0

        self.tracking_active = False
        self.gas_state = 'IDLE'
        self.finish_success = False
        self.finish_reason = ''

        self.odom_history = deque()
        self.gas_backtrack_waypoints = []
        self.probe_approach_waypoints = []
        self.gas_probe_readings = []
        self.gas_probe_history = []
        self.gas_probe_best_co2 = 0.0
        self.gas_probe_best_position = None
        self.gas_probe_move_count = 0
        self.gas_probe_last_move_heading = 0.0
        self.gas_probe_settle_started = 0.0
        self.gas_probe_deadline = 0.0
        self.gas_probe_target_yaw = 0.0
        self.target_point = None

        self.gas_probe_obstacle_hits = 0
        self.gas_probe_escape_steps = 0
        self.gas_probe_escape_attempts = 0
        self.gas_probe_replan_count = 0
        self.gas_probe_blocked_targets = []

        self.gp_model = None
        self.gp_last_candidates = []
        self.gp_predicted_peak = None
        self.gp_viz_active = False

        self.latest_map_msg = None
        self.latest_scan_msg = None

        # 구독 / 발행
        scan_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        threshold_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(LaserScan, '/scan', self.scan_cb, scan_qos, callback_group=self.cb_group)
        self.create_subscription(OccupancyGrid, '/map', self.map_cb, 10, callback_group=self.cb_group)
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10, callback_group=self.cb_group)
        self.create_subscription(UInt16, self.gas_co2_topic, self.gas_co2_cb, 10, callback_group=self.cb_group)
        self.create_subscription(
            Float32MultiArray, self.gas_threshold_topic, self.threshold_cb, threshold_qos, callback_group=self.cb_group
        )

        self.cmd_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/coverage_markers', 10)
        self.plan_pub = self.create_publisher(Path, '/plan', 10)

        # Action Server & Service Server
        self._action_server = ActionServer(
            self,
            TrackGasSource,
            '/track_gas_source',
            execute_callback=self.execute_track_cb,
            goal_callback=self.goal_cb,
            cancel_callback=self.cancel_cb,
            callback_group=self.cb_group,
        )
        self.reset_srv = self.create_service(
            Trigger, '/gas/reset_tracker', self.on_reset_tracker, callback_group=self.cb_group
        )

        self.create_timer(0.5, self.publish_markers, callback_group=self.cb_group)
        self.get_logger().info(
            f'[GasTrackerActionServer 시작] Action=/track_gas_source, '
            f'Service=/gas/reset_tracker, cmd_vel={self.cmd_vel_topic}'
        )

    # ------------------------------------------------------------------
    # Action / Service 콜백
    # ------------------------------------------------------------------
    def goal_cb(self, _goal_request):
        with self.state_lock:
            if self.tracking_active:
                self.get_logger().warning('이미 /track_gas_source Goal이 실행 중이어서 거절합니다.')
                return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def cancel_cb(self, _goal_handle):
        self.get_logger().warning('/track_gas_source 취소 요청 수신 -> 즉시 정지')
        return CancelResponse.ACCEPT

    def on_reset_tracker(self, _req, res):
        with self.state_lock:
            if self.tracking_active:
                res.success = False
                res.message = '역추적 실행 중에는 초기화할 수 없습니다. 먼저 Action을 취소하세요.'
                return res
            self._reset_internal_state()
        self.clear_all_markers()
        res.success = True
        res.message = 'GP 모델, 측정 이력 및 차단 목록을 초기화했습니다.'
        self.get_logger().info(res.message)
        return res

    def _reset_internal_state(self):
        self.gas_state = 'IDLE'
        self.target_point = None
        self.gas_backtrack_waypoints.clear()
        self.probe_approach_waypoints.clear()
        self.gas_probe_readings.clear()
        self.gas_probe_history.clear()
        self.gas_probe_blocked_targets.clear()
        self.gas_probe_best_co2 = 0.0
        self.gas_probe_best_position = None
        self.gas_probe_move_count = 0
        self.gp_model = None
        self.gp_last_candidates = []
        self.gp_predicted_peak = None
        self.finish_success = False
        self.finish_reason = ''
        self._reset_probe_recovery_for_new_step()

    def execute_track_cb(self, goal_handle):
        req = goal_handle.request
        now = time.monotonic()

        with self.state_lock:
            self.gas_total_measurements = int(req.total_measurements) if req.total_measurements >= 2 else self.default_total_measurements
            self.gas_sensor_lag_sec = float(req.sensor_lag_sec) if req.sensor_lag_sec >= 0.0 else self.default_lag_sec
            self.gas_probe_settle_sec = float(req.settle_sec) if req.settle_sec >= 0.0 else self.default_settle_sec
            self.gas_probe_sample_count = int(req.sample_count) if req.sample_count >= 1 else self.default_sample_count
            self.gas_align_source_enabled = bool(req.align_camera_to_source)

            self._reset_internal_state()
            self.gas_backtrack_waypoints = self._build_backtrack_waypoints(now)
            self.gas_state = 'PROBE_SETTLING'
            self.gas_probe_settle_started = now
            self.tracking_active = True

        self.cmd_pub.publish(Twist())
        self.get_logger().warning('================================================================')
        self.get_logger().warning(
            f'>>> [/track_gas_source 시작] 총 {self.gas_total_measurements}회 측정, '
            f'지연보상={self.gas_sensor_lag_sec:.1f}s (역순 경유점 {len(self.gas_backtrack_waypoints)}개) <<<'
        )
        self.get_logger().warning('================================================================')

        feedback = TrackGasSource.Feedback()
        result = TrackGasSource.Result()

        try:
            while rclpy.ok():
                if goal_handle.is_cancel_requested:
                    with self.state_lock:
                        self.tracking_active = False
                        self.gas_state = 'IDLE'
                        self.target_point = None
                    self.cmd_pub.publish(Twist())
                    goal_handle.canceled()
                    result.success = False
                    result.stop_reason = 'canceled'
                    result.source_pose = self._build_pose_stamped(self.robot_x, self.robot_y, self.robot_yaw)
                    result.peak_co2_ppm = float(self.gas_probe_best_co2)
                    result.completed_measurements = int(len(self.gas_probe_history))
                    return result

                with self.state_lock:
                    state = self.gas_state
                    feedback.current_fsm_state = state
                    feedback.current_measurement_idx = int(len(self.gas_probe_history))
                    feedback.current_co2_ppm = float(self.latest_co2)
                    feedback.best_co2_ppm = float(self.gas_probe_best_co2)
                    if self.target_point is not None:
                        feedback.next_target = Point(
                            x=float(self.target_point[0]), y=float(self.target_point[1]), z=0.0
                        )
                    else:
                        feedback.next_target = Point(x=float(self.robot_x), y=float(self.robot_y), z=0.0)
                    done = (state == 'GAS_STOPPED')

                goal_handle.publish_feedback(feedback)

                if done:
                    self.cmd_pub.publish(Twist())
                    with self.state_lock:
                        self.tracking_active = False
                        best_pos = self.gas_probe_best_position or (self.robot_x, self.robot_y)
                        result.success = bool(self.finish_success)
                        result.stop_reason = self.finish_reason or 'completed'
                        result.source_pose = self._build_pose_stamped(best_pos[0], best_pos[1], self.robot_yaw)
                        result.peak_co2_ppm = float(self.gas_probe_best_co2)
                        result.completed_measurements = int(len(self.gas_probe_history))
                    if result.success:
                        goal_handle.succeed()
                    else:
                        goal_handle.abort()
                    return result

                time.sleep(0.2)
        finally:
            with self.state_lock:
                self.tracking_active = False
            self.cmd_pub.publish(Twist())

        result.success = False
        result.stop_reason = 'node_shutdown'
        return result

    def _build_pose_stamped(self, x, y, yaw):
        ps = PoseStamped()
        ps.header.frame_id = self.map_frame
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x = float(x)
        ps.pose.position.y = float(y)
        ps.pose.orientation.z = math.sin(yaw * 0.5)
        ps.pose.orientation.w = math.cos(yaw * 0.5)
        return ps

    # ------------------------------------------------------------------
    # 좌표 변환 · 라이다 · 지도 · A* 유틸리티
    # ------------------------------------------------------------------
    @staticmethod
    def _quat_to_yaw(q):
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    @staticmethod
    def _normalize_angle(rad):
        return math.atan2(math.sin(rad), math.cos(rad))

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
            return (tx + cos_t * ox - sin_t * oy, ty + sin_t * ox + cos_t * oy, self._normalize_angle(oyaw + tyaw))
        for candidate in (child_frame, self.robot_base_frame, 'base_link', 'base_footprint'):
            base_frame = (candidate or '').lstrip('/')
            if not base_frame:
                continue
            try:
                tf_msg = self.tf_buffer.lookup_transform(self.map_frame, base_frame, Time())
                return (
                    tf_msg.transform.translation.x,
                    tf_msg.transform.translation.y,
                    self._quat_to_yaw(tf_msg.transform.rotation),
                )
            except Exception:
                continue
        return ox, oy, oyaw

    def _get_robust_min(self, arr):
        valid = [
            r for r in arr
            if not math.isnan(r) and not math.isinf(r) and r > self.scan_min_valid_range
        ]
        if not valid:
            return 10.0
        valid.sort()
        return valid[min(2, len(valid) - 1)]

    def _get_sector_dist(self, msg, center_deg, half_width_deg):
        n = len(msg.ranges)
        if n == 0 or msg.angle_increment <= 0.0:
            return 10.0
        c_rad = math.radians(center_deg)
        hw_rad = math.radians(half_width_deg)
        if msg.angle_min >= 0.0 and c_rad < 0.0:
            c_rad += 2.0 * math.pi
        idx_start = int(round((c_rad - hw_rad - msg.angle_min) / msg.angle_increment))
        idx_end = int(round((c_rad + hw_rad - msg.angle_min) / msg.angle_increment)) + 1
        if (msg.angle_min <= -math.pi + 0.05 or msg.angle_min >= 0.0) and (idx_start < 0 or idx_end > n):
            subset = [msg.ranges[i % n] for i in range(idx_start, idx_end)]
        else:
            subset = list(msg.ranges[max(0, idx_start):min(n, idx_end)])
        return self._get_robust_min(subset)

    def _is_point_safe_on_map(self, wx, wy, clearance=None):
        msg = self.latest_map_msg
        if msg is None or msg.info.resolution <= 0.0:
            return True
        res, w, h = msg.info.resolution, msg.info.width, msg.info.height
        ox, oy = msg.info.origin.position.x, msg.info.origin.position.y
        gx, gy = int((wx - ox) / res), int((wy - oy) / res)
        if gx < 0 or gx >= w or gy < 0 or gy >= h:
            return False
        grid = np.asarray(msg.data, dtype=np.int8).reshape((h, w))
        cell_val = int(grid[gy, gx])
        if cell_val < 0 or cell_val > self.map_free_max_value:
            return False
        clr = self.gp_obstacle_clearance if clearance is None else float(clearance)
        if clr <= 0.0:
            return True
        margin = max(1, int(math.ceil(clr / res)))
        patch = grid[max(0, gy - margin):min(h, gy + margin + 1), max(0, gx - margin):min(w, gx + margin + 1)]
        return not np.any(patch >= 65)

    def _is_path_clear_on_map(self, x0, y0, x1, y1, end_clearance=None):
        final_clr = self.gp_obstacle_clearance if end_clearance is None else float(end_clearance)
        if not self._is_point_safe_on_map(x1, y1, clearance=final_clr):
            return False
        dist = math.hypot(x1 - x0, y1 - y0)
        steps = max(2, int(math.ceil(dist / 0.08)))
        mid_clr = min(final_clr, 0.18)
        for i in range(1, steps):
            t = i / steps
            px, py = x0 + t * (x1 - x0), y0 + t * (y1 - y0)
            clr = 0.0 if (t * dist) < 0.14 else mid_clr
            if not self._is_point_safe_on_map(px, py, clearance=clr):
                return False
        return True

    def _is_direction_clear_on_scan(self, target_yaw, required_dist, require_in_fov=False):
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
        return self._get_robust_min(msg.ranges[max(0, center_idx - half_win):min(len(msg.ranges), center_idx + half_win + 1)]) >= required_dist

    def _plan_astar_world_path(self, start_xy, goal_xy, inflate_cells=3):
        msg = self.latest_map_msg
        if msg is None or msg.info.resolution <= 0.0:
            return []
        w, h, res = msg.info.width, msg.info.height, msg.info.resolution
        ox, oy = msg.info.origin.position.x, msg.info.origin.position.y
        grid = np.asarray(msg.data, dtype=np.int8).reshape((h, w))
        free_mask = (grid >= 0) & (grid <= self.map_free_max_value)
        obs_mask = (grid >= 65)
        obs_inf = self._dilate_mask(obs_mask, inflate_cells)
        walkable = free_mask & (~obs_inf)
        pen_mask = self._dilate_mask(obs_mask, 6)
        penalty = np.where(pen_mask & (~obs_inf), 2.2, 0.0).astype(np.float32)

        sx, sy = int((start_xy[0] - ox) / res), int((start_xy[1] - oy) / res)
        gx, gy = int((goal_xy[0] - ox) / res), int((goal_xy[1] - oy) / res)
        if not (0 <= sx < w and 0 <= sy < h and 0 <= gx < w and 0 <= gy < h):
            return []

        walkable[max(0, sy - 1):min(h, sy + 2), max(0, sx - 1):min(w, sx + 2)] |= (
            free_mask[max(0, sy - 1):min(h, sy + 2), max(0, sx - 1):min(w, sx + 2)]
        )
        walkable[sy, sx] = True
        if not walkable[gy, gx]:
            return []

        neighbors = (
            (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
            (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142),
        )
        g_score = np.full((h, w), np.inf, dtype=np.float32)
        g_score[sy, sx] = 0.0
        came_from, closed = {}, np.zeros((h, w), dtype=bool)
        heap = [(math.hypot(gx - sx, gy - sy), 0.0, sx, sy)]
        expansions = 0
        while heap:
            _, cur_g, cx, cy = heapq.heappop(heap)
            if closed[cy, cx]:
                continue
            closed[cy, cx] = True
            if (cx, cy) == (gx, gy):
                pts = [(ox + (cx + 0.5) * res, oy + (cy + 0.5) * res)]
                while (cx, cy) in came_from:
                    cx, cy = came_from[(cx, cy)]
                    pts.append((ox + (cx + 0.5) * res, oy + (cy + 0.5) * res))
                pts.reverse()
                return pts
            expansions += 1
            if expansions > 40000:
                return []
            for dx, dy, cost in neighbors:
                nx, ny = cx + dx, cy + dy
                if 0 <= nx < w and 0 <= ny < h and not closed[ny, nx] and walkable[ny, nx]:
                    if dx != 0 and dy != 0 and not (walkable[cy, nx] and walkable[ny, cx]):
                        continue
                    tg = cur_g + cost + float(penalty[ny, nx])
                    if tg < g_score[ny, nx]:
                        g_score[ny, nx] = tg
                        came_from[(nx, ny)] = (cx, cy)
                        heapq.heappush(heap, (tg + math.hypot(gx - nx, gy - ny), tg, nx, ny))
        return []

    # ------------------------------------------------------------------
    # 2D RBF GP + 해석적 공간 Gradient + 3단계 후보 필터
    # ------------------------------------------------------------------
    def _build_backtrack_waypoints(self, hit_time):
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
        eff_speed = max(self.gas_probe_max_speed * 0.65, self.gas_probe_min_speed)
        return max(self.gas_probe_move_timeout_sec, (path_distance / eff_speed) + 15.0)

    def _gp_trend_batch(self, query_pts, x_mean, y_mean, slope, r_trend):
        """포화 반경 r_trend를 적용한 감쇠 선형 추세 m(x)를 계산한다."""
        u = query_pts - x_mean[None, :]
        denom = np.sqrt(1.0 + np.sum(u ** 2, axis=1) / (r_trend ** 2))
        return y_mean + (u @ slope) / denom

    def _gp_trend_gradient(self, pt, x_mean, slope, r_trend):
        """감쇠 선형 추세 m(x)의 해석적 기울기 ∇m(x)를 계산한다."""
        u = pt - x_mean
        r2 = r_trend ** 2
        s = math.sqrt(1.0 + float(np.dot(u, u)) / r2)
        return (slope / s) - (float(np.dot(slope, u)) * u) / (r2 * (s ** 3))

    def _fit_gaussian_process(self):
        """국소 평균 + 감쇠 선형 추세 기반 Universal Kriging RBF GP를 적합한다.
        - 청정 baseline 회귀로 인한 미탐색 방향 농도 급락(맴돌기)을 방지한다.
        - 측정 분산(std_co2) 상한을 두어 누출원 인근 난류 고농도 피크가 노이즈로 무시되지 않게 한다.
        """
        n = len(self.gas_probe_history)
        if n == 0:
            self.gp_model = None
            return None

        X = np.array([item['position'] for item in self.gas_probe_history], dtype=np.float64)
        y_abs = np.array([item['median_co2'] for item in self.gas_probe_history], dtype=np.float64)
        x_mean = np.mean(X, axis=0)
        y_mean = float(np.mean(y_abs))
        dX = X - x_mean
        r_trend = max(0.35, float(self.gp_trend_saturation_radius))

        # Ridge 정규화 선형 평면 추세 적합 (n=2 공선 상태에서도 안정적으로 상승 방향 외삽)
        slope = np.zeros(2, dtype=np.float64)
        if n >= 2:
            A = (dX.T @ dX) + 0.12 * np.eye(2)
            b = dX.T @ (y_abs - y_mean)
            slope = np.linalg.solve(A, b)
            slope_norm = float(np.linalg.norm(slope))
            if slope_norm > 2500.0:
                slope = slope * (2500.0 / slope_norm)

        trend_X = self._gp_trend_batch(X, x_mean, y_mean, slope, r_trend)
        residuals = y_abs - trend_X

        # 실제 측정 농도 편차에 맞춰 신호 표준편차 적응 조정
        y_span = float(np.max(y_abs) - np.min(y_abs)) if n >= 2 else 0.0
        sf_eff = (
            float(self.gp_signal_std)
            if n == 1
            else max(120.0, 1.2 * float(np.std(residuals)), 0.35 * y_span)
        )
        sf2 = sf_eff ** 2

        # 난류로 std_co2가 큰 누출원 최고 농도 샘플이 노이즈로 묻히지 않도록 분산 상한 적용
        max_sample_std = 0.40 * sf_eff
        noise_vars = np.array([
            max(
                self.gp_noise_std ** 2,
                min(float(item.get('std_co2', 0.0)), max_sample_std) ** 2 + (0.5 * self.gp_noise_std) ** 2,
            )
            for item in self.gas_probe_history
        ], dtype=np.float64)

        sq_dist = np.sum((X[:, None, :] - X[None, :, :]) ** 2, axis=-1)
        K_noisy = sf2 * np.exp(-sq_dist / (2.0 * (self.gp_length_scale ** 2))) + np.diag(noise_vars)
        try:
            L = np.linalg.cholesky(K_noisy + 1e-6 * np.eye(n))
            alpha = np.linalg.solve(L.T, np.linalg.solve(L, residuals))
        except np.linalg.LinAlgError:
            L = None
            alpha = np.linalg.pinv(K_noisy + 1e-4 * np.eye(n)) @ residuals

        self.gp_model = {
            'X': X, 'y': residuals, 'alpha': alpha, 'L': L, 'K_noisy': K_noisy,
            'sf': sf_eff, 'sf2': sf2, 'l2': self.gp_length_scale ** 2,
            'x_mean': x_mean, 'y_mean': y_mean, 'slope': slope, 'r_trend': r_trend,
            'baseline': float(self.gas_baseline),
        }
        return self.gp_model

    def _gp_predict_batch(self, query_pts):
        model = self.gp_model
        if model is None or len(query_pts) == 0:
            return np.zeros(len(query_pts)), np.full(len(query_pts), self.gp_signal_std)
        trend = self._gp_trend_batch(
            query_pts, model['x_mean'], model['y_mean'], model['slope'], model['r_trend']
        )
        sq_dist = np.sum((query_pts[:, None, :] - model['X'][None, :, :]) ** 2, axis=-1)
        K_star = model['sf2'] * np.exp(-sq_dist / (2.0 * model['l2']))
        mean_ppm = trend + (K_star @ model['alpha'])
        if model['L'] is not None:
            v = np.linalg.solve(model['L'], K_star.T)
            var = model['sf2'] - np.sum(v ** 2, axis=0)
        else:
            var = model['sf2'] - np.sum((K_star @ np.linalg.pinv(model['K_noisy'])) * K_star, axis=1)
        return mean_ppm, np.sqrt(np.maximum(var, 1e-6))

    def _gp_gradient_at(self, pt):
        model = self.gp_model
        if model is None:
            return np.zeros(2, dtype=np.float64)
        p = np.asarray(pt, dtype=np.float64)
        diff = p[None, :] - model['X']
        k_vec = model['sf2'] * np.exp(-np.sum(diff ** 2, axis=1) / (2.0 * model['l2']))
        weights = -(model['alpha'] * k_vec) / model['l2']
        trend_g = self._gp_trend_gradient(p, model['x_mean'], model['slope'], model['r_trend'])
        return trend_g + np.sum(weights[:, None] * diff, axis=0)

    def _scan_object_distances_at_angles(self, world_yaws):
        """최신 /scan 기준 각 world_yaw 방향(±12도)의 최근접 물체 거리 배열(m)을 반환한다."""
        msg = self.latest_scan_msg
        out = np.full(len(world_yaws), np.inf, dtype=np.float64)
        if msg is None or not msg.ranges or msg.angle_increment <= 0.0:
            return out

        ranges = np.asarray(msg.ranges, dtype=np.float64)
        n = len(ranges)
        valid = np.isfinite(ranges) & (ranges > self.scan_min_valid_range) & (ranges < msg.range_max)
        if not np.any(valid):
            return out

        beam_angles = msg.angle_min + np.arange(n, dtype=np.float64) * msg.angle_increment
        half_win = math.radians(12.0)
        for idx, wyaw in enumerate(world_yaws):
            rel = self._normalize_angle(float(wyaw) - self.robot_yaw)
            if msg.angle_min >= 0.0 and rel < 0.0:
                rel += 2.0 * math.pi
            diff = np.abs(np.arctan2(np.sin(beam_angles - rel), np.cos(beam_angles - rel)))
            sector = ranges[valid & (diff <= half_win)]
            if len(sector) > 0:
                sector_sorted = np.sort(sector)
                out[idx] = float(sector_sorted[min(2, len(sector_sorted) - 1)])
        return out

    def _compute_source_facing_yaw(self):
        """차체 내부 오차(0.22m) 배제 + 라이다/지도 물리적 물체(누출원) 결합으로 카메라 정면 각도를 산출한다."""
        if self.gp_model is not None and len(self.gas_probe_history) >= 2:
            r = self.gas_align_grid_radius
            min_d = max(0.15, self.gas_align_min_peak_dist)
            xs = np.linspace(self.robot_x - r, self.robot_x + r, 31)
            ys = np.linspace(self.robot_y - r, self.robot_y + r, 31)
            gx, gy = np.meshgrid(xs, ys)
            pts = np.stack([gx.ravel(), gy.ravel()], axis=-1)

            dxs = pts[:, 0] - self.robot_x
            dys = pts[:, 1] - self.robot_y
            dists = np.hypot(dxs, dys)

            # 1) 로봇 차체 반경(기본 0.22m) 이내의 보간 피크는 180도 반전 오작동을 유발하므로 제외
            outer_mask = dists >= min_d
            if np.any(outer_mask):
                cand_pts = pts[outer_mask]
                cand_dists = dists[outer_mask]
                cand_yaws = np.arctan2(cand_pts[:, 1] - self.robot_y, cand_pts[:, 0] - self.robot_x)
                mean_ppm, _ = self._gp_predict_batch(cand_pts)

                scores = mean_ppm.copy()
                obj_dists = np.full(len(cand_pts), np.inf, dtype=np.float64)

                # 2) 누출원(병/밸브/덕트)은 물리적 장애물이므로 라이다 반사 거리와 일치하는 방향에 가중치 부여
                if self.gas_align_use_lidar_object:
                    obj_dists = self._scan_object_distances_at_angles(cand_yaws)
                    # 라이다가 감지한 물체 표면 인근(±0.25m) 격자점에 농도 보너스 부여
                    near_object = np.isfinite(obj_dists) & (obj_dists <= r) & (np.abs(cand_dists - obj_dists) <= 0.25)
                    sf_bonus = float(self.gp_model.get('sf', self.gp_signal_std))
                    scores[near_object] += 0.35 * sf_bonus

                best_idx = int(np.argmax(scores))
                peak_xy = (float(cand_pts[best_idx, 0]), float(cand_pts[best_idx, 1]))
                target_yaw = float(cand_yaws[best_idx])
                self.gp_predicted_peak = peak_xy

                # 3) 빈 공간(뒤쪽)으로 120도 이상 급반전하려 할 때, 정면(±45도)에 실제 물체가 있으면 정면 유지
                yaw_err = abs(self._normalize_angle(target_yaw - self.robot_yaw))
                if self.gas_align_use_lidar_object and yaw_err > math.radians(120.0):
                    front_obj = self._scan_object_distances_at_angles([self.robot_yaw])[0]
                    target_obj = obj_dists[best_idx]
                    if front_obj <= 1.25 and (not math.isfinite(target_obj) or target_obj > 1.40):
                        return self.robot_yaw, f'정면 물체({front_obj:.2f}m) 유지 (후방 빈공간 반전 방지)'

                basis_tag = (
                    f'GP+라이다 물체({peak_xy[0]:.2f}, {peak_xy[1]:.2f})'
                    if (self.gas_align_use_lidar_object and np.isfinite(obj_dists[best_idx]) and obj_dists[best_idx] <= r)
                    else f'GP 조밀 피크({peak_xy[0]:.2f}, {peak_xy[1]:.2f})'
                )
                return target_yaw, basis_tag

            grad = self._gp_gradient_at((self.robot_x, self.robot_y))
            if float(np.linalg.norm(grad)) > 1e-4:
                return math.atan2(float(grad[1]), float(grad[0])), 'GP 공간 기울기'

            lowest = min(self.gas_probe_history, key=lambda item: item['median_co2'])
            dx_l, dy_l = self.robot_x - lowest['position'][0], self.robot_y - lowest['position'][1]
            if math.hypot(dx_l, dy_l) > min_d:
                return math.atan2(dy_l, dx_l), '농도 상승 벡터'

        return self.robot_yaw, '현재 자세 유지'

    def _is_probe_target_blocked(self, x, y):
        return any(math.hypot(x - bx, y - by) < 0.22 for bx, by in self.gas_probe_blocked_targets)

    def _filter_gp_candidates(self, anchors, radii, min_sep, map_clearance, scan_margin, use_map=True):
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
                    if cand_dist < min_sep or any(math.hypot(cx - sx, cy - sy) < min_sep for sx, sy in sampled_pts):
                        stats['sep'] += 1
                        continue
                    if self._is_probe_target_blocked(cx, cy):
                        stats['blocked'] += 1
                        continue
                    if use_map and not self._is_path_clear_on_map(self.robot_x, self.robot_y, cx, cy, end_clearance=map_clearance):
                        stats['map_fail'] += 1
                        continue
                    cand_heading = math.atan2(cy - self.robot_y, cx - self.robot_x)
                    if not self._is_direction_clear_on_scan(cand_heading, cand_dist + scan_margin, require_in_fov=(not use_map)):
                        stats['scan_fail'] += 1
                        continue
                    safe_candidates.append((cx, cy))
        return safe_candidates, stats

    def _select_next_gp_target(self):
        if self._fit_gaussian_process() is None:
            return None
        n_samples = len(self.gas_probe_history)
        curr_pos = np.array([self.robot_x, self.robot_y], dtype=np.float64)
        best_pos = (
            np.array(self.gas_probe_best_position, dtype=np.float64)
            if self.gas_probe_best_position is not None
            else curr_pos.copy()
        )

        # 실측 최고 농도 지점(best_pos)을 주 앵커로 삼아 저농도 측정 지점 주변에서 맴도는 현상 차단
        anchors = [best_pos]
        curr_to_best = float(np.linalg.norm(curr_pos - best_pos))
        if 0.10 < curr_to_best <= 0.45:
            anchors.append(curr_pos)

        stage = '기본'
        safe_candidates, stats1 = self._filter_gp_candidates(
            anchors, self.gp_step_radii, self.gp_min_sample_separation,
            self.gp_obstacle_clearance, self.gas_probe_move_clearance, use_map=True
        )
        if not safe_candidates:
            stage = '완화(2차)'
            relaxed_anchors = [best_pos, curr_pos] if curr_to_best > 0.10 else [curr_pos]
            safe_candidates, stats2 = self._filter_gp_candidates(
                relaxed_anchors, [0.22, 0.35, 0.50], min(self.gp_min_sample_separation, 0.12),
                min(self.gp_obstacle_clearance, 0.18), min(self.gas_probe_move_clearance, 0.18), use_map=True
            )
            if not safe_candidates:
                stage = '라이다단독(3차)'
                safe_candidates, _ = self._filter_gp_candidates(
                    [curr_pos], [0.22, 0.35], min(self.gp_min_sample_separation, 0.12),
                    0.0, self.gas_probe_move_clearance, use_map=False
                )
                if not safe_candidates:
                    self.gp_last_candidates = []
                    return None

        cand_arr = np.asarray(safe_candidates, dtype=np.float64)
        mean_ppm, std_ppm = self._gp_predict_batch(cand_arr)
        max_moves = max(1, self.gas_total_measurements - 1)
        progress = min(1.0, max(0.0, (n_samples - 2) / max(1, max_moves - 2)))
        beta = self.gp_beta_initial * (1.0 - progress) + self.gp_beta_final * progress

        # 최고 농도 지점(best_pos) 기준의 실제 상승 기울기 정렬
        grad_best = self._gp_gradient_at(best_pos)
        grad_norm = float(np.linalg.norm(grad_best))
        grad_unit = (grad_best / grad_norm) if grad_norm > 1e-6 else np.zeros(2)
        step_vecs = cand_arr - best_pos[None, :]
        step_dists = np.linalg.norm(step_vecs, axis=1)
        step_units = step_vecs / np.maximum(step_dists[:, None], 1e-6)
        grad_align = step_units @ grad_unit

        # 기존 측정점들이 일직선에 가까울 때(SVD 2번째 특이값 < 0.12m)만 2D 기울기 확보용 직교 가중 부여
        ortho_bonus = np.zeros(len(cand_arr), dtype=np.float64)
        X_hist = self.gp_model['X']
        if len(X_hist) >= 2:
            X_centered = X_hist - np.mean(X_hist, axis=0)
            _, svals, vh = np.linalg.svd(X_centered, full_matrices=False)
            if len(svals) < 2 or float(svals[1]) < 0.12:
                axis_unit = vh[0]
                sf_eff = float(self.gp_model.get('sf', self.gp_signal_std))
                ortho_bonus = 0.45 * sf_eff * (1.0 - np.abs(step_units @ axis_unit))

        # best_pos 기준 과도한 이탈(0.65m 초과)을 억제하는 소프트 신뢰 영역 페널티
        trust_penalty = 80.0 * np.maximum(0.0, step_dists - 0.65)
        scores = mean_ppm + (beta * std_ppm) + (self.gp_gradient_weight * grad_align) + ortho_bonus - trust_penalty
        best_idx = int(np.argmax(scores))
        peak_idx = int(np.argmax(mean_ppm))
        self.gp_predicted_peak = (float(cand_arr[peak_idx, 0]), float(cand_arr[peak_idx, 1]))
        self.gp_last_candidates = [(float(cand_arr[i, 0]), float(cand_arr[i, 1]), float(scores[i])) for i in range(len(cand_arr))]
        chosen = (float(cand_arr[best_idx, 0]), float(cand_arr[best_idx, 1]))
        self.get_logger().warning(
            f'[GP #{n_samples + 1} | {stage}({len(safe_candidates)}개)] beta={beta:.2f}, '
            f'목표=({chosen[0]:.2f}, {chosen[1]:.2f}), 예측={mean_ppm[best_idx]:.0f}±{std_ppm[best_idx]:.0f} ppm, '
            f'slope=({self.gp_model["slope"][0]:+.0f},{self.gp_model["slope"][1]:+.0f})'
        )
        return chosen

    # ------------------------------------------------------------------
    # FSM 상태 전이 & 이동/장애물 복구 로직
    # ------------------------------------------------------------------
    def _reset_probe_recovery_for_new_step(self):
        self.gas_probe_obstacle_hits = 0
        self.gas_probe_escape_steps = 0
        self.gas_probe_escape_attempts = 0
        self.gas_probe_replan_count = 0

    def _start_backtrack_move(self):
        if not self.gas_backtrack_waypoints:
            self._start_fallback_forward_move()
            return
        total_dist, px, py = 0.0, self.robot_x, self.robot_y
        for wx, wy in self.gas_backtrack_waypoints:
            total_dist += math.hypot(wx - px, wy - py)
            px, py = wx, wy
        self._reset_probe_recovery_for_new_step()
        self.gas_probe_move_count += 1
        self.target_point = self.gas_backtrack_waypoints[0]
        self.gas_state = 'PROBE_BACKTRACK'
        self.gas_probe_deadline = time.monotonic() + self._compute_move_timeout(total_dist)
        fx, fy = self.gas_backtrack_waypoints[-1]
        self.get_logger().info(f'>>> [2/{self.gas_total_measurements} 역순 복귀 시작] 목표=({fx:.2f}, {fy:.2f})')

    def _start_fallback_forward_move(self):
        offsets_deg = [0, 30, -30, 60, -60, 90, -90, 120, -120, 150, -150, 180]
        steps = [s for s in (self.gp_fallback_step, 0.35, 0.20) if s > 0.0]
        for use_map in (True, False):
            for step in steps:
                for deg in offsets_deg:
                    heading = self._normalize_angle(self.robot_yaw + math.radians(deg))
                    tx = self.robot_x + step * math.cos(heading)
                    ty = self.robot_y + step * math.sin(heading)
                    if self._is_probe_target_blocked(tx, ty):
                        continue
                    if use_map and not self._is_path_clear_on_map(self.robot_x, self.robot_y, tx, ty, end_clearance=min(self.gp_obstacle_clearance, 0.20)):
                        continue
                    if self._is_direction_clear_on_scan(heading, step + self.gas_probe_move_clearance, require_in_fov=(not use_map)):
                        self._start_move_to_target((tx, ty), label=f'안전방향({deg:+d}도)')
                        return
        self._finish_adaptive_search()

    def _start_move_to_target(self, target_xy, label='GP 목표', reset_replan=True):
        self.target_point = (float(target_xy[0]), float(target_xy[1]))
        self.gas_probe_move_count += 1
        self.gas_probe_obstacle_hits = 0
        self.gas_probe_escape_steps = 0
        self.gas_probe_escape_attempts = 0
        if reset_replan:
            self.gas_probe_replan_count = 0
        dx, dy = self.target_point[0] - self.robot_x, self.target_point[1] - self.robot_y
        dist = math.hypot(dx, dy)
        heading = math.atan2(dy, dx) if dist > 1e-4 else self.robot_yaw
        self.gas_probe_target_yaw = heading
        self.gas_probe_deadline = time.monotonic() + self._compute_move_timeout(dist)
        yaw_error = self._normalize_angle(heading - self.robot_yaw)
        self.gas_state = 'PROBE_TURNING' if abs(yaw_error) > self.gas_probe_turn_tolerance else 'PROBE_MOVING'
        self.get_logger().info(f'>>> [{self.gas_probe_move_count + 1}/{self.gas_total_measurements} {label}] ({self.target_point[0]:.2f}, {self.target_point[1]:.2f})')

    def _process_probe_sample(self):
        values = [v for v, _ in self.gas_probe_readings]
        stamps = [t for _, t in self.gas_probe_readings]
        median_co2 = float(np.median(values))
        std_co2 = float(np.std(values))
        rate = (values[-1] - values[0]) / max(stamps[-1] - stamps[0], 1e-3)
        pos = (self.robot_x, self.robot_y)

        self.gas_probe_history.append({
            'position': pos, 'time': stamps[-1], 'median_co2': median_co2,
            'std_co2': std_co2, 'rate_co2_per_sec': rate,
        })
        self._fit_gaussian_process()
        if self.gas_probe_best_position is None or median_co2 > self.gas_probe_best_co2:
            self.gas_probe_best_co2 = median_co2
            self.gas_probe_best_position = pos

        count = len(self.gas_probe_history)
        self.get_logger().warning(
            f'[{count}/{self.gas_total_measurements} 측정 완료] median={median_co2:.0f} ppm (std={std_co2:.1f}) @ ({pos[0]:.2f}, {pos[1]:.2f})'
        )
        if count >= self.gas_total_measurements:
            self._finish_adaptive_search()
            return
        if count == 1:
            if self.gas_backtrack_waypoints:
                self._start_backtrack_move()
            else:
                self._start_fallback_forward_move()
            return
        nxt = self._select_next_gp_target()
        if nxt is not None:
            self._start_move_to_target(nxt, label='GP+Gradient')
        else:
            self._finish_adaptive_search()

    def _build_approach_waypoints(self, best_pos):
        if self._is_path_clear_on_map(self.robot_x, self.robot_y, best_pos[0], best_pos[1]):
            return [best_pos]
        raw_path = self._plan_astar_world_path((self.robot_x, self.robot_y), best_pos, inflate_cells=3)
        if not raw_path:
            return [best_pos]
        self._publish_plan_msg(raw_path)
        wps, lx, ly = [], self.robot_x, self.robot_y
        for wx, wy in raw_path:
            if math.hypot(wx - lx, wy - ly) >= 0.25:
                wps.append((wx, wy))
                lx, ly = wx, wy
        if not wps:
            wps.append(best_pos)
        elif math.hypot(wps[-1][0] - best_pos[0], wps[-1][1] - best_pos[1]) < 0.15:
            wps[-1] = best_pos
        else:
            wps.append(best_pos)
        return wps

    def _finish_adaptive_search(self):
        self.gas_backtrack_waypoints.clear()
        if self.gas_probe_best_position is None:
            self._stop_adaptive_search('no valid probe position')
            return
        best_pos = self.gas_probe_best_position
        dist = math.hypot(best_pos[0] - self.robot_x, best_pos[1] - self.robot_y)
        if dist <= self.gas_probe_arrival_tolerance:
            self._start_source_alignment(reached_best=True)
            return
        self._reset_probe_recovery_for_new_step()
        self.probe_approach_waypoints = self._build_approach_waypoints(best_pos)
        self.target_point = self.probe_approach_waypoints[0]
        total_dist, px, py = 0.0, self.robot_x, self.robot_y
        for wx, wy in self.probe_approach_waypoints:
            total_dist += math.hypot(wx - px, wy - py)
            px, py = wx, wy
        self.gas_state = 'PROBE_APPROACH'
        self.gas_probe_deadline = time.monotonic() + self._compute_move_timeout(total_dist)

    def _start_source_alignment(self, reached_best=True):
        self.gas_backtrack_waypoints.clear()
        self.probe_approach_waypoints.clear()
        self.target_point = None
        self.gas_probe_obstacle_hits = 0
        self.cmd_pub.publish(Twist())
        if not self.gas_align_source_enabled:
            self._finish_probe_approach(reached=reached_best, align_note='정렬 비활성화')
            return
        target_yaw, basis = self._compute_source_facing_yaw()
        yaw_error = self._normalize_angle(target_yaw - self.robot_yaw)
        if abs(yaw_error) <= self.gas_probe_turn_tolerance:
            self._finish_probe_approach(reached=reached_best, align_note=f'이미 정렬됨({basis})')
            return
        self.gas_probe_target_yaw = target_yaw
        self.gas_probe_deadline = time.monotonic() + 10.0
        self.gas_state = 'PROBE_ALIGN_SOURCE'
        self.get_logger().warning(f'>>> [카메라 정면 정렬] 기준={basis}, 각도={math.degrees(yaw_error):+.1f}도 <<<')

    def _handle_probe_obstacle(self, reason, front_dist, left_dist, right_dist, is_rotation=False):
        self.cmd_pub.publish(Twist())
        self.gas_probe_obstacle_hits = 0
        self.get_logger().warning(f'[역추적 장애물] {reason} (F={front_dist:.2f}, L={left_dist:.2f}, R={right_dist:.2f})')
        if self.gas_probe_escape_attempts < 1:
            rear_yaw = self._normalize_angle(self.robot_yaw + math.pi)
            rx, ry = self.robot_x + 0.16 * math.cos(rear_yaw), self.robot_y + 0.16 * math.sin(rear_yaw)
            if self._is_point_safe_on_map(rx, ry, clearance=0.15) and self._is_direction_clear_on_scan(rear_yaw, 0.28):
                self.gas_probe_escape_attempts += 1
                self.gas_probe_escape_steps = 8
                self.gas_probe_deadline += 3.0
                return
        if self.gas_state == 'PROBE_BACKTRACK':
            self.gas_backtrack_waypoints.clear()
            if not is_rotation and self.target_point is not None:
                self.gas_probe_blocked_targets.append(self.target_point)
            self.gas_probe_move_count = max(0, self.gas_probe_move_count - 1)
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
                alt = self._select_next_gp_target()
                if alt is not None:
                    self._start_move_to_target(alt, label=f'GP 우회 #{self.gas_probe_replan_count}', reset_replan=False)
                    return
            self._finish_adaptive_search()
            return
        if self.gas_state == 'PROBE_APPROACH':
            self._start_source_alignment(reached_best=False)
            return
        self._stop_adaptive_search(reason)

    def _stop_adaptive_search(self, reason):
        self.gas_state = 'GAS_STOPPED'
        self.finish_success = False
        self.finish_reason = reason
        self.target_point = None
        self.gas_backtrack_waypoints.clear()
        self.probe_approach_waypoints.clear()
        self.cmd_pub.publish(Twist())
        self.get_logger().error(f'Adaptive search stopped: {reason}')

    def _finish_probe_approach(self, reached, align_note=''):
        self.gas_state = 'GAS_STOPPED'
        self.finish_success = bool(reached)
        self.finish_reason = align_note or ('aligned' if reached else 'approach_timeout')
        self.target_point = None
        self.gas_backtrack_waypoints.clear()
        self.probe_approach_waypoints.clear()
        self.cmd_pub.publish(Twist())
        suffix = f' ({align_note})' if align_note else ''
        self.get_logger().error(
            f'Reached the best-measured gas source position and aligned; staying stopped{suffix}'
        )

    def _update_probe_motion(self):
        if not self.tracking_active:
            return
        now = time.monotonic()
        if self.gas_state == 'PROBE_BACKTRACK':
            if not self.gas_backtrack_waypoints or self.target_point is None:
                self._stop_adaptive_search('backtrack waypoint list empty')
                return
            dist = math.hypot(self.target_point[0] - self.robot_x, self.target_point[1] - self.robot_y)
            is_final = (len(self.gas_backtrack_waypoints) == 1)
            tol = self.gas_probe_arrival_tolerance if is_final else self.gas_backtrack_waypoint_tolerance
            if dist <= tol:
                if not is_final:
                    self.gas_backtrack_waypoints.pop(0)
                    self.target_point = self.gas_backtrack_waypoints[0]
                else:
                    self.gas_backtrack_waypoints.clear()
                    self.gas_state = 'PROBE_SETTLING'
                    self.gas_probe_settle_started = now
                    self.gas_probe_readings.clear()
                    self.cmd_pub.publish(Twist())
            elif now >= self.gas_probe_deadline:
                self._stop_adaptive_search('timed out backtracking')
        elif self.gas_state == 'PROBE_MOVING':
            if self.target_point is None:
                return
            if math.hypot(self.target_point[0] - self.robot_x, self.target_point[1] - self.robot_y) <= self.gas_probe_arrival_tolerance:
                self.gas_state = 'PROBE_SETTLING'
                self.gas_probe_settle_started = now
                self.gas_probe_readings.clear()
                self.cmd_pub.publish(Twist())
            elif now >= self.gas_probe_deadline:
                self._stop_adaptive_search('timed out moving to GP target')
        elif self.gas_state == 'PROBE_TURNING':
            if abs(self._normalize_angle(self.gas_probe_target_yaw - self.robot_yaw)) <= self.gas_probe_turn_tolerance:
                self.cmd_pub.publish(Twist())
                self.gas_state = 'PROBE_MOVING'
            elif now >= self.gas_probe_deadline:
                self._stop_adaptive_search('timed out turning to GP target')
        elif self.gas_state == 'PROBE_APPROACH':
            if self.target_point is None:
                return
            is_final = (len(self.probe_approach_waypoints) <= 1)
            tol = self.gas_probe_arrival_tolerance if is_final else 0.15
            if math.hypot(self.target_point[0] - self.robot_x, self.target_point[1] - self.robot_y) <= tol:
                if not is_final:
                    self.probe_approach_waypoints.pop(0)
                    self.target_point = self.probe_approach_waypoints[0]
                else:
                    self.probe_approach_waypoints.clear()
                    self._start_source_alignment(reached_best=True)
            elif now >= self.gas_probe_deadline:
                self._start_source_alignment(reached_best=False)
        elif self.gas_state == 'PROBE_ALIGN_SOURCE':
            if abs(self._normalize_angle(self.gas_probe_target_yaw - self.robot_yaw)) <= self.gas_probe_turn_tolerance:
                self._finish_probe_approach(reached=True, align_note='카메라 정면 정렬 완료')
            elif now >= self.gas_probe_deadline:
                self._finish_probe_approach(reached=True, align_note='정렬 시간 초과로 현 각도 정지')

    # ------------------------------------------------------------------
    # ROS 2 콜백 및 RViz 마커
    # ------------------------------------------------------------------
    def threshold_cb(self, msg):
        if len(msg.data) >= 3:
            with self.state_lock:
                self.gas_baseline = float(msg.data[0])
                self.gas_co2_stop_threshold = int(round(msg.data[1]))
                self.gas_co2_release_threshold = int(round(msg.data[2]))

    def gas_co2_cb(self, msg):
        co2_value = int(msg.data)
        with self.state_lock:
            self.latest_co2 = float(co2_value)
            if not self.tracking_active:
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

    def map_cb(self, msg):
        with self.state_lock:
            self.latest_map_msg = msg

    def odom_cb(self, msg):
        ox, oy = msg.pose.pose.position.x, msg.pose.pose.position.y
        oyaw = self._quat_to_yaw(msg.pose.pose.orientation)
        mx, my, myaw = self._transform_odom_to_map(ox, oy, oyaw, msg.header.frame_id, msg.child_frame_id)
        with self.state_lock:
            self.robot_x, self.robot_y, self.robot_yaw = mx, my, myaw
            # IDLE 상태에서도 최근 30초 궤적 버퍼를 상시 유지해 Goal 수신 시 즉시 4초 역순 복귀 가능
            if not self.tracking_active:
                now = time.monotonic()
                if (not self.odom_history
                        or (now - self.odom_history[-1][0]) >= 0.1
                        or math.hypot(mx - self.odom_history[-1][1], my - self.odom_history[-1][2]) >= 0.05):
                    self.odom_history.append((now, mx, my))
                cutoff = now - self.gas_odom_history_sec
                while len(self.odom_history) > 1 and self.odom_history[0][0] < cutoff:
                    self.odom_history.popleft()
            else:
                self._update_probe_motion()

    def scan_cb(self, msg):
        with self.state_lock:
            self.latest_scan_msg = msg
            if not self.tracking_active or not msg.ranges:
                return
            if self.gas_state in ('IDLE', 'PROBE_SETTLING', 'PROBE_SAMPLING', 'GAS_STOPPED'):
                self.cmd_pub.publish(Twist())
                return

            front_dist = self._get_sector_dist(msg, 0.0, 20.0)
            left_dist = self._get_sector_dist(msg, 55.0, 30.0)
            right_dist = self._get_sector_dist(msg, -55.0, 30.0)

            if self.gas_state == 'PROBE_ALIGN_SOURCE':
                if min(front_dist, left_dist, right_dist) < self.gas_probe_rotate_clearance:
                    self.gas_probe_obstacle_hits += 1
                    self.cmd_pub.publish(Twist())
                    if self.gas_probe_obstacle_hits >= 3:
                        self._finish_probe_approach(reached=True, align_note='인근 장애물로 현 각도 정지')
                    return
                self.gas_probe_obstacle_hits = 0
                yaw_error = self._normalize_angle(self.gas_probe_target_yaw - self.robot_yaw)
                tw = Twist()
                raw_z = max(-0.35, min(0.35, 1.2 * yaw_error))
                tw.angular.z = raw_z if abs(raw_z) >= 0.12 else (0.12 if yaw_error >= 0.0 else -0.12)
                self.cmd_pub.publish(tw)
                return

            if self.gas_probe_escape_steps > 0:
                self.gas_probe_escape_steps -= 1
                tw = Twist()
                tw.linear.x = -0.10
                self.cmd_pub.publish(tw)
                return

            if self.gas_state == 'PROBE_TURNING':
                if min(front_dist, left_dist, right_dist) < self.gas_probe_rotate_clearance:
                    self.gas_probe_obstacle_hits += 1
                    self.cmd_pub.publish(Twist())
                    if self.gas_probe_obstacle_hits >= 3:
                        self._handle_probe_obstacle('obstacle too close to rotate', front_dist, left_dist, right_dist, True)
                    return
                self.gas_probe_obstacle_hits = 0
                tw = Twist()
                tw.angular.z = max(-0.4, min(0.4, 1.2 * self._normalize_angle(self.gas_probe_target_yaw - self.robot_yaw)))
                self.cmd_pub.publish(tw)
                return

            if self.gas_state in ('PROBE_BACKTRACK', 'PROBE_MOVING', 'PROBE_APPROACH'):
                if self.target_point is None:
                    self.cmd_pub.publish(Twist())
                    return
                dx, dy = self.target_point[0] - self.robot_x, self.target_point[1] - self.robot_y
                dist = math.hypot(dx, dy)
                yaw_error = self._normalize_angle(math.atan2(dy, dx) - self.robot_yaw)
                if self.gas_state == 'PROBE_BACKTRACK':
                    is_final = (len(self.gas_backtrack_waypoints) <= 1)
                elif self.gas_state == 'PROBE_APPROACH':
                    is_final = (len(self.probe_approach_waypoints) <= 1)
                else:
                    is_final = True
                turn_thresh = self.gas_probe_turn_tolerance if is_final else 0.35
                tw = Twist()
                if abs(yaw_error) > turn_thresh:
                    if min(front_dist, left_dist, right_dist) < self.gas_probe_rotate_clearance:
                        self.gas_probe_obstacle_hits += 1
                        self.cmd_pub.publish(Twist())
                        if self.gas_probe_obstacle_hits >= 3:
                            self._handle_probe_obstacle('obstacle too close to align', front_dist, left_dist, right_dist, True)
                        return
                    self.gas_probe_obstacle_hits = 0
                    tw.angular.z = max(-0.4, min(0.4, 1.1 * yaw_error))
                else:
                    if front_dist < self.gas_probe_move_clearance:
                        self.gas_probe_obstacle_hits += 1
                        self.cmd_pub.publish(Twist())
                        if self.gas_probe_obstacle_hits >= 3:
                            self._handle_probe_obstacle('obstacle too close moving', front_dist, left_dist, right_dist, False)
                        return
                    self.gas_probe_obstacle_hits = 0
                    if is_final:
                        tw.linear.x = min(self.gas_probe_max_speed, max(self.gas_probe_min_speed, 0.6 * dist))
                    else:
                        tw.linear.x = min(self.gas_probe_max_speed, max(0.06, self.gas_probe_max_speed * math.cos(yaw_error)))
                    tw.angular.z = max(-0.25, min(0.25, 0.9 * yaw_error))
                self.cmd_pub.publish(tw)

    def _publish_plan_msg(self, world_path):
        path_msg = Path()
        path_msg.header.frame_id = self.map_frame
        path_msg.header.stamp = self.get_clock().now().to_msg()
        for wx, wy in world_path:
            ps = PoseStamped()
            ps.header = path_msg.header
            ps.pose.position.x, ps.pose.position.y = float(wx), float(wy)
            ps.pose.orientation.w = 1.0
            path_msg.poses.append(ps)
        self.plan_pub.publish(path_msg)

    def clear_all_markers(self):
        ma = MarkerArray()
        m = Marker()
        m.header.frame_id = self.map_frame
        m.action = Marker.DELETEALL
        ma.markers.append(m)
        self.marker_pub.publish(ma)

    def publish_markers(self):
        with self.state_lock:
            if not self.tracking_active and self.gas_state != 'GAS_STOPPED':
                if self.gp_viz_active:
                    self.clear_all_markers()
                    self.gp_viz_active = False
                return
            self.gp_viz_active = True
            now = self.get_clock().now().to_msg()
            ma = MarkerArray()

            # 측정점(파란 큐브) & 예측 피크(보라 구) & 다음 목표(초록 구)
            sm = Marker()
            sm.header.frame_id, sm.header.stamp, sm.ns, sm.id = self.map_frame, now, 'gp_sample_points', 9997
            if self.gas_probe_history:
                sm.type, sm.action = Marker.CUBE_LIST, Marker.ADD
                sm.pose.orientation.w = 1.0
                sm.scale.x = sm.scale.y = sm.scale.z = 0.14
                sm.color.r, sm.color.g, sm.color.b, sm.color.a = 0.10, 0.45, 1.0, 0.95
                for item in self.gas_probe_history:
                    sm.points.append(Point(x=float(item['position'][0]), y=float(item['position'][1]), z=0.11))
            else:
                sm.action = Marker.DELETE
            ma.markers.append(sm)

            tm = Marker()
            tm.header.frame_id, tm.header.stamp, tm.ns, tm.id = self.map_frame, now, 'current_target', 9999
            if self.target_point is not None:
                tm.type, tm.action = Marker.SPHERE, Marker.ADD
                tm.pose.position.x, tm.pose.position.y, tm.pose.position.z = float(self.target_point[0]), float(self.target_point[1]), 0.16
                tm.pose.orientation.w = 1.0
                tm.scale.x = tm.scale.y = tm.scale.z = 0.28
                tm.color.r, tm.color.g, tm.color.b, tm.color.a = 0.05, 0.95, 0.20, 0.98
            else:
                tm.action = Marker.DELETE
            ma.markers.append(tm)

            pm = Marker()
            pm.header.frame_id, pm.header.stamp, pm.ns, pm.id = self.map_frame, now, 'gp_predicted_peak', 9995
            if self.gp_predicted_peak is not None:
                pm.type, pm.action = Marker.SPHERE, Marker.ADD
                pm.pose.position.x, pm.pose.position.y, pm.pose.position.z = float(self.gp_predicted_peak[0]), float(self.gp_predicted_peak[1]), 0.22
                pm.pose.orientation.w = 1.0
                pm.scale.x = pm.scale.y = pm.scale.z = 0.20
                pm.color.r, pm.color.g, pm.color.b, pm.color.a = 0.75, 0.15, 1.0, 0.95
            else:
                pm.action = Marker.DELETE
            ma.markers.append(pm)

            self.marker_pub.publish(ma)


def main(args=None):
    rclpy.init(args=args)
    node = GasTrackerActionServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

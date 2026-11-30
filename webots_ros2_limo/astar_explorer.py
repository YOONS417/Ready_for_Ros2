from collections import deque
import heapq
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.duration import Duration

from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from geometry_msgs.msg import Twist, PoseStamped, Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray
import tf2_ros


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def dilate_mask(mask: np.ndarray, steps: int) -> np.ndarray:
    """외부 라이브러리 없이 NumPy만으로 8방향 장애물 팽창(Inflation) 수행."""
    out = mask.copy()
    for _ in range(steps):
        p = np.pad(out, 1, mode='constant', constant_values=False)
        out = (
            p[1:-1, 1:-1] | p[:-2, 1:-1] | p[2:, 1:-1] |
            p[1:-1, :-2] | p[1:-1, 2:] |
            p[:-2, :-2] | p[:-2, 2:] | p[2:, :-2] | p[2:, 2:]
        )
    return out


class AStarGprExplorer(Node):
    """경량 A* + Pure Pursuit 주행 엔진과 Cost-aware GPR 사각지대 순찰 통합 노드."""

    def __init__(self):
        super().__init__('astar_explorer')

        scan_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.map_sub = self.create_subscription(OccupancyGrid, '/map', self.map_cb, 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_cb, scan_qos)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_cb, 10)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.plan_pub = self.create_publisher(Path, '/plan', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/gpr_markers', 10)

        # map -> base_link TF 리스너 (SLAM 보정 좌표 동기화)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # 로봇 위치 및 자세
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_yaw = 0.0
        self.pose_ready = False

        # 탐색 상태 머신
        self.phase = 'EXPLORE_FRONTIER'  # EXPLORE_FRONTIER -> PATROL_GPR
        self.no_frontier_count = 0       # 연속 3회 이상 프론티어 없을 때만 Phase 2 전환
        self.patrol_cycle = 1
        self.target_point = None
        self.current_path = []
        self.blacklist = []

        # GPR 파라미터 (RBF 커널)
        self.gpr_points = []           # 방문(관측)된 (x, y) 좌표 누적
        self.gpr_length_scale = 1.2    # 센서 유효 영향 반경 (m)
        self.gpr_sigma_f = 1.0         # 사전 신호 표준편차
        self.gpr_sigma_n = 0.15        # 관측 노이즈 표준편차
        self.gpr_var_threshold = 0.35  # 이 값 미만이면 방문 완료 구역으로 간주
        self.heatmap_cells = []        # [(wx, wy, var), ...] RViz 히트맵 시각화용

        # 진척도 기반 타임아웃 & 끼임 감지
        self.best_dist = float('inf')
        self.last_progress_time = 0.0
        self.last_check_pos = None
        self.last_check_time = 0.0
        self.recovery_steps = 0
        self.recovery_turn_dir = 1.0

        # 라이다 최신 구역 최소 거리
        self.min_front = 10.0
        self.min_left = 10.0
        self.min_right = 10.0
        self.prev_angular = 0.0

        # 주행 제어 파라미터 (Diff / Mecanum 공통 호환)
        self.max_linear_vel = 0.25
        self.max_angular_vel = 0.90
        self.lookahead_dist = 0.45
        self.goal_tolerance = 0.32

        self.control_timer = self.create_timer(0.05, self.control_loop)
        self.get_logger().info('[A* + Cost-aware GPR 히트맵] 자율 매핑 및 사각지대 순찰 노드를 시작합니다!')

    def now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def update_pose_from_tf(self) -> bool:
        try:
            tf = self.tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time(), timeout=Duration(seconds=0.02)
            )
            self.robot_x = tf.transform.translation.x
            self.robot_y = tf.transform.translation.y
            q = tf.transform.rotation
            siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
            cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            self.robot_yaw = math.atan2(siny_cosp, cosy_cosp)
            self.pose_ready = True
            return True
        except Exception:
            return False

    def odom_cb(self, msg: Odometry):
        if not self.update_pose_from_tf():
            self.robot_x = msg.pose.pose.position.x
            self.robot_y = msg.pose.pose.position.y
            q = msg.pose.pose.orientation
            siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
            cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            self.robot_yaw = math.atan2(siny_cosp, cosy_cosp)
            self.pose_ready = True

        # Phase 1·2 모두 이동 중 0.6m 간격으로 GPR 관측 좌표 자동 누적
        if not self.gpr_points:
            self.gpr_points.append((self.robot_x, self.robot_y))
        else:
            lx, ly = self.gpr_points[-1]
            if math.hypot(self.robot_x - lx, self.robot_y - ly) >= 0.6:
                self.gpr_points.append((self.robot_x, self.robot_y))

    def scan_cb(self, msg: LaserScan):
        ranges = np.array(msg.ranges, dtype=np.float32)
        angles = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment
        valid = np.isfinite(ranges) & (ranges > 0.08) & (ranges < msg.range_max)

        def sector_min(deg_min, deg_max):
            mask = valid & (angles >= math.radians(deg_min)) & (angles <= math.radians(deg_max))
            return float(np.min(ranges[mask])) if np.any(mask) else 10.0

        self.min_front = sector_min(-32, 32)
        self.min_left = sector_min(32, 95)
        self.min_right = sector_min(-95, -32)

    def world_to_grid(self, x, y, ox, oy, res, w, h):
        gx = int((x - ox) / res)
        gy = int((y - oy) / res)
        if 0 <= gx < w and 0 <= gy < h:
            return gx, gy
        return None

    def grid_to_world(self, gx, gy, ox, oy, res):
        return ox + (gx + 0.5) * res, oy + (gy + 0.5) * res

    # -------------------- 순수 NumPy GPR 예측 분산 계산 --------------------
    def compute_gpr_variance(self, candidates_xy: np.ndarray) -> np.ndarray:
        """누적된 방문 좌표(self.gpr_points)를 기반으로 후보 점들의 예측 분산(0~1) 산출."""
        prior_var = self.gpr_sigma_f ** 2
        if len(candidates_xy) == 0:
            return np.array([], dtype=np.float64)
        if len(self.gpr_points) == 0:
            return np.full(len(candidates_xy), prior_var, dtype=np.float64)

        X = np.array(self.gpr_points, dtype=np.float64)
        X_star = np.asarray(candidates_xy, dtype=np.float64)
        l2 = 2.0 * (self.gpr_length_scale ** 2)

        sq_dist_xx = np.sum((X[:, None, :] - X[None, :, :]) ** 2, axis=-1)
        K = prior_var * np.exp(-sq_dist_xx / l2)
        K[np.diag_indices_from(K)] += (self.gpr_sigma_n ** 2) + 1e-4

        sq_dist_xs = np.sum((X[:, None, :] - X_star[None, :, :]) ** 2, axis=-1)
        K_s = prior_var * np.exp(-sq_dist_xs / l2)

        L = np.linalg.cholesky(K)
        V = np.linalg.solve(L, K_s)
        var = prior_var - np.sum(V ** 2, axis=0)
        return np.clip(var, 0.0, prior_var)

    # -------------------- BFS: 도달 가능 영역 + 실제 우회 이동 거리 동시 계산 --------------------
    def compute_reachable_mask(self, start_cell, safe_free, res):
        h, w = safe_free.shape
        sx, sy = start_cell
        reachable = np.zeros((h, w), dtype=bool)
        dist_grid = np.full((h, w), np.inf, dtype=np.float32)
        queue = deque()

        # 로봇이 벽 팽창 영역에 살짝 걸려 있어도 주변 4칸 내에서 시작 시드 확보
        for dy in range(-4, 5):
            for dx in range(-4, 5):
                ny, nx = sy + dy, sx + dx
                if 0 <= ny < h and 0 <= nx < w and safe_free[ny, nx]:
                    reachable[ny, nx] = True
                    dist_grid[ny, nx] = 0.0
                    queue.append((ny, nx))

        while queue:
            cy, cx = queue.popleft()
            next_d = dist_grid[cy, cx] + res
            for ny, nx in ((cy - 1, cx), (cy + 1, cx), (cy, cx - 1), (cy, cx + 1)):
                if 0 <= ny < h and 0 <= nx < w and safe_free[ny, nx] and not reachable[ny, nx]:
                    reachable[ny, nx] = True
                    dist_grid[ny, nx] = next_d
                    queue.append((ny, nx))
        return reachable, dist_grid

    # -------------------- 8방향 경량 격자 A* (벽면 근접 페널티 포함) --------------------
    def run_astar(self, start, goal, blocked, penalty_grid):
        h, w = blocked.shape
        sx, sy = start
        gx, gy = goal
        if blocked[gy, gx]:
            return None

        open_heap = []
        heapq.heappush(open_heap, (0.0, sx, sy))
        came_from = {}
        g_score = {(sx, sy): 0.0}

        neighbors = [
            (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
            (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414)
        ]

        max_expansions = 40000
        expansions = 0

        while open_heap and expansions < max_expansions:
            _, cx, cy = heapq.heappop(open_heap)
            expansions += 1

            if (cx, cy) == (gx, gy):
                path = []
                curr = (gx, gy)
                while curr in came_from:
                    path.append(curr)
                    curr = came_from[curr]
                path.append((sx, sy))
                path.reverse()
                return path

            curr_g = g_score[(cx, cy)]
            for dx, dy, step_cost in neighbors:
                nx, ny = cx + dx, cy + dy
                if not (0 <= nx < w and 0 <= ny < h) or blocked[ny, nx]:
                    continue

                tentative_g = curr_g + step_cost + float(penalty_grid[ny, nx])
                if tentative_g < g_score.get((nx, ny), float('inf')):
                    came_from[(nx, ny)] = (cx, cy)
                    g_score[(nx, ny)] = tentative_g
                    h_val = math.hypot(gx - nx, gy - ny)
                    heapq.heappush(open_heap, (tentative_g + h_val, nx, ny))

        return None

    def is_blacklisted(self, wx, wy) -> bool:
        for bx, by in self.blacklist:
            if math.hypot(wx - bx, wy - by) < 0.7:
                return True
        return False

    # -------------------- 지도 콜백: GPR 히트맵 갱신 + 목표·경로 결정 --------------------
    def map_cb(self, msg: OccupancyGrid):
        if not self.pose_ready:
            return
        self.update_pose_from_tf()

        w, h = msg.info.width, msg.info.height
        res = msg.info.resolution
        ox, oy = msg.info.origin.position.x, msg.info.origin.position.y
        grid = np.array(msg.data, dtype=np.int16).reshape((h, w))

        free_mask = (grid >= 0) & (grid < 50)
        obs_mask = grid >= 50
        unknown_mask = grid == -1

        # 4칸(0.20m) 절대 금지 팽창 (좁은 문턱 통과 허용) + 벽면 근접 페널티
        lethal_mask = dilate_mask(obs_mask, 4)
        near_wall_1 = dilate_mask(lethal_mask, 2)
        near_wall_2 = dilate_mask(near_wall_1, 2)

        penalty_grid = np.zeros((h, w), dtype=np.float32)
        penalty_grid[near_wall_2] = 0.8
        penalty_grid[near_wall_1] = 2.5

        blocked = lethal_mask | unknown_mask
        safe_free = free_mask & (~lethal_mask)

        start_cell = self.world_to_grid(self.robot_x, self.robot_y, ox, oy, res, w, h)
        if start_cell is None:
            return

        # 로봇 발밑 반경 3칸은 raw 장애물만 막아 벽 근처 탈출 허용
        sx, sy = start_cell
        y0, y1 = max(0, sy - 3), min(h, sy + 4)
        x0, x1 = max(0, sx - 3), min(w, sx + 4)
        blocked[y0:y1, x0:x1] = obs_mask[y0:y1, x0:x1]

        # 도달 가능 영역 및 실제 벽 우회 이동 거리(dist_grid) 동시 산출
        reachable, dist_grid = self.compute_reachable_mask(start_cell, safe_free, res)

        # 0.40m 균일 격자 위로 GPR 분산 히트맵 계산 (Phase 1·2 모두 실시간 시각화)
        step_cells = max(1, int(round(0.40 / res)))
        gy_idx = np.arange(0, h, step_cells)
        gx_idx = np.arange(0, w, step_cells)
        sub_reach = reachable[np.ix_(gy_idx, gx_idx)]
        ry, rx = np.where(sub_reach)

        grid_cells = []
        world_pts = []
        for idx in range(len(rx)):
            gx = int(gx_idx[rx[idx]])
            gy = int(gy_idx[ry[idx]])
            wx, wy = self.grid_to_world(gx, gy, ox, oy, res)
            grid_cells.append((gx, gy))
            world_pts.append((wx, wy))

        variances = np.array([], dtype=np.float64)
        if world_pts:
            variances = self.compute_gpr_variance(np.array(world_pts, dtype=np.float64))
            self.heatmap_cells = [
                (world_pts[i][0], world_pts[i][1], float(variances[i]))
                for i in range(len(world_pts))
                if variances[i] >= self.gpr_var_threshold
            ]
        else:
            self.heatmap_cells = []

        now = self.now_sec()

        # 1) 진행 중인 목표 유지 및 최신 지도로 A* 경로 재계산
        if self.target_point is not None:
            tx, ty = self.target_point
            dist = math.hypot(tx - self.robot_x, ty - self.robot_y)

            if dist < self.goal_tolerance:
                self.get_logger().info(f'[{self.phase}] 목표 도달 완료! ({tx:.2f}, {ty:.2f})')
                self.target_point = None
                self.current_path = []
            else:
                if dist < self.best_dist - 0.20:
                    self.best_dist = dist
                    self.last_progress_time = now
                elif now - self.last_progress_time > 8.0:
                    self.get_logger().warn(f'[{self.phase}] 진척 없음(8초) -> 블랙리스트 ({tx:.2f}, {ty:.2f})')
                    self.blacklist.append((tx, ty))
                    self.target_point = None
                    self.current_path = []
                else:
                    goal_cell = self.world_to_grid(tx, ty, ox, oy, res, w, h)
                    if goal_cell is not None:
                        new_path = self.run_astar(start_cell, goal_cell, blocked, penalty_grid)
                        if new_path:
                            self.current_path = [
                                self.grid_to_world(px, py, ox, oy, res) for px, py in new_path
                            ]
                            self.publish_plan_and_markers()
                            return
                        else:
                            self.blacklist.append((tx, ty))
                            self.target_point = None
                            self.current_path = []

        # 2) 새 목표 선정 (Phase 1: 프론티어 / Phase 2: Cost-aware GPR)
        candidates = []

        if self.phase == 'EXPLORE_FRONTIER':
            # 2칸 확장으로 벽 모서리 근처 미탐색 경계선까지 누락 없이 검출
            unk_adj = dilate_mask(unknown_mask, 2)
            frontier_mask = reachable & unk_adj
            fy, fx = np.where(frontier_mask)

            raw_frontiers = []
            if len(fx) > 0:
                step = max(1, len(fx) // 300)
                for idx in range(0, len(fx), step):
                    gx, gy = int(fx[idx]), int(fy[idx])
                    path_dist = float(dist_grid[gy, gx])
                    if not math.isfinite(path_dist) or path_dist < 0.35:
                        continue
                    wx, wy = self.grid_to_world(gx, gy, ox, oy, res)
                    if self.is_blacklisted(wx, wy):
                        continue
                    raw_frontiers.append((path_dist, gx, gy, wx, wy))

            # 실제 이동 거리순 정렬 후 서로 0.6m 이상 떨어진 대표 프론티어 분산 추출
            raw_frontiers.sort(key=lambda item: item[0])
            for path_dist, gx, gy, wx, wy in raw_frontiers:
                if all(math.hypot(wx - c[3], wy - c[4]) >= 0.6 for c in candidates):
                    candidates.append((path_dist, gx, gy, wx, wy, 0.0))
                if len(candidates) >= 20:
                    break

            if not candidates and np.sum(reachable) > 40:
                self.no_frontier_count += 1
                self.get_logger().info(f'[Phase 1 확인 중] 유효 프론티어 없음 ({self.no_frontier_count}/3)')
                if self.no_frontier_count >= 3:
                    self.phase = 'PATROL_GPR'
                    self.no_frontier_count = 0
                    self.blacklist.clear()
                    self.get_logger().info(
                        '==========================================================\n'
                        '[Phase 2 전환] 1차 매핑 완료! Cost-aware GPR 사각지대 순찰을 시작합니다.\n'
                        '=========================================================='
                    )
            elif candidates:
                self.no_frontier_count = 0

        if self.phase == 'PATROL_GPR':
            if len(world_pts) > 0 and len(self.blacklist) < 6:
                v_avg = 0.22   # 평균 주행 속도 (m/s)
                t_base = 2.0   # Phase 2 기본 시간 보정 (추후 Phase 3 가스 추적 시 16.0초 적용)

                for i in range(len(world_pts)):
                    v = float(variances[i])
                    if v < self.gpr_var_threshold:
                        continue
                    wx, wy = world_pts[i]
                    gx, gy = grid_cells[i]
                    path_dist = float(dist_grid[gy, gx])
                    if not math.isfinite(path_dist) or path_dist < 0.5 or self.is_blacklisted(wx, wy):
                        continue

                    # Cost-aware 점수: 단위 시간당 불확실성 해소량 (클수록 우선 -> 오름차순 정렬용 음수)
                    travel_time = path_dist / v_avg
                    cost_aware_score = v / (travel_time + t_base)
                    candidates.append((-cost_aware_score, gx, gy, wx, wy, v))

            if not candidates:
                self.patrol_cycle += 1
                self.gpr_points = [(self.robot_x, self.robot_y)]
                self.blacklist.clear()
                self.get_logger().info(
                    f'[Phase 2 전 구역 스캔 완료] GPR 불확실성 해소! 기록을 초기화하고 {self.patrol_cycle}회차 순찰을 시작합니다.'
                )
                self.publish_plan_and_markers()
                return

        # 3) 최우선 후보들 중 실제로 A* 경로가 뚫리는 첫 지점을 목표로 확정
        if candidates:
            candidates.sort(key=lambda item: item[0])
            for _, gx, gy, wx, wy, var_val in candidates[:20]:
                path_cells = self.run_astar(start_cell, (gx, gy), blocked, penalty_grid)
                if path_cells and len(path_cells) >= 2:
                    self.target_point = (wx, wy)
                    self.current_path = [
                        self.grid_to_world(px, py, ox, oy, res) for px, py in path_cells
                    ]
                    self.best_dist = math.hypot(wx - self.robot_x, wy - self.robot_y)
                    self.last_progress_time = now
                    self.no_frontier_count = 0
                    if self.phase == 'PATROL_GPR':
                        self.get_logger().info(
                            f'[Phase 2 Cost-aware GPR+A*] 목표 확정: ({wx:.2f}, {wy:.2f}) | 분산: {var_val:.2f} | 직선거리: {self.best_dist:.2f}m'
                        )
                    else:
                        self.get_logger().info(
                            f'[Phase 1 매핑+A*] 목표 확정: ({wx:.2f}, {wy:.2f}) | 직선거리: {self.best_dist:.2f}m'
                        )
                    break
            else:
                if self.phase == 'EXPLORE_FRONTIER' and np.sum(reachable) > 40:
                    self.no_frontier_count += 1
                    self.get_logger().info(
                        f'[Phase 1 확인 중] A* 도달 가능 프론티어 없음 ({self.no_frontier_count}/3)'
                    )
                    if self.no_frontier_count >= 3:
                        self.phase = 'PATROL_GPR'
                        self.no_frontier_count = 0
                        self.blacklist.clear()
                        self.get_logger().info('[Phase 2 전환] 도달 가능 프론티어 없음(3회 확인) -> GPR 순찰 시작')

        self.publish_plan_and_markers()

    # -------------------- 20Hz Pure Pursuit 경로 추종 --------------------
    def control_loop(self):
        cmd = Twist()
        if not self.pose_ready:
            self.cmd_pub.publish(cmd)
            return

        self.update_pose_from_tf()
        now = self.now_sec()

        # 1) 자가 복구(후진 후 회전)
        if self.recovery_steps > 0:
            self.recovery_steps -= 1
            if self.recovery_steps > 10:
                cmd.linear.x = -0.16
                cmd.angular.z = 0.0
            else:
                cmd.linear.x = 0.0
                cmd.angular.z = 0.75 * self.recovery_turn_dir
            self.cmd_pub.publish(cmd)
            return

        # 2) 전방 초근접 충돌 방지
        if self.min_front < 0.28:
            self.recovery_steps = 22
            self.recovery_turn_dir = 1.0 if self.min_left >= self.min_right else -1.0
            self.get_logger().warn(f'전방 근접({self.min_front:.2f}m) -> 비상 후진/회전 복구')
            self.cmd_pub.publish(cmd)
            return

        # 3) 경로가 없으면 정지 대기
        if not self.current_path or self.target_point is None:
            self.cmd_pub.publish(cmd)
            return

        # 4) 끼임 감지 (2.5초간 6cm 미만 이동 시)
        if self.last_check_pos is None:
            self.last_check_pos = (self.robot_x, self.robot_y)
            self.last_check_time = now
        elif now - self.last_check_time > 2.5:
            moved = math.hypot(self.robot_x - self.last_check_pos[0], self.robot_y - self.last_check_pos[1])
            self.last_check_pos = (self.robot_x, self.robot_y)
            self.last_check_time = now
            if moved < 0.06:
                self.recovery_steps = 24
                self.recovery_turn_dir = 1.0 if self.min_left >= self.min_right else -1.0
                self.get_logger().warn('주행 끼임 감지 -> 자가 복구 실행')
                return

        # 5) Pure Pursuit 전방 주시점(Lookahead Point) 탐색
        dists = [math.hypot(px - self.robot_x, py - self.robot_y) for px, py in self.current_path]
        closest_idx = int(np.argmin(dists))

        lookahead_pt = self.current_path[-1]
        for idx in range(closest_idx, len(self.current_path)):
            if dists[idx] >= self.lookahead_dist:
                lookahead_pt = self.current_path[idx]
                break

        dx = lookahead_pt[0] - self.robot_x
        dy = lookahead_pt[1] - self.robot_y
        target_angle = math.atan2(dy, dx)
        alpha = normalize_angle(target_angle - self.robot_yaw)
        ld = max(math.hypot(dx, dy), 0.1)

        # 각도 오차가 크면 제자리 회전 먼저 수행 (코너 긁힘 방지)
        if abs(alpha) > math.radians(55.0):
            v = 0.0
            w = max(-self.max_angular_vel, min(self.max_angular_vel, 1.3 * alpha))
        else:
            speed_scale = max(0.35, 1.0 - abs(alpha) / math.radians(65.0))
            if self.min_front < 0.55:
                speed_scale *= 0.55
            v = self.max_linear_vel * speed_scale
            curvature = (2.0 * math.sin(alpha)) / ld
            w = v * curvature

            # 좌우 벽면이 0.30m 이내로 바짝 붙었을 때 약한 반발 보정
            if self.min_left < 0.30:
                w -= 0.35
            if self.min_right < 0.30:
                w += 0.35

            w = max(-self.max_angular_vel, min(self.max_angular_vel, w))

        w = 0.45 * self.prev_angular + 0.55 * w
        self.prev_angular = w

        cmd.linear.x = float(v)
        cmd.angular.z = float(w)
        self.cmd_pub.publish(cmd)

    # -------------------- RViz2 시각화 (/plan + /gpr_markers) --------------------
    def publish_plan_and_markers(self):
        stamp = self.get_clock().now().to_msg()

        # 1) A* 전역 경로선 (/plan)
        path_msg = Path()
        path_msg.header.frame_id = 'map'
        path_msg.header.stamp = stamp
        for wx, wy in self.current_path:
            ps = PoseStamped()
            ps.header = path_msg.header
            ps.pose.position.x = float(wx)
            ps.pose.position.y = float(wy)
            ps.pose.orientation.w = 1.0
            path_msg.poses.append(ps)
        self.plan_pub.publish(path_msg)

        # 2) GPR 미방문 구역 히트맵 (CUBE_LIST)
        ma = MarkerArray()
        hm = Marker()
        hm.header.frame_id = 'map'
        hm.header.stamp = stamp
        hm.ns = 'gpr_uncertainty_heatmap'
        hm.id = 0
        hm.type = Marker.CUBE_LIST
        hm.pose.orientation.w = 1.0
        hm.scale.x = 0.36
        hm.scale.y = 0.36
        hm.scale.z = 0.02

        if self.heatmap_cells:
            hm.action = Marker.ADD
            span = max(1e-3, 1.0 - self.gpr_var_threshold)
            for wx, wy, var in self.heatmap_cells:
                pt = Point()
                pt.x = float(wx)
                pt.y = float(wy)
                pt.z = 0.05
                hm.points.append(pt)

                # 분산 0.35(연한 노랑) -> 0.70(주황) -> 1.0(진한 빨강)
                norm = max(0.0, min(1.0, (var - self.gpr_var_threshold) / span))
                c = ColorRGBA()
                c.r = 1.0
                c.g = float(0.85 * (1.0 - norm))
                c.b = 0.05
                c.a = float(0.25 + 0.45 * norm)
                hm.colors.append(c)
        else:
            hm.action = Marker.DELETE
        ma.markers.append(hm)

        # 3) 현재 목표 지점 마커 (하늘색 구)
        tm = Marker()
        tm.header.frame_id = 'map'
        tm.header.stamp = stamp
        tm.ns = 'current_target'
        tm.id = 1
        tm.type = Marker.SPHERE
        if self.target_point is not None:
            tm.action = Marker.ADD
            tm.pose.position.x = float(self.target_point[0])
            tm.pose.position.y = float(self.target_point[1])
            tm.pose.position.z = 0.20
            tm.pose.orientation.w = 1.0
            tm.scale.x = 0.30
            tm.scale.y = 0.30
            tm.scale.z = 0.30
            tm.color.r = 0.0
            tm.color.g = 0.95
            tm.color.b = 1.0
            tm.color.a = 0.95
        else:
            tm.action = Marker.DELETE
        ma.markers.append(tm)

        self.marker_pub.publish(ma)


def main(args=None):
    rclpy.init(args=args)
    node = AStarGprExplorer()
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
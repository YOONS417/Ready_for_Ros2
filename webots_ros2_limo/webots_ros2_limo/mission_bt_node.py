#!/usr/bin/env python3
"""주행(ExplorePatrol Action)과 가스 역추적(TrackGasSource Action)을 통합 제어하는 Behavior Tree 노드.

BT 구조:
Root [ReactiveSequence]
├── [Fallback] 0. 기준선 준비 게이트
│    ├── (C) IsBaselineReady
│    └── [A] WaitForBaseline
└── [ReactiveFallback] 메인 미션 선점 제어
     ├── [MemorySequence] 1순위: 가스 탐지 · 확인 · 역추적 · 후처리
     │    ├── (C) IsGasTriggered
     │    ├── [A] ConfirmGasLeak
     │    ├── [A] TrackGasSourceNode     (Action Client: /track_gas_source)
     │    ├── [A] Trigger3DScanNode      (Service Client: /start_scan, 옵션)
     │    └── [A] ResolveAndResetGasNode (Service Client: /gas/reset_tracker)
     └── [A] ExplorePatrolNode           (Action Client: /explore_patrol)
"""
from enum import Enum
import math
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32MultiArray, String, UInt16
from std_srvs.srv import Trigger

from limo_gas_interfaces.action import ExplorePatrol, TrackGasSource


# ======================================================================
# 1. 경량 Behavior Tree 엔진 (외부 py_trees 의존성 없이 ROS 2 단독 실행 가능)
# ======================================================================
class Status(Enum):
    SUCCESS = 1
    FAILURE = 2
    RUNNING = 3


class BTNode:
    def __init__(self, name: str):
        self.name = name

    def tick(self) -> Status:
        raise NotImplementedError

    def halt(self):
        pass


class Fallback(BTNode):
    """순차 선택자(?): 첫 번째 SUCCESS 또는 RUNNING에서 정지."""

    def __init__(self, name, children):
        super().__init__(name)
        self.children = list(children)

    def tick(self) -> Status:
        for i, child in enumerate(self.children):
            st = child.tick()
            if st != Status.FAILURE:
                for other in self.children[i + 1:]:
                    other.halt()
                return st
        return Status.FAILURE

    def halt(self):
        for child in self.children:
            child.halt()


class ReactiveFallback(BTNode):
    """선점형 선택자(?*): 매 틱 좌측(높은 우선순위)부터 재평가하고, 상위 분기 활성 시 하위 분기를 즉시 halt."""

    def __init__(self, name, children):
        super().__init__(name)
        self.children = list(children)

    def tick(self) -> Status:
        for i, child in enumerate(self.children):
            st = child.tick()
            if st != Status.FAILURE:
                for other in self.children[i + 1:]:
                    other.halt()
                return st
        return Status.FAILURE

    def halt(self):
        for child in self.children:
            child.halt()


class ReactiveSequence(BTNode):
    """반응형 시퀀스(->*): 매 틱 앞 조건부터 다시 평가해 조건이 깨지면 뒤 노드를 halt."""

    def __init__(self, name, children):
        super().__init__(name)
        self.children = list(children)

    def tick(self) -> Status:
        for i, child in enumerate(self.children):
            st = child.tick()
            if st != Status.SUCCESS:
                for other in self.children[i + 1:]:
                    other.halt()
                return st
        return Status.SUCCESS

    def halt(self):
        for child in self.children:
            child.halt()


class MemorySequence(BTNode):
    """메모리 시퀀스(->): RUNNING 중인 자식 인덱스를 기억해 역추적 도중 앞 조건으로 취소되지 않게 유지."""

    def __init__(self, name, children):
        super().__init__(name)
        self.children = list(children)
        self.current_idx = 0

    def tick(self) -> Status:
        while self.current_idx < len(self.children):
            st = self.children[self.current_idx].tick()
            if st == Status.RUNNING:
                return Status.RUNNING
            if st == Status.FAILURE:
                self.halt()
                return Status.FAILURE
            self.current_idx += 1
        self.current_idx = 0
        return Status.SUCCESS

    def halt(self):
        for child in self.children:
            child.halt()
        self.current_idx = 0


# ======================================================================
# 2. BT Leaf Nodes (Condition / Action Client / Service Client)
# ======================================================================
class IsBaselineReady(BTNode):
    def __init__(self, ctx):
        super().__init__('IsBaselineReady')
        self.ctx = ctx

    def tick(self) -> Status:
        return Status.SUCCESS if (not self.ctx.require_gas_threshold or self.ctx.baseline_ready) else Status.FAILURE


class WaitForBaseline(BTNode):
    def __init__(self, ctx):
        super().__init__('WaitForBaseline')
        self.ctx = ctx

    def tick(self) -> Status:
        self.ctx.set_mission_state('WAIT_BASELINE')
        self.ctx.cmd_pub.publish(Twist())
        return Status.RUNNING


class IsGasTriggered(BTNode):
    """CO2 >= stop_threshold 이고 최근 해결된 쿨다운 반경 밖일 때만 SUCCESS."""

    def __init__(self, ctx):
        super().__init__('IsGasTriggered')
        self.ctx = ctx

    def tick(self) -> Status:
        if self.ctx.stop_after_gas_found and self.ctx.gas_mission_completed_once:
            return Status.FAILURE
        if not self.ctx.baseline_ready or self.ctx.stop_threshold is None:
            return Status.FAILURE
        if self.ctx.latest_co2 is None or self.ctx.latest_co2 < self.ctx.stop_threshold:
            return Status.FAILURE

        now = time.monotonic()
        self.ctx.resolved_gas_spots = [
            (rx, ry, ts) for (rx, ry, ts) in self.ctx.resolved_gas_spots
            if (now - ts) < self.ctx.gas_cooldown_sec
        ]
        for rx, ry, _ in self.ctx.resolved_gas_spots:
            if math.hypot(self.ctx.robot_x - rx, self.ctx.robot_y - ry) < self.ctx.gas_cooldown_radius:
                return Status.FAILURE

        self.ctx.first_hit_time = now
        return Status.SUCCESS


class ConfirmGasLeak(BTNode):
    """정지 상태에서 히스테리시스(정지 임계 2회 연속 vs 해제 임계 2회 연속)로 오감지를 배제."""

    def __init__(self, ctx):
        super().__init__('ConfirmGasLeak')
        self.ctx = ctx
        self.active = False
        self.last_seq = -1
        self.high_count = 0
        self.low_count = 0

    def tick(self) -> Status:
        self.ctx.set_mission_state('GAS_CONFIRMING')
        self.ctx.cmd_pub.publish(Twist())

        if not self.active:
            self.active = True
            self.high_count = 0
            self.low_count = 0
            self.last_seq = -1
            self.ctx.get_logger().warning(
                f'[BT ConfirmGasLeak] CO2={self.ctx.latest_co2} >= {self.ctx.stop_threshold}; 정지 확인 시작'
            )

        if self.ctx.co2_seq == self.last_seq:
            return Status.RUNNING

        self.last_seq = self.ctx.co2_seq
        val = self.ctx.latest_co2
        if val is None:
            return Status.RUNNING

        if val >= self.ctx.stop_threshold:
            self.high_count += 1
            self.low_count = 0
            if self.high_count >= self.ctx.confirm_samples:
                self.active = False
                self.ctx.get_logger().warning('[BT ConfirmGasLeak] 지속 감지 확정 -> /track_gas_source 실행')
                return Status.SUCCESS
        elif val <= self.ctx.release_threshold:
            self.low_count += 1
            self.high_count = 0
            if self.low_count >= self.ctx.confirm_samples:
                self.active = False
                self.ctx.get_logger().info('[BT ConfirmGasLeak] 해제 임계값 이하 복귀 -> 오감지 판정, 순찰 재개')
                return Status.FAILURE
        else:
            self.high_count = 0
            self.low_count = 0

        return Status.RUNNING

    def halt(self):
        self.active = False
        self.high_count = 0
        self.low_count = 0


class TrackGasSourceNode(BTNode):
    """ROS 2 Action Client(/track_gas_source)를 감싸는 BT Action 노드."""

    def __init__(self, ctx):
        super().__init__('TrackGasSourceNode')
        self.ctx = ctx
        self.state = 'IDLE'  # IDLE | SENDING | RUNNING | DONE
        self.goal_handle = None
        self.result_status = None
        self.result_msg = None

    def tick(self) -> Status:
        self.ctx.set_mission_state('GAS_TRACKING')

        if self.state == 'IDLE':
            if not self.ctx.gas_action_client.wait_for_server(timeout_sec=0.1):
                self.ctx.get_logger().warning('/track_gas_source Action 서버 대기 중...')
                return Status.RUNNING

            # 확인(CONFIRMING)에 걸린 시간만큼 lag를 더해 최초 감지 4초 전 지점을 정확히 복귀
            confirm_elapsed = max(0.0, time.monotonic() - self.ctx.first_hit_time)
            goal = TrackGasSource.Goal()
            goal.total_measurements = int(self.ctx.gas_total_measurements)
            goal.sensor_lag_sec = float(self.ctx.gas_sensor_lag_sec + confirm_elapsed)
            goal.settle_sec = float(self.ctx.gas_probe_settle_sec)
            goal.sample_count = int(self.ctx.gas_probe_sample_count)
            goal.align_camera_to_source = bool(self.ctx.gas_align_source_enabled)

            self.state = 'SENDING'
            self.result_status = None
            self.result_msg = None
            fut = self.ctx.gas_action_client.send_goal_async(goal, feedback_callback=self._feedback_cb)
            fut.add_done_callback(self._goal_response_cb)
            return Status.RUNNING

        if self.state in ('SENDING', 'RUNNING'):
            return Status.RUNNING

        # DONE
        ok = (self.result_status == GoalStatus.STATUS_SUCCEEDED)
        if self.result_msg is not None:
            self.ctx.last_peak_co2 = float(self.result_msg.peak_co2_ppm)
            self.ctx.last_source_pose = self.result_msg.source_pose
            self.ctx.get_logger().warning(
                f'[BT TrackGasSource 완료] success={ok}, reason={self.result_msg.stop_reason}, '
                f'peak={self.result_msg.peak_co2_ppm:.0f} ppm, n={self.result_msg.completed_measurements}'
            )
        self.state = 'IDLE'
        self.goal_handle = None
        return Status.SUCCESS if ok else Status.FAILURE

    def _feedback_cb(self, fb_msg):
        fb = fb_msg.feedback
        self.ctx.set_mission_state(f'GAS:{fb.current_fsm_state}({fb.current_measurement_idx})')

    def _goal_response_cb(self, future):
        gh = future.result()
        if not gh.accepted:
            self.ctx.get_logger().error('/track_gas_source Goal이 거절되었습니다.')
            self.result_status = GoalStatus.STATUS_ABORTED
            self.state = 'DONE'
            return
        if self.state == 'IDLE':
            gh.cancel_goal_async()
            return
        self.goal_handle = gh
        self.state = 'RUNNING'
        gh.get_result_async().add_done_callback(self._result_cb)

    def _result_cb(self, future):
        wrapped = future.result()
        self.result_status = wrapped.status
        self.result_msg = wrapped.result
        self.state = 'DONE'

    def halt(self):
        if self.goal_handle is not None:
            try:
                self.goal_handle.cancel_goal_async()
            except Exception:
                pass
            self.goal_handle = None
        self.state = 'IDLE'


class Trigger3DScanNode(BTNode):
    """(선택) 탐지 완료 후 /start_scan Service를 호출하고 /scan_status 완료를 대기."""

    def __init__(self, ctx):
        super().__init__('Trigger3DScanNode')
        self.ctx = ctx
        self.state = 'IDLE'  # IDLE | CALLING | WAITING
        self.start_time = 0.0

    def tick(self) -> Status:
        if not self.ctx.enable_3d_scan:
            return Status.SUCCESS

        self.ctx.set_mission_state('SCANNING_3D')
        if self.state == 'IDLE':
            if not self.ctx.scan_srv_client.wait_for_service(timeout_sec=0.1):
                self.ctx.get_logger().warning('/start_scan 서비스 없음 -> 3D 스캔 단계를 건너뜁니다.')
                return Status.SUCCESS
            self.ctx.latest_scan_status = ''
            self.state = 'CALLING'
            self.start_time = time.monotonic()
            fut = self.ctx.scan_srv_client.call_async(Trigger.Request())
            fut.add_done_callback(self._srv_cb)
            return Status.RUNNING

        if self.state == 'CALLING':
            return Status.RUNNING

        st = self.ctx.latest_scan_status
        if st.startswith('done:'):
            self.ctx.get_logger().warning(f'[BT Trigger3DScan] 3D 스캔 완료: {st}')
            self.state = 'IDLE'
            return Status.SUCCESS
        if st.startswith('error:') or (time.monotonic() - self.start_time) > 180.0:
            self.ctx.get_logger().error(f'[BT Trigger3DScan] 스캔 실패 또는 타임아웃: {st}')
            self.state = 'IDLE'
            return Status.FAILURE
        return Status.RUNNING

    def _srv_cb(self, future):
        try:
            res = future.result()
            if res.success:
                self.state = 'WAITING'
            else:
                self.ctx.latest_scan_status = f'error:{res.message}'
                self.state = 'WAITING'
        except Exception as exc:
            self.ctx.latest_scan_status = f'error:{exc}'
            self.state = 'WAITING'

    def halt(self):
        self.state = 'IDLE'


class ResolveAndResetGasNode(BTNode):
    """탐지 완료 좌표를 쿨다운 등록하고 /gas/reset_tracker 서비스를 호출해 트래커를 초기화."""

    def __init__(self, ctx):
        super().__init__('ResolveAndResetGasNode')
        self.ctx = ctx
        self.calling = False
        self.done = False

    def tick(self) -> Status:
        if not self.calling and not self.done:
            self.ctx.gas_mission_completed_once = True
            self.ctx.resolved_gas_spots.append((self.ctx.robot_x, self.ctx.robot_y, time.monotonic()))
            if self.ctx.stop_after_gas_found:
                self.ctx.set_mission_state('MISSION_COMPLETE_STOPPED')
                self.ctx.cmd_pub.publish(Twist())
                self.ctx.get_logger().warning('>>> [BT] 가스 탐지 및 후처리 완료! stop_after_gas_found=True로 최종 정지합니다. <<<')
                return Status.SUCCESS

            if self.ctx.reset_gas_client.wait_for_service(timeout_sec=0.1):
                self.calling = True
                fut = self.ctx.reset_gas_client.call_async(Trigger.Request())
                fut.add_done_callback(self._done_cb)
                return Status.RUNNING
            return Status.SUCCESS

        if self.done:
            self.calling = False
            self.done = False
            return Status.SUCCESS
        return Status.RUNNING

    def _done_cb(self, _future):
        self.done = True

    def halt(self):
        self.calling = False
        self.done = False


class ExplorePatrolNode(BTNode):
    """ROS 2 Action Client(/explore_patrol)를 감싸는 BT 주행 노드. 가스 선점 시 halt()로 즉시 취소."""

    def __init__(self, ctx):
        super().__init__('ExplorePatrolNode')
        self.ctx = ctx
        self.state = 'IDLE'  # IDLE | SENDING | RUNNING
        self.goal_handle = None

    def tick(self) -> Status:
        if self.ctx.stop_after_gas_found and self.ctx.gas_mission_completed_once:
            self.ctx.set_mission_state('MISSION_COMPLETE_STOPPED')
            self.ctx.cmd_pub.publish(Twist())
            return Status.RUNNING

        if self.state == 'IDLE':
            if not self.ctx.nav_action_client.wait_for_server(timeout_sec=0.1):
                self.ctx.set_mission_state('WAIT_NAV_SERVER')
                return Status.RUNNING
            goal = ExplorePatrol.Goal()
            goal.mode = 'auto'
            self.state = 'SENDING'
            self.ctx.set_mission_state('EXPLORING')
            fut = self.ctx.nav_action_client.send_goal_async(goal, feedback_callback=self._feedback_cb)
            fut.add_done_callback(self._goal_response_cb)
            return Status.RUNNING

        return Status.RUNNING

    def _feedback_cb(self, fb_msg):
        fb = fb_msg.feedback
        self.ctx.set_mission_state(f'NAV:{fb.current_phase}(C{fb.patrol_cycle})')

    def _goal_response_cb(self, future):
        gh = future.result()
        if not gh.accepted:
            self.state = 'IDLE'
            return
        if self.state == 'IDLE':
            gh.cancel_goal_async()
            return
        self.goal_handle = gh
        self.state = 'RUNNING'
        gh.get_result_async().add_done_callback(self._result_cb)

    def _result_cb(self, _future):
        self.goal_handle = None
        self.state = 'IDLE'

    def halt(self):
        if self.state != 'IDLE':
            self.ctx.get_logger().warning('[BT ExplorePatrolNode] 상위 가스 분기 선점 -> /explore_patrol 즉시 취소!')
        if self.goal_handle is not None:
            try:
                self.goal_handle.cancel_goal_async()
            except Exception:
                pass
            self.goal_handle = None
        self.state = 'IDLE'


# ======================================================================
# 3. ROS 2 BT Coordinator Node
# ======================================================================
class MissionBTNode(Node):
    """5Hz Behavior Tree 틱으로 주행 Action과 가스 역추적 Action을 조율하는 상위 제어 노드."""

    def __init__(self):
        super().__init__('mission_bt_node')
        self.cb_group = ReentrantCallbackGroup()

        self.declare_parameter('require_gas_threshold', True)
        self.declare_parameter('gas_co2_topic', '/gas/scd30/co2')
        self.declare_parameter('gas_threshold_topic', '/gas/scd30/thresholds')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('gas_confirm_samples', 2)
        self.declare_parameter('gas_total_measurements', 8)
        self.declare_parameter('gas_sensor_lag_sec', 4.0)
        self.declare_parameter('gas_probe_settle_sec', 4.0)
        self.declare_parameter('gas_probe_sample_count', 4)
        self.declare_parameter('gas_align_source_enabled', True)
        self.declare_parameter('gas_cooldown_sec', 60.0)
        self.declare_parameter('gas_cooldown_radius', 1.5)
        self.declare_parameter('enable_3d_scan', False)
        self.declare_parameter('stop_after_gas_found', True)

        self.require_gas_threshold = bool(self.get_parameter('require_gas_threshold').value)
        self.gas_co2_topic = str(self.get_parameter('gas_co2_topic').value)
        self.gas_threshold_topic = str(self.get_parameter('gas_threshold_topic').value)
        self.cmd_vel_topic = str(self.get_parameter('cmd_vel_topic').value)
        self.confirm_samples = int(self.get_parameter('gas_confirm_samples').value)
        self.gas_total_measurements = int(self.get_parameter('gas_total_measurements').value)
        self.gas_sensor_lag_sec = float(self.get_parameter('gas_sensor_lag_sec').value)
        self.gas_probe_settle_sec = float(self.get_parameter('gas_probe_settle_sec').value)
        self.gas_probe_sample_count = int(self.get_parameter('gas_probe_sample_count').value)
        self.gas_align_source_enabled = bool(self.get_parameter('gas_align_source_enabled').value)
        self.gas_cooldown_sec = float(self.get_parameter('gas_cooldown_sec').value)
        self.gas_cooldown_radius = float(self.get_parameter('gas_cooldown_radius').value)
        self.enable_3d_scan = bool(self.get_parameter('enable_3d_scan').value)
        self.stop_after_gas_found = bool(self.get_parameter('stop_after_gas_found').value)

        # Blackboard 공유 상태
        self.baseline_ready = False
        self.baseline_ppm = None
        self.stop_threshold = None
        self.release_threshold = None
        self.latest_co2 = None
        self.co2_seq = 0
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.first_hit_time = 0.0
        self.resolved_gas_spots = []
        self.gas_mission_completed_once = False
        self.last_peak_co2 = 0.0
        self.last_source_pose = None
        self.latest_scan_status = ''
        self.mission_state = 'INIT'

        # ROS 2 Subscribers & Publishers
        threshold_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(UInt16, self.gas_co2_topic, self.co2_cb, 10, callback_group=self.cb_group)
        self.create_subscription(
            Float32MultiArray, self.gas_threshold_topic, self.threshold_cb, threshold_qos, callback_group=self.cb_group
        )
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10, callback_group=self.cb_group)
        self.create_subscription(String, '/scan_status', self.scan_status_cb, 10, callback_group=self.cb_group)

        self.cmd_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.state_pub = self.create_publisher(String, '/mission/state', 10)

        # Action Clients & Service Clients
        self.nav_action_client = ActionClient(self, ExplorePatrol, '/explore_patrol', callback_group=self.cb_group)
        self.gas_action_client = ActionClient(self, TrackGasSource, '/track_gas_source', callback_group=self.cb_group)
        self.reset_gas_client = self.create_client(Trigger, '/gas/reset_tracker', callback_group=self.cb_group)
        self.scan_srv_client = self.create_client(Trigger, '/start_scan', callback_group=self.cb_group)

        # Behavior Tree 조립
        self.tree = ReactiveSequence('Root', [
            Fallback('BaselineGate', [
                IsBaselineReady(self),
                WaitForBaseline(self),
            ]),
            ReactiveFallback('MissionSelector', [
                MemorySequence('GasResponsePipeline', [
                    IsGasTriggered(self),
                    ConfirmGasLeak(self),
                    TrackGasSourceNode(self),
                    Trigger3DScanNode(self),
                    ResolveAndResetGasNode(self),
                ]),
                ExplorePatrolNode(self),
            ]),
        ])

        self.create_timer(0.2, self.tick_tree, callback_group=self.cb_group)
        self.get_logger().info('[MissionBTNode 시작] 5Hz Behavior Tree 실행 중')

    def set_mission_state(self, state_str: str):
        if state_str != self.mission_state:
            self.mission_state = state_str
            self.get_logger().info(f'[BT 상태 전환] -> {state_str}')
        self.state_pub.publish(String(data=self.mission_state))

    def threshold_cb(self, msg):
        if len(msg.data) < 3:
            return
        baseline = float(msg.data[0])
        stop_th = int(round(msg.data[1]))
        release_th = int(round(msg.data[2]))
        if 0 <= release_th < stop_th:
            self.baseline_ppm = baseline
            self.stop_threshold = stop_th
            self.release_threshold = release_th
            if not self.baseline_ready:
                self.baseline_ready = True
                self.get_logger().warning(
                    f'[BT] 기준선 수신 완료: base={baseline:.0f}, stop={stop_th}, release={release_th} ppm'
                )

    def co2_cb(self, msg):
        self.latest_co2 = int(msg.data)
        self.co2_seq += 1

    def odom_cb(self, msg):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y

    def scan_status_cb(self, msg):
        self.latest_scan_status = msg.data

    def tick_tree(self):
        self.tree.tick()

    def shutdown_tree(self):
        self.tree.halt()
        self.cmd_pub.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = MissionBTNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown_tree()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

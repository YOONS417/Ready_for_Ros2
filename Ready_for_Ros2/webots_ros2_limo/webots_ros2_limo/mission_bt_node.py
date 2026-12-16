#!/usr/bin/env python3
"""주행(ExplorePatrol/Nav2) · 계기판 비전 점검(limo_gauge_demo V3) · 가스 역추적(SCD30/Mock) 통합 BT 노드.

BT 구조 (5Hz Tick):
Root [ReactiveSequence]
├── [Fallback] 0. BaselineGate
│    ├── (C) IsBaselineReady               # require_gas_threshold=False 또는 /gas/scd30/thresholds 수신 완료
│    └── [A] WaitForBaseline               # /cmd_vel=0 유지, RUNNING
└── [ReactiveFallback] MissionSelector     # 우선순위: 1순위(GAS) > 2순위(GAUGE) > 3순위(MAPPING/PATROL)
     ├── [MemorySequence] 1순위: GasResponsePipeline
     │    ├── (C) IsGasTriggered           # (SCD30 CO2 >= stop_th 또는 /gas/detected) AND 쿨다운 반경 외
     │    ├── [A] ConfirmGasLeak           # SCD30 정지 히스테리시스 확인 (외부 /gas/detected는 즉시 통과)
     │    ├── [A] TrackGasSourceNode       # /track_gas_source Action (서버 없으면 /gas/trace_done 대기)
     │    ├── [A] Trigger3DScanNode        # (옵션) /start_scan Service → /scan_status done 대기
     │    └── [A] ResolveAndResetGasNode   # 쿨다운 등록 + /gas/reset_tracker 호출 (+ 옵션 후진/최종정지)
     ├── [MemorySequence] 2순위: GaugeInspectionPipeline
     │    ├── (C) IsGaugeInspectionNeeded  # 신규 계기판 발견(즉시점검) 또는 정기점검 주기(300s) 도래
     │    ├── [A] MoveToGaugePoseNode      # 즉시점검은 생략 / 정기점검은 navigate_to_pose Action 이동
     │    └── [A] InspectGaugeNode         # 정지 → /patrol/inspect_zone 발행 → /gauge/inspect_done 대기
     └── [A] ExplorePatrolNode             # 3순위: /explore_patrol Action (없으면 Nav2 내장 프론티어/순찰 폴백)

호환 대상:
- 실기체: navigation_action_server + gas_tracker_action_server + scd30_* + limo_gauge_demo_2.py (+ auto_scan_node.py)
- 1인 리허설: mock_team_tester_2.py + limo_gauge_demo_2.py
"""
from enum import Enum
import json
import math
import os
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Bool, Float32MultiArray, Int32, String, UInt16
from std_srvs.srv import Trigger

try:
    from limo_gas_interfaces.action import ExplorePatrol, TrackGasSource
except ImportError:
    ExplorePatrol = None
    TrackGasSource = None

try:
    from nav2_msgs.action import NavigateToPose
except ImportError:
    NavigateToPose = None

try:
    import tf2_ros
except ImportError:
    tf2_ros = None

DEFAULT_WAYPOINT_FILE = os.path.expanduser('~/gauge_waypoints.json')


# ======================================================================
# 1. 경량 Behavior Tree 엔진 (외부 py_trees 의존성 없음)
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
    """메모리 시퀀스(->): RUNNING 중인 자식 인덱스를 기억해 도중 조건 변동으로 취소되지 않게 유지."""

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
# 2. 0순위: 기준선 대기 게이트
# ======================================================================
class IsBaselineReady(BTNode):
    def __init__(self, ctx):
        super().__init__('IsBaselineReady')
        self.ctx = ctx

    def tick(self) -> Status:
        if not self.ctx.require_gas_threshold or self.ctx.baseline_ready or self.ctx.external_gas_detected:
            return Status.SUCCESS
        return Status.FAILURE


class WaitForBaseline(BTNode):
    def __init__(self, ctx):
        super().__init__('WaitForBaseline')
        self.ctx = ctx

    def tick(self) -> Status:
        self.ctx.set_mission_state('WAIT_BASELINE', 'WAIT_BASELINE')
        self.ctx.publish_mapping_enable(False)
        self.ctx.cmd_pub.publish(Twist())
        return Status.RUNNING


# ======================================================================
# 3. 1순위: 가스 탐지 · 확인 · 역추적 · (3D 스캔) · 후처리
# ======================================================================
class IsGasTriggered(BTNode):
    """SCD30 CO2 임계 초과 또는 외부 /gas/detected=True 수신 시(쿨다운 반경 외) SUCCESS."""

    def __init__(self, ctx):
        super().__init__('IsGasTriggered')
        self.ctx = ctx

    def tick(self) -> Status:
        if self.ctx.stop_after_gas_found and self.ctx.gas_mission_completed_once:
            return Status.FAILURE

        now = time.monotonic()
        self.ctx.prune_gas_cooldown(now)

        # 외부/Mock 트리거 (/gas/detected) 우선 확인
        if self.ctx.external_gas_detected:
            if self.ctx.is_in_gas_cooldown():
                self.ctx.external_gas_detected = False
                return Status.FAILURE
            self.ctx.gas_trigger_source = 'external'
            self.ctx.first_hit_time = now
            return Status.SUCCESS

        # 실기체 SCD30 임계값 비교
        if not self.ctx.baseline_ready or self.ctx.stop_threshold is None:
            return Status.FAILURE
        if self.ctx.latest_co2 is None or self.ctx.latest_co2 < self.ctx.stop_threshold:
            return Status.FAILURE
        if self.ctx.is_in_gas_cooldown():
            return Status.FAILURE

        self.ctx.gas_trigger_source = 'scd30'
        self.ctx.first_hit_time = now
        return Status.SUCCESS


class ConfirmGasLeak(BTNode):
    """SCD30은 정지 히스테리시스(연속 2회)로 오감지 배제, 외부 /gas/detected는 즉시 통과."""

    def __init__(self, ctx):
        super().__init__('ConfirmGasLeak')
        self.ctx = ctx
        self.active = False
        self.last_seq = -1
        self.high_count = 0
        self.low_count = 0

    def tick(self) -> Status:
        self.ctx.set_mission_state('GAS', 'GAS:CONFIRMING')
        self.ctx.publish_mapping_enable(False)
        self.ctx.cmd_pub.publish(Twist())

        if self.ctx.gas_trigger_source == 'external':
            self.active = False
            self.ctx.get_logger().warning('>>> [1순위 선점] 외부 /gas/detected 수신 -> 즉시 가스 역추적 진입 <<<')
            return Status.SUCCESS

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
                self.ctx.get_logger().info('[BT ConfirmGasLeak] 해제 임계값 이하 복귀 -> 오감지 판정, 하위 임무 복귀')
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
    """실기체 /track_gas_source Action 실행, 서버 미구동(Mock 리허설) 시 /gas/trace_done 대기."""

    def __init__(self, ctx):
        super().__init__('TrackGasSourceNode')
        self.ctx = ctx
        self.state = 'IDLE'  # IDLE | SENDING | RUNNING_ACTION | RUNNING_EXTERNAL | DONE
        self.goal_handle = None
        self.result_status = None
        self.result_msg = None
        self.start_time = 0.0

    def tick(self) -> Status:
        self.ctx.set_mission_state('GAS', self.ctx.detail_state if self.ctx.detail_state.startswith('GAS:') else 'GAS:TRACKING')
        self.ctx.publish_mapping_enable(False)

        if self.state == 'IDLE':
            self.start_time = time.monotonic()
            self.ctx.external_gas_trace_done = False
            self.ctx.pub_gas_enable.publish(Bool(data=True))

            has_action_server = (
                self.ctx.gas_action_client is not None
                and self.ctx.gas_action_client.wait_for_server(timeout_sec=0.15)
            )
            if has_action_server:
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

            # /track_gas_source 서버가 없으면 외부/Mock 가스 신호(/gas/trace_done) 대기 모드로 동작
            if self.ctx.gas_trigger_source == 'external':
                self.state = 'RUNNING_EXTERNAL'
                self.ctx.get_logger().info(
                    f'[BT TrackGasSource] 외부/Mock 가스 역추적 대기 (/gas/trace_done, 타임아웃 {self.ctx.external_gas_timeout_sec:.0f}s)'
                )
                return Status.RUNNING

            self.ctx.get_logger().warning('/track_gas_source Action 서버 대기 중...')
            return Status.RUNNING

        if self.state in ('SENDING', 'RUNNING_ACTION'):
            return Status.RUNNING

        if self.state == 'RUNNING_EXTERNAL':
            elapsed = time.monotonic() - self.start_time
            if self.ctx.external_gas_trace_done or elapsed >= self.ctx.external_gas_timeout_sec:
                reason = 'external_trace_done' if self.ctx.external_gas_trace_done else 'external_gas_timeout'
                self.ctx.get_logger().info(f'[BT TrackGasSource] 외부/Mock 가스 역추적 종료 ({reason})')
                self.ctx.pub_gas_enable.publish(Bool(data=False))
                self.state = 'IDLE'
                return Status.SUCCESS
            return Status.RUNNING

        # DONE (Action 완료)
        self.ctx.pub_gas_enable.publish(Bool(data=False))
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
        if not ok:
            # 비정상 종료 시 같은 자리에서 무한 재진입하지 않도록 플래그 초기화 및 쿨다운 등록
            self.ctx.external_gas_detected = False
            self.ctx.register_gas_cooldown_here()
            return Status.FAILURE
        return Status.SUCCESS

    def _feedback_cb(self, fb_msg):
        fb = fb_msg.feedback
        self.ctx.set_mission_state('GAS', f'GAS:{fb.current_fsm_state}({fb.current_measurement_idx})')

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
        self.state = 'RUNNING_ACTION'
        gh.get_result_async().add_done_callback(self._result_cb)

    def _result_cb(self, future):
        wrapped = future.result()
        self.result_status = wrapped.status
        self.result_msg = wrapped.result
        self.state = 'DONE'

    def halt(self):
        if self.state != 'IDLE':
            self.ctx.pub_gas_enable.publish(Bool(data=False))
        if self.goal_handle is not None:
            try:
                self.goal_handle.cancel_goal_async()
            except Exception:
                pass
            self.goal_handle = None
        self.state = 'IDLE'


class Trigger3DScanNode(BTNode):
    """(옵션) 탐지 완료 후 /start_scan Service 호출 및 /scan_status done 대기."""

    def __init__(self, ctx):
        super().__init__('Trigger3DScanNode')
        self.ctx = ctx
        self.state = 'IDLE'
        self.start_time = 0.0

    def tick(self) -> Status:
        if not self.ctx.enable_3d_scan:
            return Status.SUCCESS

        self.ctx.set_mission_state('GAS', 'SCANNING_3D')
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
    """(옵션 안전 후진) -> 쿨다운 좌표 등록 -> /gas/reset_tracker 호출 -> 하위 임무 복귀(또는 최종 정지)."""

    def __init__(self, ctx):
        super().__init__('ResolveAndResetGasNode')
        self.ctx = ctx
        self.phase = 'IDLE'  # IDLE | RETREATING | RESETTING | DONE
        self.retreat_start = 0.0

    def tick(self) -> Status:
        self.ctx.set_mission_state('GAS', 'GAS:RESOLVING')

        if self.phase == 'IDLE':
            # 3D 스캔이 꺼져 있고 gas_retreat_sec > 0 일 때만 잔류 가스 이탈 후진 수행
            if not self.ctx.enable_3d_scan and self.ctx.gas_retreat_sec > 0.0:
                self.phase = 'RETREATING'
                self.retreat_start = time.monotonic()
                self.ctx.get_logger().info(f'[1순위 후처리] {self.ctx.gas_retreat_sec:.1f}초 안전 후진 수행...')
                return Status.RUNNING
            return self._begin_reset()

        if self.phase == 'RETREATING':
            if (time.monotonic() - self.retreat_start) < self.ctx.gas_retreat_sec:
                tw = Twist()
                tw.linear.x = -0.12
                self.ctx.cmd_pub.publish(tw)
                return Status.RUNNING
            self.ctx.cmd_pub.publish(Twist())
            return self._begin_reset()

        if self.phase == 'RESETTING':
            return Status.RUNNING

        # DONE
        self.phase = 'IDLE'
        return Status.SUCCESS

    def _begin_reset(self) -> Status:
        self.ctx.gas_mission_completed_once = True
        self.ctx.external_gas_detected = False
        self.ctx.external_gas_trace_done = False
        self.ctx.register_gas_cooldown_here()

        if self.ctx.stop_after_gas_found:
            self.ctx.set_mission_state('GAS', 'MISSION_COMPLETE_STOPPED')
            self.ctx.cmd_pub.publish(Twist())
            self.ctx.get_logger().warning('>>> [BT] 가스 탐지 및 후처리 완료! stop_after_gas_found=True로 최종 정지 <<<')
            self.phase = 'IDLE'
            return Status.SUCCESS

        if self.ctx.reset_gas_client.wait_for_service(timeout_sec=0.1):
            self.phase = 'RESETTING'
            fut = self.ctx.reset_gas_client.call_async(Trigger.Request())
            fut.add_done_callback(self._done_cb)
            return Status.RUNNING

        self.ctx.get_logger().info(
            f'[1순위 종료] {self.ctx.gas_cooldown_sec:.0f}초 쿨다운 등록 완료 -> 계기판/탐색 자동 복귀'
        )
        self.phase = 'IDLE'
        return Status.SUCCESS

    def _done_cb(self, _future):
        self.ctx.get_logger().info(
            f'[1순위 종료] 트래커 리셋 및 {self.ctx.gas_cooldown_sec:.0f}초 쿨다운 등록 완료 -> 하위 임무 복귀'
        )
        self.phase = 'DONE'

    def halt(self):
        if self.phase == 'RETREATING':
            self.ctx.cmd_pub.publish(Twist())
        self.phase = 'IDLE'


# ======================================================================
# 4. 2순위: 계기판 발견 즉시 1차 점검 & 5분 주기 정기점검 (limo_gauge_demo V3 연동)
# ======================================================================
class IsGaugeInspectionNeeded(BTNode):
    """신규 계기판 발견(즉시점검) 또는 정기점검 주기 도래 여부를 평가."""

    def __init__(self, ctx):
        super().__init__('IsGaugeInspectionNeeded')
        self.ctx = ctx

    def tick(self) -> Status:
        if not self.ctx.enable_gauge_inspection:
            return Status.FAILURE
        if self.ctx.stop_after_gas_found and self.ctx.gas_mission_completed_once:
            return Status.FAILURE

        # (a) 매핑/순찰 중 신규 계기판 발견 -> 그 자리에서 즉시 1차 점검
        if self.ctx.pending_immediate_gauge_zone is not None:
            zid = self.ctx.pending_immediate_gauge_zone
            if zid in self.ctx.gauges:
                self.ctx.active_gauge_zone = zid
                self.ctx.active_gauge_is_immediate = True
                return Status.SUCCESS
            self.ctx.pending_immediate_gauge_zone = None

        # (b) 등록된 계기판 중 정기점검 주기(기본 300초) 도래 확인 (체크포인트 유지)
        due_zone = self.ctx.get_due_gauge_zone()
        if due_zone is not None:
            self.ctx.active_gauge_zone = due_zone
            self.ctx.active_gauge_is_immediate = False
            return Status.SUCCESS

        return Status.FAILURE


class MoveToGaugePoseNode(BTNode):
    """즉시점검은 이동 생략, 정기점검은 저장된 계기판 Pose로 navigate_to_pose Action 이동."""

    def __init__(self, ctx):
        super().__init__('MoveToGaugePoseNode')
        self.ctx = ctx
        self.state = 'IDLE'  # IDLE | SENDING | MOVING | DONE
        self.goal_handle = None
        self.nav_succeeded = False

    def tick(self) -> Status:
        zid = self.ctx.active_gauge_zone
        if zid is None or zid not in self.ctx.gauges:
            return Status.FAILURE

        self.ctx.set_mission_state('GAUGE', f'GAUGE:MOVING(#{zid})')
        self.ctx.publish_mapping_enable(False)

        # 신규 발견 직후에는 이미 계기판 정면에 있으므로 즉시 정지 후 판독 단계로 전환
        if self.ctx.active_gauge_is_immediate:
            self.ctx.cmd_pub.publish(Twist())
            return Status.SUCCESS

        if self.state == 'IDLE':
            if self.ctx.nav2_client is None or not self.ctx.nav2_client.wait_for_server(timeout_sec=0.3):
                self.ctx.get_logger().warning(
                    f'[2순위 GAUGE] navigate_to_pose 서버가 없어 Zone #{zid} 정기점검 이동을 다음 주기로 연기합니다.'
                )
                self.ctx.gauges[zid]['last_inspected'] = time.time()
                self.ctx.save_waypoints()
                self.ctx.active_gauge_zone = None
                return Status.FAILURE

            g = self.ctx.gauges[zid]
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = self.ctx.map_frame
            goal.pose.header.stamp = self.ctx.get_clock().now().to_msg()
            goal.pose.pose.position.x = float(g['x'])
            goal.pose.pose.position.y = float(g['y'])
            goal.pose.pose.orientation.z = float(g['qz'])
            goal.pose.pose.orientation.w = float(g['qw'])

            self.ctx.get_logger().info(
                f'>>> [2순위 선점] Zone #{zid} 정기점검 주기 도래! ({g["x"]:.2f}, {g["y"]:.2f}) 이동 개시 <<<'
            )
            self.state = 'SENDING'
            self.nav_succeeded = False
            fut = self.ctx.nav2_client.send_goal_async(goal)
            fut.add_done_callback(self._goal_response_cb)
            return Status.RUNNING

        if self.state in ('SENDING', 'MOVING'):
            return Status.RUNNING

        # DONE
        ok = self.nav_succeeded
        self.state = 'IDLE'
        self.goal_handle = None
        if ok:
            self.ctx.get_logger().info(f'[2순위 GAUGE] Zone #{zid} 도착 완료 -> 비전 정밀 판독 진입')
            return Status.SUCCESS

        self.ctx.get_logger().warning(f'[2순위 GAUGE] Zone #{zid} 주행 실패 -> 다음 주기로 연기')
        self.ctx.gauges[zid]['last_inspected'] = time.time()
        self.ctx.save_waypoints()
        self.ctx.active_gauge_zone = None
        return Status.FAILURE

    def _goal_response_cb(self, future):
        gh = future.result()
        if not gh.accepted:
            self.nav_succeeded = False
            self.state = 'DONE'
            return
        if self.state == 'IDLE':
            gh.cancel_goal_async()
            return
        self.goal_handle = gh
        self.state = 'MOVING'
        gh.get_result_async().add_done_callback(self._result_cb)

    def _result_cb(self, future):
        status = future.result().status
        self.nav_succeeded = (status == GoalStatus.STATUS_SUCCEEDED)
        self.state = 'DONE'

    def halt(self):
        if self.state != 'IDLE':
            self.ctx.get_logger().warning('[BT MoveToGaugePoseNode] 1순위 가스 선점 -> 계기판 이동 취소 (체크포인트 유지)')
        if self.goal_handle is not None:
            try:
                self.goal_handle.cancel_goal_async()
            except Exception:
                pass
            self.goal_handle = None
        # 1순위 가스에 의해 선점되면 즉시점검 플래그를 해제해, 복귀 시 저장 좌표로 다시 이동하도록 보장
        self.ctx.pending_immediate_gauge_zone = None
        self.ctx.active_gauge_is_immediate = False
        self.state = 'IDLE'


class InspectGaugeNode(BTNode):
    """/patrol/inspect_zone 발행 후 limo_gauge_demo_2.py의 /gauge/inspect_done 응답 대기."""

    def __init__(self, ctx):
        super().__init__('InspectGaugeNode')
        self.ctx = ctx
        self.active = False
        self.start_time = 0.0

    def tick(self) -> Status:
        zid = self.ctx.active_gauge_zone
        if zid is None or zid not in self.ctx.gauges:
            self.active = False
            return Status.FAILURE

        self.ctx.set_mission_state('GAUGE', f'GAUGE:INSPECTING(#{zid})')
        self.ctx.publish_mapping_enable(False)
        self.ctx.cmd_pub.publish(Twist())

        if not self.active:
            self.active = True
            self.start_time = time.monotonic()
            self.ctx.gauge_inspect_done_flag = False
            self.ctx.pub_inspect_zone.publish(Int32(data=int(zid)))
            self.ctx.get_logger().info(
                f'[2순위 GAUGE] Zone #{zid} 비전 판독 트리거 발행 (/patrol/inspect_zone={zid})'
            )
            return Status.RUNNING

        elapsed = time.monotonic() - self.start_time
        if self.ctx.gauge_inspect_done_flag or elapsed >= self.ctx.gauge_inspect_timeout_sec:
            done_ok = self.ctx.gauge_inspect_done_flag
            reason = '판독 및 플랫폼 전송 완료' if done_ok else f'타임아웃({self.ctx.gauge_inspect_timeout_sec:.0f}s 스킵)'
            self.ctx.get_logger().info(f'[2순위 완료] Zone #{zid} {reason} -> 3순위 탐색 복귀')
            self.ctx.gauges[zid]['last_inspected'] = time.time()
            self.ctx.save_waypoints()
            self.ctx.pending_immediate_gauge_zone = None
            self.ctx.active_gauge_zone = None
            self.ctx.active_gauge_is_immediate = False
            self.ctx.gauge_inspect_done_flag = False
            self.active = False
            return Status.SUCCESS

        return Status.RUNNING

    def halt(self):
        if self.active:
            self.ctx.get_logger().warning('[BT InspectGaugeNode] 1순위 가스 선점 -> 판독 일시 중단 (체크포인트 유지)')
        self.active = False
        self.ctx.gauge_inspect_done_flag = False
        self.ctx.pending_immediate_gauge_zone = None
        self.ctx.active_gauge_is_immediate = False


# ======================================================================
# 5. 3순위: 자율 탐색 · 순찰 (/explore_patrol 우선, 없으면 Nav2 프론티어/순찰 폴백)
# ======================================================================
class ExplorePatrolNode(BTNode):
    """실기체는 /explore_patrol Action, 1인 리허설(mock_team_tester_2)은 Nav2 프론티어/순찰 폴백."""

    def __init__(self, ctx):
        super().__init__('ExplorePatrolNode')
        self.ctx = ctx
        self.backend = 'NONE'        # NONE | EXPLORE_ACTION | NAV2_FALLBACK
        self.state = 'IDLE'          # IDLE | SENDING | RUNNING
        self.goal_handle = None
        self.nav_mode = 'MAPPING'    # MAPPING | PATROL
        self.failed_frontiers = []
        self.no_frontier_streak = 0
        self.patrol_points = []
        self.patrol_idx = 0
        self.last_nav2_result = 'IDLE'  # IDLE | SUCCEEDED | FAILED

    def tick(self) -> Status:
        if self.ctx.stop_after_gas_found and self.ctx.gas_mission_completed_once:
            self.ctx.set_mission_state('GAS', 'MISSION_COMPLETE_STOPPED')
            self.ctx.publish_mapping_enable(False)
            self.ctx.cmd_pub.publish(Twist())
            return Status.RUNNING

        # 1) 커스텀 /explore_patrol Action 서버가 활성화되어 있으면 우선 사용
        if self.backend == 'NONE':
            if (self.ctx.nav_action_client is not None
                    and self.ctx.nav_action_client.wait_for_server(timeout_sec=0.1)):
                self.backend = 'EXPLORE_ACTION'
            elif (self.ctx.allow_nav2_fallback_explore
                  and self.ctx.nav2_client is not None
                  and self.ctx.nav2_client.wait_for_server(timeout_sec=0.1)):
                self.backend = 'NAV2_FALLBACK'
                self.ctx.get_logger().info(
                    '[BT ExplorePatrolNode] /explore_patrol 미감지 -> Nav2 프론티어/순찰 폴백 모드(Mock/Nav2 호환) 진입'
                )
            else:
                self.ctx.set_mission_state('IDLE', 'WAIT_NAV_SERVER')
                return Status.RUNNING

        if self.backend == 'EXPLORE_ACTION':
            return self._tick_explore_action()
        return self._tick_nav2_fallback()

    def _tick_explore_action(self) -> Status:
        self.ctx.publish_mapping_enable(self.nav_mode == 'MAPPING')
        if self.state == 'IDLE':
            goal = ExplorePatrol.Goal()
            goal.mode = 'auto'
            self.state = 'SENDING'
            self.ctx.set_mission_state(self.nav_mode, f'NAV:{self.nav_mode}')
            fut = self.ctx.nav_action_client.send_goal_async(goal, feedback_callback=self._explore_fb_cb)
            fut.add_done_callback(self._explore_resp_cb)
            return Status.RUNNING
        self.ctx.set_mission_state(self.nav_mode, self.ctx.detail_state)
        return Status.RUNNING

    def _explore_fb_cb(self, fb_msg):
        fb = fb_msg.feedback
        self.nav_mode = 'PATROL' if fb.current_phase == 'PATROL_GPR' else 'MAPPING'
        self.ctx.set_mission_state(self.nav_mode, f'NAV:{fb.current_phase}(C{fb.patrol_cycle})')

    def _explore_resp_cb(self, future):
        gh = future.result()
        if not gh.accepted:
            self.state = 'IDLE'
            return
        if self.state == 'IDLE':
            gh.cancel_goal_async()
            return
        self.goal_handle = gh
        self.state = 'RUNNING'
        gh.get_result_async().add_done_callback(self._explore_res_cb)

    def _explore_res_cb(self, _future):
        self.goal_handle = None
        self.state = 'IDLE'

    # --- Nav2 / mock_team_tester_2.py 폴백 프론티어·순찰 ---
    def _tick_nav2_fallback(self) -> Status:
        self.ctx.set_mission_state(self.nav_mode, f'NAV2:{self.nav_mode}')
        self.ctx.publish_mapping_enable(self.nav_mode == 'MAPPING')

        if self.state in ('SENDING', 'RUNNING'):
            return Status.RUNNING

        if self.last_nav2_result == 'FAILED':
            pose = self.ctx.get_robot_pose()
            if pose is not None:
                self.failed_frontiers.append((pose[0], pose[1]))
            self.last_nav2_result = 'IDLE'

        if self.nav_mode == 'PATROL':
            if not self.patrol_points:
                self.patrol_points = self.ctx.generate_fallback_patrol_points()
            if self.patrol_points:
                tx, ty = self.patrol_points[self.patrol_idx % len(self.patrol_points)]
                self.patrol_idx += 1
                self.ctx.get_logger().info(f'[3순위 상시순찰] 사각지대 포인트 이동 -> ({tx:.2f}, {ty:.2f})')
                self._send_nav2_goal(tx, ty)
            return Status.RUNNING

        target = self.ctx.find_fallback_frontier(self.failed_frontiers)
        if target is not None:
            self.no_frontier_streak = 0
            self.ctx.get_logger().info(f'[3순위 매핑] 다음 프론티어 이동 -> ({target[0]:.2f}, {target[1]:.2f})')
            self._send_nav2_goal(target[0], target[1])
        elif self.ctx.latest_map is not None:
            self.no_frontier_streak += 1
            if self.no_frontier_streak >= 10:
                self.patrol_points = self.ctx.generate_fallback_patrol_points()
                self.nav_mode = 'PATROL'
                self.ctx.get_logger().info(
                    f'>>> [매핑 100% 완료] 상시 순찰(PATROL) 모드 자동 전환 (순찰점 {len(self.patrol_points)}곳) <<<'
                )
        return Status.RUNNING

    def _send_nav2_goal(self, x, y):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self.ctx.map_frame
        goal.pose.header.stamp = self.ctx.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.w = 1.0
        self.state = 'SENDING'
        fut = self.ctx.nav2_client.send_goal_async(goal)
        fut.add_done_callback(self._nav2_resp_cb)

    def _nav2_resp_cb(self, future):
        gh = future.result()
        if not gh.accepted:
            self.last_nav2_result = 'FAILED'
            self.state = 'IDLE'
            return
        if self.state == 'IDLE':
            gh.cancel_goal_async()
            return
        self.goal_handle = gh
        self.state = 'RUNNING'
        gh.get_result_async().add_done_callback(self._nav2_res_cb)

    def _nav2_res_cb(self, future):
        status = future.result().status
        self.last_nav2_result = 'SUCCEEDED' if status == GoalStatus.STATUS_SUCCEEDED else 'FAILED'
        self.goal_handle = None
        self.state = 'IDLE'

    def halt(self):
        if self.state != 'IDLE':
            self.ctx.get_logger().warning('[BT ExplorePatrolNode] 상위 임무 선점 -> 탐색/순찰 즉시 취소!')
        self.ctx.publish_mapping_enable(False)
        if self.goal_handle is not None:
            try:
                self.goal_handle.cancel_goal_async()
            except Exception:
                pass
            self.goal_handle = None
        if self.backend == 'NAV2_FALLBACK':
            self.ctx.cancel_all_nav2_goals()
        self.state = 'IDLE'


# ======================================================================
# 6. ROS 2 통합 Behavior Tree Coordinator Node
# ======================================================================
class MissionBTNode(Node):
    """5Hz Behavior Tree로 1순위(가스) > 2순위(계기판 점검) > 3순위(탐색/순찰)을 통합 조율."""

    def __init__(self):
        super().__init__('mission_bt_node')
        self.cb_group = ReentrantCallbackGroup()

        # 공통 · 가스 · 3D 스캔 파라미터
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('robot_base_frame', 'base_link')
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
        self.declare_parameter('external_gas_timeout_sec', 30.0)
        self.declare_parameter('gas_retreat_sec', 0.0)
        self.declare_parameter('enable_3d_scan', False)
        self.declare_parameter('stop_after_gas_found', False)

        # 2순위 계기판 비전 점검(limo_gauge_demo_2.py) 파라미터
        self.declare_parameter('enable_gauge_inspection', True)
        self.declare_parameter('gauge_inspect_interval_sec', 300.0)
        self.declare_parameter('gauge_inspect_timeout_sec', 12.0)
        self.declare_parameter('gauge_max_zones', 3)
        self.declare_parameter('gauge_min_separation_m', 1.0)
        self.declare_parameter('gauge_waypoint_file', DEFAULT_WAYPOINT_FILE)

        # 3순위 Nav2/Mock 폴백 파라미터
        self.declare_parameter('allow_nav2_fallback_explore', True)
        self.declare_parameter('map_free_max_value', 45)

        self.map_frame = str(self.get_parameter('map_frame').value).lstrip('/')
        self.robot_base_frame = str(self.get_parameter('robot_base_frame').value).lstrip('/')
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
        self.external_gas_timeout_sec = float(self.get_parameter('external_gas_timeout_sec').value)
        self.gas_retreat_sec = float(self.get_parameter('gas_retreat_sec').value)
        self.enable_3d_scan = bool(self.get_parameter('enable_3d_scan').value)
        self.stop_after_gas_found = bool(self.get_parameter('stop_after_gas_found').value)

        self.enable_gauge_inspection = bool(self.get_parameter('enable_gauge_inspection').value)
        self.gauge_inspect_interval_sec = float(self.get_parameter('gauge_inspect_interval_sec').value)
        self.gauge_inspect_timeout_sec = float(self.get_parameter('gauge_inspect_timeout_sec').value)
        self.gauge_max_zones = int(self.get_parameter('gauge_max_zones').value)
        self.gauge_min_separation_m = float(self.get_parameter('gauge_min_separation_m').value)
        self.waypoint_file = os.path.expanduser(str(self.get_parameter('gauge_waypoint_file').value))

        self.allow_nav2_fallback_explore = bool(self.get_parameter('allow_nav2_fallback_explore').value)
        self.map_free_max_value = int(self.get_parameter('map_free_max_value').value)

        # TF2 버퍼 (map -> base_link 조회: mock_team_tester_2 및 SLAM 공용)
        self.tf_buffer = tf2_ros.Buffer() if tf2_ros is not None else None
        self.tf_listener = (
            tf2_ros.TransformListener(self.tf_buffer, self)
            if self.tf_buffer is not None else None
        )

        # Blackboard 공유 상태
        self.baseline_ready = False
        self.baseline_ppm = None
        self.stop_threshold = None
        self.release_threshold = None
        self.latest_co2 = None
        self.co2_seq = 0

        self.odom_pose = None  # (x, y, qz, qw)
        self.latest_map = None

        self.gas_trigger_source = 'scd30'
        self.external_gas_detected = False
        self.external_gas_trace_done = False
        self.first_hit_time = 0.0
        self.resolved_gas_spots = []
        self.gas_mission_completed_once = False
        self.last_peak_co2 = 0.0
        self.last_source_pose = None
        self.latest_scan_status = ''

        # 계기판(Gauge) Blackboard 상태
        self.gauges = {}
        self.pending_immediate_gauge_zone = None
        self.active_gauge_zone = None
        self.active_gauge_is_immediate = False
        self.gauge_inspect_done_flag = False
        self.last_gauge_danger = False

        self.mission_state = 'IDLE'
        self.detail_state = 'INIT'

        # ROS 2 Subscribers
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
        self.create_subscription(OccupancyGrid, '/map', self.map_cb, 10, callback_group=self.cb_group)
        self.create_subscription(String, '/scan_status', self.scan_status_cb, 10, callback_group=self.cb_group)

        # 외부/Mock 가스 신호 및 계기판 비전 노드(limo_gauge_demo_2.py) 연동 구독
        self.create_subscription(Bool, '/gas/detected', self.cb_gas_detected, 10, callback_group=self.cb_group)
        self.create_subscription(Bool, '/gas/trace_done', self.cb_gas_trace_done, 10, callback_group=self.cb_group)
        self.create_subscription(Bool, '/gauge/passive_detected', self.cb_gauge_passive, 10, callback_group=self.cb_group)
        self.create_subscription(Bool, '/gauge/inspect_done', self.cb_gauge_done, 10, callback_group=self.cb_group)
        self.create_subscription(Bool, '/gauge/danger_alert', self.cb_gauge_danger, 10, callback_group=self.cb_group)

        # ROS 2 Publishers (limo_gauge_demo_2.py 웹 대시보드 & mock_team_tester_2.py 완전 호환)
        self.cmd_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.state_pub = self.create_publisher(String, '/mission/state', 10)
        self.detail_state_pub = self.create_publisher(String, '/mission/bt_state', 10)
        self.pub_waypoints_json = self.create_publisher(String, '/mission/waypoints_json', 10)
        self.pub_gas_enable = self.create_publisher(Bool, '/mission/gas_trace_enable', 10)
        self.pub_mapping_enable = self.create_publisher(Bool, '/mission/mapping_enable', 10)
        self.pub_inspect_zone = self.create_publisher(Int32, '/patrol/inspect_zone', 10)

        # Action Clients & Service Clients
        self.nav_action_client = (
            ActionClient(self, ExplorePatrol, '/explore_patrol', callback_group=self.cb_group)
            if ExplorePatrol is not None else None
        )
        self.gas_action_client = (
            ActionClient(self, TrackGasSource, '/track_gas_source', callback_group=self.cb_group)
            if TrackGasSource is not None else None
        )
        self.nav2_client = (
            ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=self.cb_group)
            if NavigateToPose is not None else None
        )
        self.cancel_all_nav2_client = self.create_client(
            CancelGoal, '/navigate_to_pose/_action/cancel_goal', callback_group=self.cb_group
        )
        self.reset_gas_client = self.create_client(Trigger, '/gas/reset_tracker', callback_group=self.cb_group)
        self.scan_srv_client = self.create_client(Trigger, '/start_scan', callback_group=self.cb_group)

        self._load_waypoints()

        # Behavior Tree 조립 (1순위 가스 > 2순위 계기판 > 3순위 탐색/순찰)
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
                MemorySequence('GaugeInspectionPipeline', [
                    IsGaugeInspectionNeeded(self),
                    MoveToGaugePoseNode(self),
                    InspectGaugeNode(self),
                ]),
                ExplorePatrolNode(self),
            ]),
        ])

        self.create_timer(0.2, self.tick_tree, callback_group=self.cb_group)
        self.create_timer(2.0, self.broadcast_waypoints, callback_group=self.cb_group)

        self.get_logger().info('==========================================================')
        self.get_logger().info(' [MissionBTNode 통합판] 1순위 GAS > 2순위 GAUGE > 3순위 NAV')
        self.get_logger().info(
            f' 계기판 점검: {self.enable_gauge_inspection} (주기 {self.gauge_inspect_interval_sec:.0f}s) | '
            f'3D 스캔: {self.enable_3d_scan} | 임계대기: {self.require_gas_threshold}'
        )
        self.get_logger().info('==========================================================')

    # ------------------------------------------------------------------
    # 상태 · 자세 · 쿨다운 · 웨이포인트 헬퍼
    # ------------------------------------------------------------------
    def set_mission_state(self, web_badge_state: str, detail_str: str):
        if web_badge_state != self.mission_state or detail_str != self.detail_state:
            self.get_logger().info(f'[BT 상태] {web_badge_state} ({detail_str})')
        self.mission_state = web_badge_state
        self.detail_state = detail_str
        self.state_pub.publish(String(data=self.mission_state))
        self.detail_state_pub.publish(String(data=self.detail_state))

    def publish_mapping_enable(self, enabled: bool):
        self.pub_mapping_enable.publish(Bool(data=bool(enabled)))

    def get_robot_pose(self):
        """TF(map -> base_link)를 최우선 조회하고, 불가 시 /odom 자세로 대체한다."""
        if self.tf_buffer is not None:
            try:
                t = self.tf_buffer.lookup_transform(self.map_frame, self.robot_base_frame, Time())
                return (
                    float(t.transform.translation.x),
                    float(t.transform.translation.y),
                    float(t.transform.rotation.z),
                    float(t.transform.rotation.w),
                )
            except Exception:
                pass
        return self.odom_pose

    def prune_gas_cooldown(self, now_mono=None):
        now = time.monotonic() if now_mono is None else now_mono
        self.resolved_gas_spots = [
            (rx, ry, ts) for (rx, ry, ts) in self.resolved_gas_spots
            if (now - ts) < self.gas_cooldown_sec
        ]

    def is_in_gas_cooldown(self) -> bool:
        pose = self.get_robot_pose()
        if pose is None:
            return False
        for rx, ry, _ in self.resolved_gas_spots:
            if math.hypot(pose[0] - rx, pose[1] - ry) < self.gas_cooldown_radius:
                return True
        return False

    def register_gas_cooldown_here(self):
        pose = self.get_robot_pose()
        if pose is not None:
            self.resolved_gas_spots.append((pose[0], pose[1], time.monotonic()))

    def get_due_gauge_zone(self):
        now = time.time()
        due_list = [
            (zid, now - float(g.get('last_inspected', 0.0)))
            for zid, g in self.gauges.items()
            if (now - float(g.get('last_inspected', 0.0))) >= self.gauge_inspect_interval_sec
        ]
        if not due_list:
            return None
        due_list.sort(key=lambda item: item[1], reverse=True)
        return due_list[0][0]

    def save_waypoints(self):
        try:
            with open(self.waypoint_file, 'w', encoding='utf-8') as f:
                json.dump(self.gauges, f, indent=2, ensure_ascii=False)
            self.broadcast_waypoints()
        except Exception as exc:
            self.get_logger().error(f'계기판 웨이포인트 저장 실패: {exc}')

    def _load_waypoints(self):
        if os.path.exists(self.waypoint_file):
            try:
                with open(self.waypoint_file, 'r', encoding='utf-8') as f:
                    raw = json.load(f)
                    self.gauges = {int(k): v for k, v in raw.items()}
                self.get_logger().info(f'기존 계기판 좌표 {len(self.gauges)}개 로드 완료 ({self.waypoint_file})')
            except Exception as exc:
                self.get_logger().warning(f'기존 계기판 좌표 로드 실패(무시): {exc}')

    def broadcast_waypoints(self):
        msg = String()
        msg.data = json.dumps({str(k): v for k, v in self.gauges.items()}, ensure_ascii=False)
        self.pub_waypoints_json.publish(msg)

    def cancel_all_nav2_goals(self):
        try:
            if self.cancel_all_nav2_client.service_is_ready():
                self.cancel_all_nav2_client.call_async(CancelGoal.Request())
        except Exception:
            pass

    # ------------------------------------------------------------------
    # Nav2 폴백용 경량 프론티어/순찰 좌표 생성 (pure NumPy, cv2 불필요)
    # ------------------------------------------------------------------
    @staticmethod
    def _dilate_bool(mask, steps):
        out = mask.copy()
        for _ in range(steps):
            nxt = out.copy()
            nxt[1:, :] |= out[:-1, :]
            nxt[:-1, :] |= out[1:, :]
            nxt[:, 1:] |= out[:, :-1]
            nxt[:, :-1] |= out[:, 1:]
            out = nxt
        return out

    def find_fallback_frontier(self, failed_frontiers):
        if self.latest_map is None:
            return None
        pose = self.get_robot_pose()
        if pose is None:
            return None
        info = self.latest_map.info
        res = info.resolution
        h, w = info.height, info.width
        if res <= 0.0 or h == 0 or w == 0:
            return None
        grid = np.asarray(self.latest_map.data, dtype=np.int8).reshape((h, w))
        free_mask = (grid >= 0) & (grid <= self.map_free_max_value)
        unknown_mask = (grid == -1)
        occ_mask = (grid >= 50)
        margin = max(2, int(round(0.30 / res)))
        occ_dilated = self._dilate_bool(occ_mask, margin)
        unk_dilated = self._dilate_bool(unknown_mask, 1)
        ys, xs = np.where(free_mask & unk_dilated & (~occ_dilated))
        if len(xs) == 0:
            return None
        wx = info.origin.position.x + (xs + 0.5) * res
        wy = info.origin.position.y + (ys + 0.5) * res
        dists = np.hypot(wx - pose[0], wy - pose[1])
        for idx in np.argsort(dists)[::3]:
            if dists[idx] < 0.6:
                continue
            cx, cy = float(wx[idx]), float(wy[idx])
            if any(math.hypot(cx - fx, cy - fy) < 0.6 for fx, fy in failed_frontiers):
                continue
            return (cx, cy)
        return None

    def generate_fallback_patrol_points(self):
        if self.latest_map is None:
            return []
        info = self.latest_map.info
        res = info.resolution
        h, w = info.height, info.width
        if res <= 0.0 or h == 0 or w == 0:
            return []
        grid = np.asarray(self.latest_map.data, dtype=np.int8).reshape((h, w))
        free_mask = (grid >= 0) & (grid <= self.map_free_max_value)
        occ_mask = (grid >= 50)
        margin = max(3, int(round(0.35 / res)))
        safe_mask = free_mask & (~self._dilate_bool(occ_mask, margin))
        ys, xs = np.where(safe_mask)
        if len(xs) == 0:
            return []
        wx = info.origin.position.x + (xs + 0.5) * res
        wy = info.origin.position.y + (ys + 0.5) * res
        mid_x, mid_y = float(np.median(wx)), float(np.median(wy))
        pts = []
        for q in (
            (wx >= mid_x) & (wy >= mid_y),
            (wx < mid_x) & (wy >= mid_y),
            (wx < mid_x) & (wy < mid_y),
            (wx >= mid_x) & (wy < mid_y),
        ):
            if np.any(q):
                pts.append((float(np.mean(wx[q])), float(np.mean(wy[q]))))
        return pts

    # ------------------------------------------------------------------
    # ROS 2 구독 콜백
    # ------------------------------------------------------------------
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
                    f'[BT] SCD30 기준선 수신 완료: base={baseline:.0f}, stop={stop_th}, release={release_th} ppm'
                )

    def co2_cb(self, msg):
        self.latest_co2 = int(msg.data)
        self.co2_seq += 1

    def odom_cb(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.odom_pose = (float(p.x), float(p.y), float(q.z), float(q.w))

    def map_cb(self, msg):
        self.latest_map = msg

    def scan_status_cb(self, msg):
        self.latest_scan_status = msg.data

    def cb_gas_detected(self, msg):
        if not msg.data:
            return
        self.prune_gas_cooldown()
        if self.is_in_gas_cooldown():
            return
        self.external_gas_detected = True

    def cb_gas_trace_done(self, msg):
        if msg.data:
            self.external_gas_trace_done = True

    def cb_gauge_passive(self, msg):
        if not msg.data or not self.enable_gauge_inspection:
            return
        # 1순위(GAS) 또는 이미 2순위(GAUGE) 실행 중에는 신규 등록 차단
        if self.mission_state not in ('MAPPING', 'PATROL', 'IDLE'):
            return
        if len(self.gauges) >= self.gauge_max_zones:
            return
        pose = self.get_robot_pose()
        if pose is None:
            return
        x, y, qz, qw = pose
        for g in self.gauges.values():
            if math.hypot(x - float(g['x']), y - float(g['y'])) < self.gauge_min_separation_m:
                return

        new_id = len(self.gauges) + 1
        self.gauges[new_id] = {
            'x': x, 'y': y, 'qz': qz, 'qw': qw,
            'last_inspected': 0.0,
        }
        self.save_waypoints()
        self.pending_immediate_gauge_zone = new_id
        self.get_logger().warning(
            f'>>> [2순위 신규 계기판 발견] Zone #{new_id} 좌표 저장 ({x:.2f}, {y:.2f}) -> 즉시 정지 및 1차 점검 예약 <<<'
        )

    def cb_gauge_done(self, msg):
        if msg.data and self.mission_state == 'GAUGE':
            self.gauge_inspect_done_flag = True

    def cb_gauge_danger(self, msg):
        self.last_gauge_danger = bool(msg.data)
        if msg.data:
            self.get_logger().error('[계기판 위험 경보] /gauge/danger_alert = True 수신!')

    # ------------------------------------------------------------------
    # BT 실행 루프
    # ------------------------------------------------------------------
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
#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import time
import threading
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import Bool
from tf2_ros import TransformBroadcaster


class MockTeamTester(Node):
    """SLAM + Nav2 + 가스 팀 신호를 대신 생성하는 1인 통합 리허설 시뮬레이터"""

    def __init__(self):
        super().__init__('mock_team_tester')
        self.cb_group = ReentrantCallbackGroup()
        self.tf_br = TransformBroadcaster(self)

        self.rx, self.ry = 0.0, 0.0
        self.map_completed = False

        self.pub_map = self.create_publisher(OccupancyGrid, '/map', 10)
        self.pub_gas_det = self.create_publisher(Bool, '/gas/detected', 10)
        self.pub_gas_done = self.create_publisher(Bool, '/gas/trace_done', 10)
        self.pub_passive = self.create_publisher(Bool, '/gauge/passive_detected', 10)
        self.pub_inspect_done = self.create_publisher(Bool, '/gauge/inspect_done', 10)

        self.create_subscription(
            Bool, '/mission/gas_trace_enable',
            lambda m: self.get_logger().info(f"[수신] 가스 역추적 활성화 = {m.data}"),
            10, callback_group=self.cb_group
        )

        self._action_server = ActionServer(
            self, NavigateToPose, 'navigate_to_pose',
            execute_callback=self.execute_nav_cb,
            goal_callback=lambda g: GoalResponse.ACCEPT,
            cancel_callback=lambda g: CancelResponse.ACCEPT,
            callback_group=self.cb_group
        )

        self.create_timer(0.1, self.pub_tf, callback_group=self.cb_group)
        self.create_timer(1.0, self.publish_dummy_map, callback_group=self.cb_group)

    def pub_tf(self):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'map'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = float(self.rx)
        t.transform.translation.y = float(self.ry)
        t.transform.rotation.w = 1.0
        self.tf_br.sendTransform(t)

    def publish_dummy_map(self):
        grid = np.full((60, 60), -1, dtype=np.int8)
        if self.map_completed:
            grid[4:56, 4:56] = 0
        else:
            grid[15:45, 15:45] = 0
        grid[3, :] = 100; grid[56, :] = 100; grid[:, 3] = 100; grid[:, 56] = 100

        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.info.resolution = 0.1
        msg.info.width = 60
        msg.info.height = 60
        msg.info.origin.position.x = -3.0
        msg.info.origin.position.y = -3.0
        msg.data = grid.flatten().tolist()
        self.pub_map.publish(msg)

    def execute_nav_cb(self, goal_handle):
        gx = goal_handle.request.pose.pose.position.x
        gy = goal_handle.request.pose.pose.position.y
        self.get_logger().info(f"[가상 Nav2] 목표 주행 시작 -> ({gx:.2f}, {gy:.2f})")

        for _ in range(25):
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                self.get_logger().warn("[가상 Nav2] 상위 임무 선점으로 주행 즉시 취소됨!")
                return NavigateToPose.Result()
            self.rx += (gx - self.rx) * 0.25
            self.ry += (gy - self.ry) * 0.25
            time.sleep(0.1)

        self.rx, self.ry = gx, gy
        goal_handle.succeed()
        self.get_logger().info(f"[가상 Nav2] 목표 도착 완료 -> ({gx:.2f}, {gy:.2f})")
        return NavigateToPose.Result()


def cli_loop(node: MockTeamTester):
    menu = """
================ 1인 통합 리허설 조종 메뉴 ================
  1 : 가스 누출 발생 (1순위 즉시 선점 + Nav2 취소 확인)
  2 : 가스 조치 완료 (1.5초 후진 + 60초 쿨다운 + 자동 복귀)
  3 : 가상 계기판 발견 (카메라 없이 강제 위치 저장 테스트)
  4 : 가상 판독 완료 (카메라 없이 강제 판독 완료 신호)
  5 : 매핑 100% 완료 전환 (3순위 MAPPING -> PATROL 전환 확인)
  6 : 매핑 초기화 (다시 미탐색 프론티어 생성)
  q : 종료
===========================================================
"""
    print(menu)
    while rclpy.ok():
        cmd = input("명령 번호 입력 > ").strip().lower()
        if cmd == '1':
            node.pub_gas_det.publish(Bool(data=True))
            print("-> /gas/detected = True 발행")
        elif cmd == '2':
            node.pub_gas_done.publish(Bool(data=True))
            print("-> /gas/trace_done = True 발행")
        elif cmd == '3':
            node.pub_passive.publish(Bool(data=True))
            print("-> /gauge/passive_detected = True 발행")
        elif cmd == '4':
            node.pub_inspect_done.publish(Bool(data=True))
            print("-> /gauge/inspect_done = True 발행")
        elif cmd == '5':
            node.map_completed = True
            print("-> 지도 100% 완료 상태로 변경 (잠시 후 PATROL 자동 전환)")
        elif cmd == '6':
            node.map_completed = False
            print("-> 지도 미탐색 상태로 초기화")
        elif cmd == 'q':
            rclpy.shutdown()
            break


def main():
    rclpy.init()
    node = MockTeamTester()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)

    t = threading.Thread(target=cli_loop, args=(node,), daemon=True)
    t.start()
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

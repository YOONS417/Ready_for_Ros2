#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
import json
import time
import socket
import argparse
import threading
from collections import deque
from datetime import datetime
from urllib.parse import urlparse, parse_qs
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Int32, String

# =====================================================================
# 공유 상태 (비동기 영상 스트리밍 <-> 고속 계기판 분석 스레드)
# =====================================================================
LOCK = threading.Lock()
FRAME_COND = threading.Condition()
LATEST_JPEG = None
LATEST_SEQ = 0

# 분석 스레드가 비동기로 갱신하는 최신 검출 결과 (스트리밍 스레드는 기다리지 않고 오버레이만 수행)
DET_LOCK = threading.Lock()
DET_RESULT = {
    "ts": 0.0,
    "ellipse": None,       # (cx_norm, cy_norm, rx_norm, ry_norm) 비율 좌표 [0..1]
    "reading": None,
    "angle": None,
    "roi_debug": None,     # 160x160 정규화 디버그 영상
    "is_danger": False,
}

STATE = {
    "camera_connected": False,
    "mission_state": "STANDALONE",
    "active_zone": 1,
    "inspect_armed": False,
    "live_reading": None,
    "live_angle": None,
    "stream_fps": 0.0,
    "min_angle": 45.0,
    "max_angle": 315.0,
    "min_val": 0.0,
    "max_val": 10.0,
    "warn_threshold": 7.5,
    "zones": {
        "1": {"val": None, "status": "대기 중", "locked": False, "time": "-", "coord": "미등록"},
        "2": {"val": None, "status": "대기 중", "locked": False, "time": "-", "coord": "미등록"},
        "3": {"val": None, "status": "대기 중", "locked": False, "time": "-", "coord": "미등록"},
    },
    "logs": []
}


# =====================================================================
# 1. 초고속 + 고정밀 계기판 판독기 (V3)
#    - Black-Hat + 국소 각도 대비(Angular Contrast): 그림자·빨간 위험구역 오탐 완벽 제거
#    - 320px 고속 타원/원 검출 + 160x160 정원 보정(Warp) + Sub-degree 각도 정밀 추정
# =====================================================================
class FastAccurateGaugeReader:
    def __init__(self, min_angle=45.0, max_angle=315.0, min_val=0.0, max_val=10.0, warn_th=7.5):
        self.min_angle = float(min_angle)
        self.max_angle = float(max_angle)
        self.min_val = float(min_val)
        self.max_val = float(max_val)
        self.warn_th = float(warn_th)

        self.clahe_roi = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(4, 4))
        self.circle_buf = deque(maxlen=4)
        self.val_buf = deque(maxlen=8)
        self.miss_count = 0
        self.frame_idx = 0

        # 160x160 정규화 계기판(중심 80,80 / 반지름 72)
        self.dial_size = 160
        self.dial_c = 80
        self.dial_r = 72
        self.degs = np.arange(0, 360, dtype=np.float32)  # 0도 = 6시, 시계방향 증가
        rads = np.radians(self.degs + 90.0)[:, None]

        # 바늘 전용 3구간 반지름 (외곽 숫자·눈금 간섭 구간인 r > 60 제외)
        self.r_in = np.linspace(11, 32, 14)[None, :]
        self.r_mid = np.linspace(32, 50, 12)[None, :]
        self.r_out = np.linspace(50, 60, 7)[None, :]

        self.ix = np.clip((self.dial_c + self.r_in * np.cos(rads)).astype(int), 0, self.dial_size - 1)
        self.iy = np.clip((self.dial_c + self.r_in * np.sin(rads)).astype(int), 0, self.dial_size - 1)
        self.mx = np.clip((self.dial_c + self.r_mid * np.cos(rads)).astype(int), 0, self.dial_size - 1)
        self.my = np.clip((self.dial_c + self.r_mid * np.sin(rads)).astype(int), 0, self.dial_size - 1)
        self.ox = np.clip((self.dial_c + self.r_out * np.cos(rads)).astype(int), 0, self.dial_size - 1)
        self.oy = np.clip((self.dial_c + self.r_out * np.sin(rads)).astype(int), 0, self.dial_size - 1)

        # 얇은 바늘만 남기고 넓은 그림자/빨간 위험 영역은 소거하는 Black-Hat 커널
        self.bh_kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (11, 11))
        self.edge_k3 = np.ones((3, 3), np.uint8)
        self.edge_k5 = np.ones((5, 5), np.uint8)

        angs = np.linspace(0, 2 * np.pi, 24, endpoint=False)
        self.ang_cos = np.cos(angs)
        self.ang_sin = np.sin(angs)

    def update_calib(self, min_angle=None, max_angle=None, min_val=None, max_val=None, warn_th=None):
        if min_angle is not None:
            self.min_angle = float(min_angle)
        if max_angle is not None:
            self.max_angle = float(max_angle)
        if min_val is not None:
            self.min_val = float(min_val)
        if max_val is not None:
            self.max_val = float(max_val)
        if warn_th is not None:
            self.warn_th = float(warn_th)
        self.val_buf.clear()

    def reset_buffers(self):
        self.circle_buf.clear()
        self.val_buf.clear()
        self.miss_count = 0

    def _score_candidate(self, gray, edges_score, cx, cy, rx, ry, h, w):
        r = 0.5 * (rx + ry)
        if r < 12 or cx - rx * 0.85 < 0 or cy - ry * 0.85 < 0 or cx + rx * 0.85 >= w or cy + ry * 0.85 >= h:
            return -1.0

        # 1차: 외곽 24방향 에지 지지율 즉시 검사 (불량 후보 90% 초고속 탈락)
        ex = np.clip((cx + rx * self.ang_cos).astype(int), 0, w - 1)
        ey = np.clip((cy + ry * self.ang_sin).astype(int), 0, h - 1)
        edge_support = float(np.mean(edges_score[ey, ex] > 0))
        if edge_support < 0.32:
            return -1.0

        # 2차: 내부 밝기·대비 초고속 검사 (percentile 대신 서브샘플 mean/std)
        x1, y1 = max(0, int(cx - rx * 0.6)), max(0, int(cy - ry * 0.6))
        x2, y2 = min(w, int(cx + rx * 0.6)), min(h, int(cy + ry * 0.6))
        if x2 - x1 < 10 or y2 - y1 < 10:
            return -1.0
        sub = gray[y1:y2:2, x1:x2:2]
        if sub.size < 16:
            return -1.0
        mean_v = float(sub.mean())
        std_v = float(sub.std())
        if mean_v < 55.0 or std_v < 10.0:
            return -1.0

        center_dist = math.hypot(cx - w * 0.5, cy - h * 0.5) / max(w, h)
        size_bonus = min(r / (min(h, w) * 0.25), 1.0) * 0.5
        score = edge_support * 2.5 + min(std_v / 45.0, 1.0) + size_bonus - center_dist * 0.5

        if self.circle_buf:
            pcx, pcy, prx, pry = np.mean(self.circle_buf, axis=0)
            # circle_buf는 480w 기준이므로 비율 맞추어 비교
            jump = math.hypot(cx - pcx * (w / 480.0), cy - pcy * (w / 480.0)) / max(r, 1.0)
            if jump < 0.35:
                score += 0.9
        return score

    def detect_gauge(self, gray_480):
        h, w = gray_480.shape
        det_w = 320
        scale = det_w / float(w)
        det_h = int(h * scale)
        small = cv2.resize(gray_480, (det_w, det_h), interpolation=cv2.INTER_AREA)

        blurred = cv2.GaussianBlur(small, (5, 5), 1.2)
        edges = cv2.Canny(blurred, 42, 125)
        edges_cnt = cv2.dilate(edges, self.edge_k3)
        edges_score = cv2.dilate(edges, self.edge_k5)

        min_r = max(12, int(min(det_h, det_w) * 0.06))
        max_r = int(min(det_h, det_w) * 0.49)
        candidates = []

        # 1) 윤곽선 기반 원/타원 검출 (손제작 계기판 및 기울어짐 대응)
        contours, _ = cv2.findContours(edges_cnt, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
        min_area = math.pi * (min_r ** 2) * 0.60
        max_area = math.pi * (max_r ** 2) * 1.15
        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area < min_area or area > max_area:
                continue
            peri = cv2.arcLength(cnt, True)
            if peri <= 0 or (4.0 * math.pi * area / (peri * peri)) < 0.56:
                continue
            bx, by, bw, bh = cv2.boundingRect(cnt)
            if max(bw, bh) <= 0 or (min(bw, bh) / max(bw, bh)) < 0.64:
                continue
            rx, ry = max(1.0, bw * 0.5 - 1.0), max(1.0, bh * 0.5 - 1.0)
            if min_r <= 0.5 * (rx + ry) <= max_r:
                candidates.append((bx + bw * 0.5, by + bh * 0.5, rx, ry))

        # 2) 허프 원 보완 (상위 6개만 검사하여 CPU 부하 차단)
        if len(candidates) == 0 or (self.frame_idx % 2 == 0):
            circles = cv2.HoughCircles(
                blurred, cv2.HOUGH_GRADIENT, dp=1.3, minDist=max(24, min(det_h, det_w) // 4),
                param1=100, param2=30, minRadius=min_r, maxRadius=max_r
            )
            if circles is not None:
                for c in np.around(circles[0, :6]).astype(int):
                    candidates.append((float(c[0]), float(c[1]), float(c[2]), float(c[2])))

        best_c = None
        best_score = -1.0
        for cx, cy, rx, ry in candidates:
            sc = self._score_candidate(small, edges_score, cx, cy, rx, ry, det_h, det_w)
            if sc > best_score:
                best_score = sc
                best_c = (cx / scale, cy / scale, rx / scale, ry / scale)
        return best_c

    def read_needle_canonical(self, frame_480, cx, cy, rx, ry):
        sx = self.dial_r / float(max(rx, 1.0))
        sy = self.dial_r / float(max(ry, 1.0))
        M = np.array([[sx, 0.0, self.dial_c - sx * cx],
                      [0.0, sy, self.dial_c - sy * cy]], dtype=np.float32)
        roi_bgr = cv2.warpAffine(
            frame_480, M, (self.dial_size, self.dial_size),
            flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE
        )

        # 핵심 개선 1: Gray(75%) + Min-Channel(25%) 블렌드
        # -> 7.5~10 bar 빨간 위험 구역(Red Zone) 오탐을 억제하면서 빨간/검정 바늘 모두 유지
        gray_roi = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2GRAY)
        min_roi = np.min(roi_bgr, axis=2)
        comb = cv2.addWeighted(gray_roi, 0.75, min_roi, 0.25, 0)
        comb = self.clahe_roi.apply(cv2.GaussianBlur(comb, (3, 3), 0.7))

        # 핵심 개선 2: Morphological Black-Hat 변환
        # -> 넓은 그림자나 조명 불균일을 완전히 제거하고 폭이 얇은 바늘 선만 추출
        blackhat = cv2.morphologyEx(comb, cv2.MORPH_BLACKHAT, self.bh_kernel).astype(np.float32)
        bh_max = max(float(np.percentile(blackhat, 99)), 20.0)
        bh_norm = np.clip(blackhat / bh_max, 0.0, 1.0)

        s_in = bh_norm[self.iy, self.ix].mean(axis=1)
        s_mid = bh_norm[self.my, self.mx].mean(axis=1)
        s_out = bh_norm[self.oy, self.ox].mean(axis=1)

        # 핵심 개선 3: 국소 각도 대비(Local Angular Contrast)
        # -> 양옆 ±10~16도보다 뚜렷하게 어두운 얇은 바늘만 높은 점수 (넓은 빨간 호/글자 뭉침 제거)
        def ang_contrast(arr):
            left = 0.5 * (np.roll(arr, 10) + np.roll(arr, 16))
            right = 0.5 * (np.roll(arr, -10) + np.roll(arr, -16))
            return np.clip(arr - 0.5 * (left + right), 0.0, 1.0)

        c_in = ang_contrast(s_in)
        c_mid = ang_contrast(s_mid)
        c_out = ang_contrast(s_out)

        raw_score = (0.35 * c_in + 0.65 * s_in) * (0.15 + 1.25 * c_mid + 0.60 * c_out)
        scores = 0.25 * np.roll(raw_score, 1) + 0.50 * raw_score + 0.25 * np.roll(raw_score, -1)

        lo = max(0.0, self.min_angle - 12.0)
        hi = min(359.0, self.max_angle + 12.0)
        valid = (self.degs >= lo) & (self.degs <= hi)
        masked = np.where(valid, scores, -1.0)

        best_idx = int(np.argmax(masked))
        best_sc = float(masked[best_idx])

        # 디버그용 정규화 계기판 화면 (0 bar=파랑, 50%=노랑, 최대=보라 기준선 표시)
        enh_vis = cv2.cvtColor(comb, cv2.COLOR_GRAY2BGR)
        mid_ang = 0.5 * (self.min_angle + self.max_angle)
        for ref_ang, col in [(self.min_angle, (255, 180, 0)), (mid_ang, (0, 220, 255)), (self.max_angle, (255, 100, 255))]:
            rr = math.radians(ref_ang + 90.0)
            p_end = (int(self.dial_c + 72 * math.cos(rr)), int(self.dial_c + 72 * math.sin(rr)))
            cv2.line(enh_vis, (self.dial_c, self.dial_c), p_end, col, 1)

        # 피크 선명도 검증 (바늘이 불명확할 때 엉뚱한 9 bar 같은 값 오탐 방지)
        valid_vals = scores[valid]
        med_sc = float(np.median(valid_vals)) if valid_vals.size > 0 else 0.0
        if best_sc < 0.04 or (best_sc < med_sc * 2.2 + 0.02):
            return None, None, enh_vis

        # Sub-degree 정밀 보정 (피크 ±2도 가중 평균)
        win = np.arange(-2, 3)
        idxs = (best_idx + win) % 360
        w_vals = np.maximum(scores[idxs], 0.0)
        w_sum = float(w_vals.sum())
        if w_sum > 1e-6:
            angle = (best_idx + float((win * w_vals).sum() / w_sum)) % 360.0
        else:
            angle = float(best_idx)

        clamped = float(np.clip(angle, self.min_angle, self.max_angle))
        denom = max(self.max_angle - self.min_angle, 1.0)
        val = self.min_val + ((clamped - self.min_angle) / denom) * (self.max_val - self.min_val)

        rad = math.radians(angle + 90.0)
        tip = (int(self.dial_c + 64 * math.cos(rad)), int(self.dial_c + 64 * math.sin(rad)))
        cv2.line(enh_vis, (self.dial_c, self.dial_c), tip, (0, 255, 0), 2)
        cv2.circle(enh_vis, (self.dial_c, self.dial_c), 3, (0, 255, 255), -1)
        return val, angle, enh_vis

    def analyze(self, raw_bgr):
        """백그라운드 분석 스레드 전용: 원/타원 검출 + 고정밀 바늘 판독"""
        self.frame_idx += 1
        oh, ow = raw_bgr.shape[:2]
        tw = min(480, ow)
        th = int(oh * (tw / float(ow)))
        frame = cv2.resize(raw_bgr, (tw, th), interpolation=cv2.INTER_AREA)
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        # 이미 원이 잠겼으면 2프레임마다만 재검출해 CPU 부하 절반 감소
        need_detect = (not self.circle_buf) or (self.frame_idx % 2 == 1)
        if need_detect:
            det = self.detect_gauge(gray)
            if det is not None:
                self.miss_count = 0
                if self.circle_buf:
                    pcx, pcy, prx, pry = np.mean(self.circle_buf, axis=0)
                    pr = 0.5 * (prx + pry)
                    r = 0.5 * (det[2] + det[3])
                    if math.hypot(det[0] - pcx, det[1] - pcy) > pr * 0.40 or abs(r - pr) > pr * 0.30:
                        self.circle_buf.clear()
                        self.val_buf.clear()
                self.circle_buf.append(det)
            else:
                self.miss_count += 1
                if self.miss_count >= 4:
                    self.circle_buf.clear()
                    self.val_buf.clear()

        if not self.circle_buf:
            return None, None, None, False, None

        cx, cy, rx, ry = np.mean(self.circle_buf, axis=0)
        val, angle, roi_debug = self.read_needle_canonical(frame, cx, cy, rx, ry)
        ellipse_norm = (cx / float(tw), cy / float(th), rx / float(tw), ry / float(th))

        reading = None
        is_stable = False
        if val is not None:
            self.val_buf.append(val)
            reading = float(np.median(self.val_buf))
            # 표준편차 기준 강화(0.30)로 튐 현상 방지
            is_stable = (len(self.val_buf) >= 7 and np.std(self.val_buf) < 0.30)

        return ellipse_norm, reading, angle, is_stable, roi_debug


# =====================================================================
# 2. ROS 2 카메라 구독 + 비동기 스트리밍(무지연) & 분석 스레드 분리
# =====================================================================
def ros_image_to_bgr(msg):
    raw = np.frombuffer(msg.data, dtype=np.uint8)
    enc = msg.encoding.lower()
    if enc in ('bgr8', 'rgb8'):
        img = raw.reshape((msg.height, msg.step))[:, :msg.width * 3].reshape((msg.height, msg.width, 3))
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if enc == 'rgb8' else img.copy()
    elif enc in ('bgra8', 'rgba8'):
        img = raw.reshape((msg.height, msg.step))[:, :msg.width * 4].reshape((msg.height, msg.width, 4))
        return cv2.cvtColor(img, cv2.COLOR_RGBA2BGR if enc == 'rgba8' else cv2.COLOR_BGRA2BGR)
    elif enc == 'mono8':
        img = raw.reshape((msg.height, msg.step))[:, :msg.width]
        return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    return raw.reshape((msg.height, msg.width, -1))[:, :, :3].copy()


class LimoAllInOneNode(Node):
    def __init__(self, camera_topic, min_angle, max_angle, min_val, max_val, warn_th):
        super().__init__('limo_gauge_all_in_one')
        self.reader = FastAccurateGaugeReader(
            min_angle=min_angle, max_angle=max_angle,
            min_val=min_val, max_val=max_val, warn_th=warn_th
        )
        self.clahe_fast = cv2.createCLAHE(clipLimit=2.2, tileGridSize=(6, 6))

        with LOCK:
            STATE["min_angle"] = min_angle
            STATE["max_angle"] = max_angle
            STATE["min_val"] = min_val
            STATE["max_val"] = max_val
            STATE["warn_threshold"] = warn_th

        self.first_frame = False
        self.camera_topic = camera_topic

        # 스트리밍용 최신 프레임과 분석용 최신 프레임을 분리해 서로 블로킹하지 않음
        self.stream_lock = threading.Lock()
        self.latest_stream_msg = None
        self.analyze_lock = threading.Lock()
        self.latest_analyze_msg = None

        self.running = True
        self.passive_streak = 0
        self.last_passive_pub = 0.0

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        self.sub_cam = self.create_subscription(Image, camera_topic, self.cb_image, qos)

        # 판단 노드(limo_mission_manager) 양방향 연동 토픽
        self.pub_passive = self.create_publisher(Bool, '/gauge/passive_detected', 10)
        self.pub_inspect_done = self.create_publisher(Bool, '/gauge/inspect_done', 10)
        self.pub_danger = self.create_publisher(Bool, '/gauge/danger_alert', 10)

        self.create_subscription(Int32, '/patrol/inspect_zone', self.cb_inspect_zone, 10)
        self.create_subscription(String, '/mission/state', self.cb_mission_state, 10)
        self.create_subscription(String, '/mission/waypoints_json', self.cb_waypoints, 10)

        self.create_timer(5.0, self.check_camera_status)

        # 스레드 1: 18 FPS 무지연 라이브 영상 송출 전담
        self.stream_worker = threading.Thread(target=self.stream_loop, daemon=True)
        self.stream_worker.start()

        # 스레드 2: 고정밀 계기판 분석 전담 (~8 Hz, 영상 송출에 렉을 주지 않음)
        self.analyze_worker = threading.Thread(target=self.analyze_loop, daemon=True)
        self.analyze_worker.start()

        self.get_logger().info("=====================================================")
        self.get_logger().info(" [개선판 V3] 무지연 비동기 스트리밍 + 고정밀 바늘 판독")
        self.get_logger().info(f" 카메라 토픽: {camera_topic}")
        self.get_logger().info(f" 눈금 각도: {min_angle} deg ~ {max_angle} deg ({min_val}~{max_val} bar)")
        self.get_logger().info(" 웹 주소: http://localhost:8080 (또는 http://LIMO_IP:8080)")
        self.get_logger().info("=====================================================")

    def check_camera_status(self):
        if not self.first_frame:
            self.get_logger().warn(f"아직 [{self.camera_topic}] 영상 대기 중...")

    def cb_mission_state(self, msg):
        with LOCK:
            STATE["mission_state"] = msg.data

    def cb_waypoints(self, msg):
        try:
            data = json.loads(msg.data)
            with LOCK:
                for k in ["1", "2", "3"]:
                    if k in data:
                        g = data[k]
                        STATE["zones"][k]["coord"] = f"({g['x']:.2f}, {g['y']:.2f})"
        except Exception:
            pass

    def cb_inspect_zone(self, msg):
        zid = int(msg.data)
        if zid in [1, 2, 3]:
            self.get_logger().info(f"[판단 노드 트리거] Zone #{zid} 도착 -> 정밀 판독 개시")
            self.select_zone(zid)

    def select_zone(self, zone_id):
        with LOCK:
            STATE["active_zone"] = zone_id
            STATE["inspect_armed"] = True
            z = STATE["zones"][str(zone_id)]
            z["locked"] = False
            z["status"] = "측정 중..."
        self.reader.reset_buffers()

    def update_calib(self, min_ang, max_ang, max_val, warn_th):
        self.reader.update_calib(min_angle=min_ang, max_angle=max_ang, max_val=max_val, warn_th=warn_th)
        with LOCK:
            STATE["min_angle"] = min_ang
            STATE["max_angle"] = max_ang
            STATE["max_val"] = max_val
            STATE["warn_threshold"] = warn_th
        self.get_logger().info(f"[캘리브레이션 갱신] {min_ang:.1f}~{max_ang:.1f} deg | 0~{max_val} bar | 경보 {warn_th} bar")

    def reset_all(self):
        with LOCK:
            STATE["inspect_armed"] = False
            for k in ["1", "2", "3"]:
                STATE["zones"][k]["val"] = None
                STATE["zones"][k]["status"] = "대기 중"
                STATE["zones"][k]["locked"] = False
                STATE["zones"][k]["time"] = "-"
            STATE["logs"] = []
        self.reader.reset_buffers()

    def cb_image(self, msg):
        with self.stream_lock:
            self.latest_stream_msg = msg
        with self.analyze_lock:
            self.latest_analyze_msg = msg
        if not self.first_frame:
            self.first_frame = True
            self.get_logger().info("카메라 영상 수신 성공! 무지연 MJPEG 스트리밍 시작.")

    # -----------------------------------------------------------------
    # 스레드 1: 무지연 고속 영상 송출 루프 (최대 ~18 FPS, 분석 지연과 완전 분리)
    # -----------------------------------------------------------------
    def stream_loop(self):
        global LATEST_JPEG, LATEST_SEQ
        fps_t0 = time.time()
        fps_cnt = 0

        while self.running:
            with self.stream_lock:
                msg = self.latest_stream_msg
                self.latest_stream_msg = None

            if msg is None:
                time.sleep(0.008)
                continue

            t0 = time.time()
            try:
                bgr = ros_image_to_bgr(msg)
                oh, ow = bgr.shape[:2]
                # 와이파이 버퍼링 제거를 위해 240px 경량 3분할 (총 폭 720px, 프레임당 ~14KB)
                dw = 240
                dh = int(oh * (dw / float(ow)))
                small = cv2.resize(bgr, (dw, dh), interpolation=cv2.INTER_NEAREST)

                gray_s = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
                enh_s = cv2.cvtColor(self.clahe_fast.apply(gray_s), cv2.COLOR_GRAY2BGR)
                vis = small.copy()

                # 최신 비동기 분석 결과 오버레이 (0.8초 이내 결과만 표시)
                with DET_LOCK:
                    det_ts = DET_RESULT["ts"]
                    ell = DET_RESULT["ellipse"]
                    reading = DET_RESULT["reading"]
                    angle = DET_RESULT["angle"]
                    roi_dbg = DET_RESULT["roi_debug"]
                    is_danger = DET_RESULT["is_danger"]

                if (time.time() - det_ts) < 0.8 and ell is not None:
                    icx, icy = int(ell[0] * dw), int(ell[1] * dh)
                    irx, iry = max(4, int(ell[2] * dw)), max(4, int(ell[3] * dh))
                    cv2.ellipse(vis, (icx, icy), (irx, iry), 0, 0, 360, (255, 200, 0), 2)
                    cv2.circle(vis, (icx, icy), 3, (0, 255, 255), -1)

                    if roi_dbg is not None:
                        isz = min(96, dh - 26, dw // 2)
                        if isz >= 48:
                            inset = cv2.resize(roi_dbg, (isz, isz), interpolation=cv2.INTER_AREA)
                            enh_s[dh - isz - 3:dh - 3, dw - isz - 3:dw - 3] = inset
                            cv2.rectangle(enh_s, (dw - isz - 4, dh - isz - 4), (dw - 2, dh - 2), (0, 255, 255), 1)

                    if reading is not None and angle is not None:
                        color = (0, 0, 255) if is_danger else (0, 255, 0)
                        rad = math.radians(angle + 90.0)
                        tip = (int(icx + irx * 0.78 * math.cos(rad)), int(icy + iry * 0.78 * math.sin(rad)))
                        cv2.line(vis, (icx, icy), tip, color, 2)
                        cv2.circle(vis, tip, 4, color, -1)

                        cv2.rectangle(vis, (4, 24), (218, 66), (20, 20, 20), -1)
                        cv2.putText(vis, f"{reading:.2f} bar ({angle:.0f} deg)", (8, 42),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
                        cv2.putText(vis, "LEAK DANGER!" if is_danger else "NORMAL", (8, 60),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 2, cv2.LINE_AA)

                p1 = self._banner(small, "1. Raw Live")
                p2 = self._banner(enh_s, "2. CLAHE + Dial")
                p3 = self._banner(vis, "3. Gauge Readout")
                combined = np.hstack([p1, p2, p3])

                # JPEG Quality 45: 화질 유지 + 패킷 용량 최소화 -> 무선 버퍼링 제거
                ok, buf = cv2.imencode('.jpg', combined, [int(cv2.IMWRITE_JPEG_QUALITY), 45])
                if ok:
                    with FRAME_COND:
                        LATEST_JPEG = buf.tobytes()
                        LATEST_SEQ += 1
                        FRAME_COND.notify_all()

                    fps_cnt += 1
                    now = time.time()
                    if now - fps_t0 >= 1.0:
                        with LOCK:
                            STATE["camera_connected"] = True
                            STATE["stream_fps"] = round(fps_cnt / (now - fps_t0), 1)
                        fps_t0 = now
                        fps_cnt = 0
            except Exception as e:
                self.get_logger().error(f"스트리밍 오류: {e}")

            # 18 FPS 상한으로 CPU와 와이파이 대역폭 여유 확보
            elapsed = time.time() - t0
            if elapsed < 0.055:
                time.sleep(0.055 - elapsed)

    # -----------------------------------------------------------------
    # 스레드 2: 고정밀 계기판 분석 전담 루프 (~8 Hz)
    # -----------------------------------------------------------------
    def analyze_loop(self):
        while self.running:
            with self.analyze_lock:
                msg = self.latest_analyze_msg
                self.latest_analyze_msg = None

            if msg is None:
                time.sleep(0.02)
                continue

            t0 = time.time()
            try:
                bgr = ros_image_to_bgr(msg)
                ell, reading, angle, is_stable, roi_dbg = self.reader.analyze(bgr)
            except Exception as e:
                self.get_logger().error(f"분석 오류: {e}")
                continue

            with LOCK:
                warn_th = STATE["warn_threshold"]
            is_danger = (reading is not None and reading >= warn_th)

            with DET_LOCK:
                DET_RESULT["ts"] = time.time()
                DET_RESULT["ellipse"] = ell
                DET_RESULT["reading"] = reading
                DET_RESULT["angle"] = angle
                DET_RESULT["roi_debug"] = roi_dbg
                DET_RESULT["is_danger"] = is_danger

            publish_passive = False
            publish_done = False
            publish_danger = None

            with LOCK:
                STATE["live_reading"] = reading
                STATE["live_angle"] = angle

                if reading is not None:
                    self.passive_streak += 1
                    if self.passive_streak >= 6 and (time.time() - self.last_passive_pub > 2.5):
                        publish_passive = True
                        self.last_passive_pub = time.time()
                else:
                    self.passive_streak = 0

                z_id = str(STATE["active_zone"])
                z = STATE["zones"][z_id]
                if STATE["inspect_armed"] and reading is not None and not z["locked"]:
                    z["val"] = reading
                    if is_stable:
                        z["locked"] = True
                        STATE["inspect_armed"] = False
                        z["status"] = "위험 (LEAK DANGER)" if is_danger else "정상 (NORMAL)"
                        now_str = datetime.now().strftime("%H:%M:%S")
                        z["time"] = now_str
                        log_line = (
                            f"[{now_str}] Zone #{z_id} 판독 완료 -> {reading:.2f} bar "
                            f"({z['status']}) | 위치: {z['coord']}"
                        )
                        STATE["logs"].append(log_line)
                        self.get_logger().info(log_line)
                        publish_done = True
                        publish_danger = is_danger

            if publish_passive:
                self.pub_passive.publish(Bool(data=True))
            if publish_done:
                self.pub_inspect_done.publish(Bool(data=True))
                self.pub_danger.publish(Bool(data=bool(publish_danger)))

            # 분석 주기를 최대 ~8Hz(0.12s)로 제한해 SLAM/Nav2 및 스트리밍 CPU 확보
            elapsed = time.time() - t0
            if elapsed < 0.12:
                time.sleep(0.12 - elapsed)

    @staticmethod
    def _banner(img, text):
        out = img.copy()
        cv2.rectangle(out, (0, 0), (out.shape[1], 20), (35, 35, 35), -1)
        cv2.putText(out, text, (6, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.39, (0, 255, 255), 1, cv2.LINE_AA)
        return out


# =====================================================================
# 3. 무지연 MJPEG 스트리밍(TCP_NODELAY) + 원클릭 캘리브레이션 웹 대시보드
# =====================================================================
ROS_NODE_REF = None

HTML_PAGE = """<!DOCTYPE html>
<html lang="ko">
<head>
<meta charset="utf-8">
<title>LIMO 자산관리 플랫폼 (V3)</title>
<style>
  body { background:#111827; color:#f3f4f6; font-family:sans-serif; margin:16px; }
  .top { display:flex; align-items:center; justify-content:space-between; flex-wrap:wrap; gap:10px; margin-bottom:10px; }
  h1 { color:#60a5fa; margin:0; font-size:20px; }
  .badge { padding:6px 14px; border-radius:20px; font-weight:bold; font-size:13px; background:#374151; }
  .badge.GAS { background:#dc2626; color:#fff; }
  .badge.GAUGE { background:#d97706; color:#111; }
  .badge.MAPPING { background:#2563eb; color:#fff; }
  .badge.PATROL { background:#059669; color:#fff; }
  .bar { display:flex; gap:10px; align-items:center; flex-wrap:wrap; margin-bottom:10px; }
  .calib { background:#1f2937; border:1px solid #374151; border-radius:8px; padding:10px 14px; display:flex; gap:10px; align-items:center; flex-wrap:wrap; margin-bottom:12px; font-size:13px; }
  .calib input { width:56px; background:#111827; color:#f3f4f6; border:1px solid #4b5563; border-radius:4px; padding:4px 6px; }
  button { padding:8px 13px; border:none; border-radius:6px; cursor:pointer; font-weight:bold; font-size:13px; }
  .btn-z { background:#2563eb; color:white; }
  .btn-z.active { background:#f59e0b; color:#111; }
  .btn-c { background:#059669; color:white; }
  .btn-q { background:#7c3aed; color:white; }
  .btn-r { background:#4b5563; color:white; margin-left:auto; }
  .cam-box { background:#000; border:2px solid #374151; border-radius:8px; padding:6px; text-align:center; margin-bottom:14px; }
  #cam { width:100%; max-width:1050px; border-radius:4px; display:block; margin:0 auto; min-height:180px; }
  .grid { display:flex; gap:14px; margin-bottom:14px; }
  .card { flex:1; background:#1f2937; border:2px solid #374151; border-radius:8px; padding:14px; }
  .card.active { border-color:#f59e0b; }
  .card.normal { border-color:#10b981; }
  .card.danger { border-color:#ef4444; background:#451a1a; }
  .val { font-size:28px; font-weight:bold; margin:8px 0; }
  .meta { color:#9ca3af; font-size:13px; margin-top:4px; }
  .logs { background:#030712; border:1px solid #374151; border-radius:8px; padding:12px; height:130px; overflow-y:auto; font-family:monospace; font-size:13px; }
</style>
</head>
<body>
  <div class="top">
    <h1>LIMO Pro 자율순찰 계기판 판독 & 자산관리 플랫폼 (V3 무지연)</h1>
    <div>
      <span id="fpsbadge" class="badge" style="margin-right:6px;">FPS: --</span>
      <span id="mstate" class="badge">현재 임무: STANDALONE</span>
    </div>
  </div>
  <div class="bar">
    <span><b>수동 점검 트리거:</b></span>
    <button id="b1" class="btn-z" onclick="setZone(1)">Zone 1 측정</button>
    <button id="b2" class="btn-z" onclick="setZone(2)">Zone 2 측정</button>
    <button id="b3" class="btn-z" onclick="setZone(3)">Zone 3 측정</button>
    <span id="liveinfo" style="color:#fbbf24; font-weight:bold; margin-left:8px;">실시간 감지: 대기 중</span>
    <button class="btn-r" onclick="resetAll()">전체 초기화</button>
  </div>
  <div class="calib">
    <b>눈금 각도 보정 (6시=0°):</b>
    <label>0 bar 각도 <input id="minA" type="number" step="1" value="45"></label>
    <label>최대 각도 <input id="maxA" type="number" step="1" value="315"></label>
    <label>최대값(bar) <input id="maxV" type="number" step="0.5" value="10"></label>
    <label>경보(bar) <input id="warnV" type="number" step="0.5" value="7.5"></label>
    <button class="btn-c" onclick="applyCalib()">적용</button>
    <button class="btn-q" onclick="setCurrentAsMin()" title="바늘을 0에 두고 클릭">현재각→0 bar</button>
    <button class="btn-q" onclick="setCurrentAsMax()" title="바늘을 최대 눈금에 두고 클릭">현재각→최대</button>
  </div>
  <div class="cam-box">
    <img id="cam" src="/video_feed" alt="LIMO 카메라 스트림 연결 중..."/>
  </div>
  <div class="grid" id="cards"></div>
  <h3>실시간 설비 점검 동기화 로그 (Auto-Sync History)</h3>
  <div class="logs" id="logs">아직 기록이 없습니다.</div>

<script>
  let calibLoaded = false;
  let lastAngle = null;
  function setZone(id) { fetch('/api/zone?id=' + id); }
  function resetAll() { fetch('/api/reset'); }
  function applyCalib() {
    const q = `min_ang=${document.getElementById('minA').value}&max_ang=${document.getElementById('maxA').value}&max_val=${document.getElementById('maxV').value}&warn=${document.getElementById('warnV').value}`;
    fetch('/api/calib?' + q);
  }
  function setCurrentAsMin() {
    if (lastAngle === null) return alert('바늘이 먼저 감지되어야 합니다.');
    document.getElementById('minA').value = Math.round(lastAngle);
    applyCalib();
  }
  function setCurrentAsMax() {
    if (lastAngle === null) return alert('바늘이 먼저 감지되어야 합니다.');
    document.getElementById('maxA').value = Math.round(lastAngle);
    applyCalib();
  }
  async function pollData() {
    try {
      const res = await fetch('/api/state?t=' + Date.now());
      const d = await res.json();
      if (!calibLoaded) {
        document.getElementById('minA').value = d.min_angle;
        document.getElementById('maxA').value = d.max_angle;
        document.getElementById('maxV').value = d.max_val;
        document.getElementById('warnV').value = d.warn_threshold;
        calibLoaded = true;
      }
      document.getElementById('fpsbadge').textContent = 'LIVE: ' + d.stream_fps + ' FPS';
      const mb = document.getElementById('mstate');
      mb.textContent = '현재 임무: ' + d.mission_state;
      mb.className = 'badge ' + d.mission_state;
      lastAngle = d.live_angle;
      const li = document.getElementById('liveinfo');
      if (d.live_reading !== null && d.live_angle !== null) {
        li.textContent = `실시간 감지: ${d.live_reading.toFixed(2)} bar (바늘 각도: ${d.live_angle.toFixed(1)}°)`;
      } else {
        li.textContent = '실시간 감지: 계기판 탐색 중...';
      }
      for (const i of [1, 2, 3]) {
        document.getElementById('b' + i).className = (d.active_zone === i && d.inspect_armed) ? 'btn-z active' : 'btn-z';
      }
      let html = '';
      for (const k of ['1', '2', '3']) {
        const z = d.zones[k];
        let cls = 'card';
        if (z.status.includes('위험')) cls += ' danger';
        else if (z.status.includes('정상')) cls += ' normal';
        else if (String(d.active_zone) === k && d.inspect_armed) cls += ' active';
        const vStr = z.val !== null ? z.val.toFixed(2) + ' bar' : '--.-- bar';
        html += `<div class="${cls}">
          <h2 style="margin:0;">GAUGE ZONE #${k}</h2>
          <div class="val">${vStr}</div>
          <div>상태: <b>${z.status}</b></div>
          <div class="meta">저장된 맵 좌표: ${z.coord}</div>
          <div class="meta">최근 동기화: ${z.time}</div>
        </div>`;
      }
      document.getElementById('cards').innerHTML = html;
      document.getElementById('logs').innerHTML = d.logs.length ? d.logs.slice().reverse().join('<br>') : '아직 기록이 없습니다.';
    } catch (e) {}
  }
  setInterval(pollData, 500);
  pollData();
</script>
</body>
</html>
"""


class WebHandler(BaseHTTPRequestHandler):
    def log_message(self, format, *args):
        return

    def do_GET(self):
        parsed = urlparse(self.path)
        if parsed.path == '/':
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.end_headers()
            self.wfile.write(HTML_PAGE.encode('utf-8'))

        elif parsed.path == '/video_feed':
            try:
                # TCP Nagle 지연 비활성화 -> 프레임 즉시 플러시(무지연)
                self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            except Exception:
                pass
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
            self.send_header('Cache-Control', 'no-cache, no-store, must-revalidate')
            self.send_header('Pragma', 'no-cache')
            self.end_headers()
            last_seq = -1
            try:
                while True:
                    with FRAME_COND:
                        if LATEST_SEQ == last_seq:
                            FRAME_COND.wait(timeout=0.5)
                        seq = LATEST_SEQ
                        jpg = LATEST_JPEG
                    if jpg is not None and seq != last_seq:
                        last_seq = seq
                        header = (
                            b'--frame\r\n'
                            b'Content-Type: image/jpeg\r\n'
                            b'Content-Length: ' + str(len(jpg)).encode() + b'\r\n\r\n'
                        )
                        self.wfile.write(header + jpg + b'\r\n')
                        self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass

        elif parsed.path == '/api/state':
            with LOCK:
                body = json.dumps(STATE, ensure_ascii=False).encode('utf-8')
            self.send_response(200)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.end_headers()
            self.wfile.write(body)

        elif parsed.path == '/api/zone':
            qs = parse_qs(parsed.query)
            zid = int(qs.get('id', ['1'])[0])
            if ROS_NODE_REF and zid in [1, 2, 3]:
                ROS_NODE_REF.select_zone(zid)
            self.send_response(200)
            self.end_headers()

        elif parsed.path == '/api/calib':
            qs = parse_qs(parsed.query)
            try:
                min_a = float(qs.get('min_ang', [STATE['min_angle']])[0])
                max_a = float(qs.get('max_ang', [STATE['max_angle']])[0])
                max_v = float(qs.get('max_val', [STATE['max_val']])[0])
                warn_v = float(qs.get('warn', [STATE['warn_threshold']])[0])
                if ROS_NODE_REF:
                    ROS_NODE_REF.update_calib(min_a, max_a, max_v, warn_v)
            except Exception:
                pass
            self.send_response(200)
            self.end_headers()

        elif parsed.path == '/api/reset':
            if ROS_NODE_REF:
                ROS_NODE_REF.reset_all()
            self.send_response(200)
            self.end_headers()

        else:
            self.send_response(404)
            self.end_headers()


def main():
    global ROS_NODE_REF
    parser = argparse.ArgumentParser()
    parser.add_argument('--topic', type=str, default='/camera/color/image_raw')
    parser.add_argument('--min-angle', type=float, default=45.0)
    parser.add_argument('--max-angle', type=float, default=315.0)
    parser.add_argument('--min-val', type=float, default=0.0)
    parser.add_argument('--max-val', type=float, default=10.0)
    parser.add_argument('--warn', type=float, default=7.5)
    args, unknown = parser.parse_known_args()

    server = ThreadingHTTPServer(('0.0.0.0', 8080), WebHandler)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()

    rclpy.init(args=unknown)
    ROS_NODE_REF = LimoAllInOneNode(
        camera_topic=args.topic,
        min_angle=args.min_angle,
        max_angle=args.max_angle,
        min_val=args.min_val,
        max_val=args.max_val,
        warn_th=args.warn
    )
    try:
        rclpy.spin(ROS_NODE_REF)
    except KeyboardInterrupt:
        pass
    finally:
        ROS_NODE_REF.running = False
        ROS_NODE_REF.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

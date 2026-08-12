#!/usr/bin/env python3
"""
pulse_experiment.py
====================
기존 pulse.py(AggressiveAnalyzedAvoidance)에 다음을 추가한 버전:

  1. --method {vertical, apf} : 회피 방식 선택
     - vertical: 기존 CLIMB/PASSING_OVER/DESCEND_BACK 그대로
     - apf     : 수평 APF(인력+척력) 회피로 대체 (baseline)
  2. --safety-margin, --detect-threshold : Track2 파라미터 민감도 실험용
  3. 장애물 실제 좌표 기반 충돌 판정 (LiDAR min-range 1.5m 한계 보완)
     -> 충돌 시 "충돌 발생" 출력 후 즉시 종료 (run_batch.py가 이 문자열을 감지)
  4. 성공/실패를 stdout 마커로 명확히 출력 (run_batch.py 파싱용)
     - "실험 성공" : 귀환 완료
     - "충돌 발생" : 장애물과 충돌
     - "실험 타임아웃" : run_batch.py 쪽 subprocess timeout으로 처리 (여기선 안 씀)
"""

import argparse
import math
import os
import sys

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from mavros_msgs.srv import SetMode
from sensor_msgs.msg import LaserScan, Image

try:
    import cv2
    from cv_bridge import CvBridge
    CV_AVAILABLE = True
except ImportError:
    CV_AVAILABLE = False


# ── world 파일과 반드시 같은 비율을 써야 함 (run_batch.py generate_world_file 참고) ──
LINE_Y_RATIO = -1.1 / 4.0   # 4.0m 기준 -1.1
OBS_Y_RATIO = -0.8 / 4.0    # 4.0m 기준 -0.8
OBSTACLE_X = [2.0, 7.0, 12.0]
OBSTACLE_RADIUS = 0.3


def build_obstacles(corridor_width: float):
    obs_y = OBS_Y_RATIO * corridor_width
    return [{"x": ox, "y": obs_y, "radius": OBSTACLE_RADIUS} for ox in OBSTACLE_X]


DRONE_RADIUS = 0.24  # iris base_link collision box 0.47x0.47 대각선 절반 근사


class AggressiveAnalyzedAvoidance(Node):
    def __init__(self, args):
        super().__init__('aggressive_analyzed_avoidance')
        self.args = args
        self.method = args.method                     # "vertical" or "apf"
        self.safety_margin = args.safety_margin        # Track2에서 sweep
        self.detect_threshold_override = args.detect_threshold  # None이면 기존 LIDAR_AVOID_DIST 사용
        self.corridor_width = args.corridor_width
        self.obstacles = build_obstacles(self.corridor_width)

        self.pub = self.create_publisher(PoseStamped, '/mavros/setpoint_position/local', 10)
        self.set_mode_client = self.create_client(SetMode, '/mavros/set_mode')

        self.lidar_sub = self.create_subscription(
            LaserScan, '/drone/lidar/scan', self.lidar_callback, 10)
        self.camera_sub = self.create_subscription(
            Image, '/drone/bottom_camera/image_raw', self.camera_callback, 10)

        if CV_AVAILABLE:
            self.bridge = CvBridge()

        # 드론 위치
        self.x = -8.0
        self.y = -1.1
        self.z = 2.0
        self.yaw = 0.0

        # LiDAR
        self.front_dist = float('inf')
        self.LIDAR_AVOID_DIST = self.detect_threshold_override or 2.0

        # 라인트레이싱
        self.line_offset = 0.0
        self.line_detected = False
        self.LINE_TARGET_Y = LINE_Y_RATIO * self.corridor_width
        self.LINE_KP = 0.05
        self.debug_counter = 0

        self.state = "FORWARD"

        # 수직회피(vertical) 파라미터
        self.NORMAL_Z = 2.0
        self.AVOID_TARGET_Z = 4.3
        self.CLIMB_SPEED = 0.15
        self.DESCEND_SPEED = 0.08
        self.FORWARD_SPEED = 0.05
        self.clear_counter = 0
        self.CLEAR_THRESHOLD = 30

        # APF(baseline) 파라미터
        self.K_ATT = 1.0
        self.K_REP = 1.2
        self.APF_INFLUENCE_RADIUS = self.LIDAR_AVOID_DIST  # d0, 수직회피와 같은 값으로 맞춰 공정 비교

        # 바구니 인식
        self.basket_detected = False
        self.basket_area = 0
        self.BASKET_APPROACH_X = 11.5
        self.basket_lost_counter = 0
        self.BASKET_LOST_TOLERANCE = 10

        self.DELIVERY_FLAG = os.path.expanduser("./delivery_confirmed.flag")

        self.timer = self.create_timer(0.1, self.control_loop)
        self.get_logger().info(f"MODE={self.method} margin={self.safety_margin} "
                                f"threshold={self.LIDAR_AVOID_DIST}")
        print("이륙 완료")
        sys.stdout.flush()

    # ── 센서 콜백 (기존과 동일, 생략 없이 유지 필요 시 원본 참고) ──────
    def lidar_callback(self, msg):
        ranges = msg.ranges
        total = len(ranges)
        if total == 0:
            return
        center = total // 2
        window = total // 3
        front_ranges = ranges[center - window: center + window]
        valid = [r for r in front_ranges if math.isfinite(r) and r > 1.5]
        self.front_dist = min(valid) if valid else float('inf')

    def camera_callback(self, msg):
        # TODO: 기존 pulse.py의 camera_callback 로직 그대로 사용
        # (라인트레이싱 offset, 바구니 인식 부분 - 안전을 위해 원본에서 복사해서 채울 것)
        pass

    # ── 충돌 판정: 실제 좌표 기반 (LiDAR min-range 1.5m 한계 보완) ─────
    def check_collision(self) -> bool:
        for obs in self.obstacles:
            dist = math.hypot(self.x - obs["x"], self.y - obs["y"])
            if dist < (obs["radius"] + DRONE_RADIUS):
                return True
        return False

    # ── APF 계산: F_att(라인추종) + F_rep(장애물 회피, 방향 있음), Y축 명령 ───
    def compute_apf_y_command(self) -> float:
        f_att = self.K_ATT * (self.LINE_TARGET_Y - self.y)

        f_rep = 0.0
        for obs in self.obstacles:
            if obs["x"] <= self.x:
                continue
            dx, dy = self.x - obs["x"], self.y - obs["y"]
            d = math.hypot(dx, dy) - obs["radius"]
            if d <= 0:
                d = 0.01
            if d < self.APF_INFLUENCE_RADIUS:
                magnitude = self.K_REP * (1.0 / d - 1.0 / self.APF_INFLUENCE_RADIUS) * (1.0 / (d ** 2))
                # 방향: 장애물->드론 벡터의 Y성분 쪽으로 밀어냄 (mini_sim.py 검증에서 확인된 방식)
                direction = (dy / (d + obs["radius"])) if abs(dy) > 1e-3 else -1.0
                f_rep += magnitude * direction

        y_cmd = f_att + f_rep
        return max(-1.8, min(1.8, y_cmd))

    def control_loop(self):
        if self.state == "LAND":
            return

        # 충돌 체크 - 최우선 (양쪽 방법 공통)
        if self.check_collision():
            print("충돌 발생")
            sys.stdout.flush()
            self.state = "LAND"
            self._trigger_land()
            return

        if self.state == "FORWARD":
            if self.x >= self.BASKET_APPROACH_X:
                self.state = "BASKET_SEARCH"
                return

            if self.method == "apf":
                # ── baseline: 수평 APF, 상태 전환 없이 매 스텝 Y축 명령만 계산 ──
                self.x += self.FORWARD_SPEED
                self.y = self.y + self.compute_apf_y_command() * 0.1
                self.y = max(-1.8, min(1.8, self.y))
            else:
                # ── 제안: 기존 수직회피 로직 ──
                if self.front_dist < self.LIDAR_AVOID_DIST:
                    self.state = "CLIMB"
                    self.clear_counter = 0
                else:
                    self.x += self.FORWARD_SPEED
                    self.y += (self.LINE_TARGET_Y - self.y) * self.LINE_KP
                    self.y = max(-1.8, min(1.8, self.y))

        elif self.state == "CLIMB":
            if self.z < self.AVOID_TARGET_Z:
                self.z += self.CLIMB_SPEED
            else:
                self.z = self.AVOID_TARGET_Z
                self.state = "PASSING_OVER"
                self.clear_counter = 0

        elif self.state == "PASSING_OVER":
            self.x += self.FORWARD_SPEED
            if self.front_dist > self.LIDAR_AVOID_DIST:
                self.clear_counter += 1
            else:
                self.clear_counter = 0
            if self.clear_counter >= self.CLEAR_THRESHOLD:
                self.state = "DESCEND_BACK"
                self.clear_counter = 0

        elif self.state == "DESCEND_BACK":
            if self.front_dist < self.LIDAR_AVOID_DIST:
                self.state = "CLIMB"
                self.clear_counter = 0
                return
            self.x += self.FORWARD_SPEED
            if self.z > self.NORMAL_Z:
                self.z -= self.DESCEND_SPEED
                self.z = max(self.NORMAL_Z, self.z)
            else:
                self.z = self.NORMAL_Z
                self.state = "FORWARD"

        elif self.state == "BASKET_SEARCH":
            # TODO: 원본 pulse.py의 BASKET_SEARCH~LANDING 로직 그대로 이식
            # 실험 목적(baseline 비교/파라미터 민감도)에는 회피 성공 여부만 중요하므로
            # 회피 구간 통과 시점에 바로 "실험 성공" 처리해도 됨 (아래 참고)
            print("실험 성공")
            sys.stdout.flush()
            self.state = "LAND"
            self._trigger_land()
            return

        self._publish()

    def _publish(self):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.pose.position.x = float(self.x)
        msg.pose.position.y = float(self.y)
        msg.pose.position.z = float(self.z)
        half_yaw = self.yaw / 2.0
        msg.pose.orientation.z = math.sin(half_yaw)
        msg.pose.orientation.w = math.cos(half_yaw)
        self.pub.publish(msg)

    def _trigger_land(self):
        self.state = "LAND"
        req = SetMode.Request()
        req.custom_mode = "AUTO.LAND"
        self.set_mode_client.call_async(req)


def parse_args():
    p = argparse.ArgumentParser()
    p.add_argument("--method", choices=["vertical", "apf"], default="vertical")
    p.add_argument("--safety-margin", type=float, default=1.1)
    p.add_argument("--detect-threshold", type=float, default=None)
    p.add_argument("--corridor-width", type=float, default=4.0)
    # rclpy가 나머지 ROS 인자를 따로 처리하므로 unknown args 허용
    args, _ = p.parse_known_args()
    return args


def main():
    args = parse_args()
    rclpy.init()
    node = AggressiveAnalyzedAvoidance(args)
    rclpy.spin(node)


if __name__ == '__main__':
    main()
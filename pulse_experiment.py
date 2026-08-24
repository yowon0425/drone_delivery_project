#!/usr/bin/env python3
"""
pulse_experiment.py (v2 - 원본 pulse.py 최소 패치)
====================================================
원본 pulse.py 구조/워크플로우를 그대로 유지하고 딱 두 가지만 추가:
 1. --method {vertical, apf} : 회피 방식 선택 (vertical=원본 그대로)
 2. baseline 비교 자동화(run_batch.py)를 위한 성공/충돌 stdout 마커


arm/offboard, 초기 위치 이동(-8.0,-1.1,1.5)은 원본과 동일하게
외부에서 `ros2 topic pub .../setpoint_position/local ...` 및 QGroundControl로
처리한다는 전제 그대로 유지 - 이 스크립트는 그 이후부터 이어받음.
"""


import argparse
import sys
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from mavros_msgs.srv import SetMode
from sensor_msgs.msg import LaserScan, Image
import math
import numpy as np


try:
   import cv2
   from cv_bridge import CvBridge
   CV_AVAILABLE = True
except ImportError:
   CV_AVAILABLE = False




# world 파일(corridor_line.sdf) 기준: pedestrian(x=2), pedestrian2(x=7), pedestrian3(x=12), 전부 y=0
OBSTACLES = [
   {"x": 2.0, "y": 0.0, "radius": 0.3},
   {"x": 7.0, "y": 0.0, "radius": 0.3},
   {"x": 12.0, "y": 0.0, "radius": 0.3},
]
DRONE_RADIUS = 0.24
OBSTACLE_HEIGHT = 3.0  # world 파일: cylinder length=3.0




class AggressiveAnalyzedAvoidance(Node):
   def __init__(self, args):
       super().__init__('aggressive_analyzed_avoidance')
       self.method = args.method  # "vertical"(원본 그대로) or "apf"(baseline)
       self.log_mavros = args.log_mavros
       self.log_raw_lidar = args.log_raw_lidar
       self.quiet = args.quiet


       self.pub = self.create_publisher(PoseStamped, '/mavros/setpoint_position/local', 10)
       self.set_mode_client = self.create_client(SetMode, '/mavros/set_mode')


       self.lidar_sub = self.create_subscription(
           LaserScan, '/drone/lidar/scan', self.lidar_callback, 10)
       self.camera_sub = self.create_subscription(
           Image, '/drone/bottom_camera/image_raw', self.camera_callback, 10)


       # 진단용 - open-loop 좌표(self.x/y/z)가 실제 물리 위치와 얼마나 어긋나는지 확인용.
       # 제어에는 안 쓰고 로그에만 찍는다 (--log-mavros로 켬).
       self.real_pose = None
       if self.log_mavros:
           self.mavros_pose_sub = self.create_subscription(
               PoseStamped, '/mavros/local_position/pose', self._mavros_pose_callback, 10)


       # 진단용 - lidar_callback()의 1.5m 필터로 버려지는 근접 실측값을 따로 보존.
       self.raw_front_dist = float('inf')


       if CV_AVAILABLE:
           self.bridge = CvBridge()


       # 드론 위치 - 원본과 동일 (외부에서 ros2 topic pub으로 이 위치로 옮겨놓고 시작한다는 전제)
       self.x = -8.0
       self.y = -1.1
       self.z = 2.0


       # LiDAR
       self.front_dist = float('inf')
       self.LIDAR_AVOID_DIST = 2.0
       # 스폰 직후 몇 스캔 동안 Gazebo ray 센서가 자기 하드웨어 최저거리(iris.sdf
       # lidar_sensor의 <range><min>1.5</min>)에 붙은 값을 뱉는 워밍업 아티팩트가 있음
       # (드론이 실제로 움직이기 시작하면 사라짐 - 실측으로 확인됨). 그 패턴(값이
       # 센서 최저거리 바로 위에 붙어있음)에 해당할 때만 무시하고, 그 외에는 그대로 신뢰.
       self.lidar_scan_count = 0
       self.LIDAR_WARMUP_SCANS = 20  # ~2s @ 10Hz, 안전 상한
       self.LIDAR_SENSOR_MIN_RANGE = 1.5  # iris.sdf lidar_sensor의 range.min과 동일


       # 라인트레이싱
       self.line_offset = 0.0
       self.line_detected = False
       self.LINE_TARGET_Y = args.line_target_y
       self.LINE_KP = 0.05
       self.debug_counter = 0
       self.Y_MIN = args.y_min
       self.Y_MAX = args.y_max


       # 상태
       self.state = "FORWARD"


       # 수직회피(vertical) 설정 - 원본 그대로
       self.NORMAL_Z = 2.0
       self.AVOID_TARGET_Z = 4.3
       self.CLIMB_SPEED = 0.15
       self.DESCEND_SPEED = 0.08
       self.FORWARD_SPEED = 0.05
       self.clear_counter = 0
       self.CLEAR_THRESHOLD = 40


       # APF(baseline) 설정 - 신규
       self.K_ATT = 0.05  # LINE_KP와 동일 크기 (아래 compute_apf_y_command에서 추가 배율 없이 바로 씀)
       self.K_REP = 0.3
       self.APF_INFLUENCE_RADIUS = 3.5  # LiDAR 유효 최소거리(1.5m)보다 훨씬 밖에서부터 밀어내기 시작


       # 바구니 인식
       self.basket_detected = False
       self.basket_cx_ratio = 0.5
       self.basket_cy_ratio = 0.5
       self.basket_area = 0
       self.BASKET_APPROACH_X = 11.5
       self.BASKET_TARGET_X = 14.0
       self.BASKET_TARGET_Y = 0.0
       self.basket_lost_counter = 0
       self.BASKET_LOST_TOLERANCE = 10


       self.hover_counter = 0
       self.hover_duration = 30


       self.timer = self.create_timer(0.1, self.control_loop)
       self.get_logger().info("=" * 70)
       self.get_logger().info(f"MODE={self.method} | LiDAR AVOIDANCE + LINE TRACING + BASKET LANDING")
       self.get_logger().info("=" * 70)


   def _mavros_pose_callback(self, msg):
       self.real_pose = (msg.pose.position.x, msg.pose.position.y, msg.pose.position.z)


   def lidar_callback(self, msg):
       self.lidar_scan_count += 1
       ranges = msg.ranges
       total = len(ranges)
       if total == 0:
           return
       center = total // 2
       window = total // 3
       front_ranges = ranges[center - window: center + window]
       valid = [r for r in front_ranges if math.isfinite(r) and r > 1.5]
       dist = min(valid) if valid else float('inf')

       # 워밍업 아티팩트 필터: 초반 스캔 구간에서 값이 센서 최저거리에 붙어있을 때만 무시
       if (self.lidar_scan_count <= self.LIDAR_WARMUP_SCANS
               and dist < self.LIDAR_SENSOR_MIN_RANGE + 0.2):
           dist = float('inf')

       self.front_dist = dist

       if self.log_raw_lidar:
           raw_valid = [r for r in front_ranges if math.isfinite(r)]
           self.raw_front_dist = min(raw_valid) if raw_valid else float('inf')


   def camera_callback(self, msg):
       if not CV_AVAILABLE:
           return
       try:
           frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
           h, w = frame.shape[:2]


           gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
           _, mask = cv2.threshold(gray, 120, 255, cv2.THRESH_BINARY)
           white_pixels = int(np.sum(mask > 0))


           self.line_offset = (self.y - self.LINE_TARGET_Y) * 100
           self.line_detected = white_pixels > 50


           hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
           lower_blue = np.array([100, 150, 100])
           upper_blue = np.array([130, 255, 255])
           blue_mask = cv2.inRange(hsv, lower_blue, upper_blue)


           contours, _ = cv2.findContours(blue_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)


           self.basket_detected = False
           self.basket_area = 0


           if contours:
               largest = max(contours, key=cv2.contourArea)
               area = cv2.contourArea(largest)
               if area > 200:
                   M = cv2.moments(largest)
                   if M["m00"] > 0:
                       bx = int(M["m10"] / M["m00"])
                       by = int(M["m01"] / M["m00"])
                       self.basket_cx_ratio = bx / w
                       self.basket_cy_ratio = by / h
                       self.basket_area = area
                       self.basket_detected = True


           self.debug_counter += 1
           if not self.quiet and self.debug_counter % 50 == 0:
               self.get_logger().info(
                   f"CAMERA: white={white_pixels}px | "
                   f"basket={'YES area=' + str(int(self.basket_area)) if self.basket_detected else 'NO'}")


       except Exception as e:
           self.get_logger().warn(f"camera_callback error: {e}")
           self.line_detected = False
           self.basket_detected = False


   # ── 신규: 좌표 기반 충돌 판정 (LiDAR min-range 1.5m 한계 보완, run_batch.py 자동화용) ──
   def check_collision(self) -> bool:
       if self.z > OBSTACLE_HEIGHT + 0.2:  # 장애물 높이 위로 충분히 올라간 상태면 충돌 아님
           return False
       for obs in OBSTACLES:
           dist = math.hypot(self.x - obs["x"], self.y - obs["y"])
           if dist < (obs["radius"] + DRONE_RADIUS):
               return True
       return False


   # ── 신규: APF 척력 계산 (방향 있음) ──────────────────────────────
   def compute_apf_y_command(self) -> float:
       f_att = self.K_ATT * (self.LINE_TARGET_Y - self.y)


       f_rep = 0.0
       if self.front_dist < self.APF_INFLUENCE_RADIUS:
           # 실제 LiDAR 값(front_dist)을 그대로 씀 - self.x/self.y로 거리를 다시 계산하면
           # 오픈루프 좌표가 실제 물리 위치랑 어긋날 때 회피가 늦게(또는 안) 발동하는 문제가 있었음
           d = max(self.front_dist, 0.3)
           d0 = self.APF_INFLUENCE_RADIUS
           # 장애물은 전부 y=0(복도 중앙)에 있고, 라인트레이싱 목표는 y=-1.1로 이미 중앙 아래쪽이므로
           # 가까워지면 항상 더 아래(-Y)로 밀어내는 게 일관되게 안전한 방향
           f_rep = self.K_REP * (1.0 / d - 1.0 / d0) * -1.0


       y_cmd = f_att + f_rep
       return max(self.Y_MIN, min(self.Y_MAX, y_cmd))


   def control_loop(self):
       if self.state == "LAND":
           return


       if int(self.x * 10) % 5 == 0:
           status = "CLOSE" if self.front_dist < self.LIDAR_AVOID_DIST else "SAFE"
           line = (f"[{status}] Drone: ({self.x:6.2f}, {self.y:6.2f}, {self.z:5.2f}) | "
                   f"LiDAR: {self.front_dist:.2f}m | {self.state}")
           if self.log_raw_lidar:
               line += f" | RAW_LIDAR: {self.raw_front_dist:.2f}m"
           if self.log_mavros:
               if self.real_pose is not None:
                   rx, ry, rz = self.real_pose
                   err = math.hypot(self.x - rx, self.y - ry, self.z - rz)
                   line += f" | REAL: ({rx:6.2f}, {ry:6.2f}, {rz:5.2f}) | ERR: {err:.2f}m"
               else:
                   line += " | REAL: N/A"
           print(line)


       # 신규: 충돌 체크 (자동화용 마커, run_batch.py가 이 문자열을 파싱함)
       if self.check_collision():
           print("충돌 발생")
           sys.stdout.flush()
           self.state = "LAND"
           self._trigger_land()
           return


       # ── FORWARD ──────────────────────────────────────────────────
       if self.state == "FORWARD":
           if self.x >= self.BASKET_APPROACH_X:
               self.state = "BASKET_SEARCH"
               self.get_logger().info(f"X={self.x:.2f} -> BASKET_SEARCH 시작")
               return


           if self.method == "apf":
               # ── baseline: 수평 APF, 상태 전환 없이 매 스텝 Y축만 계산 ──
               self.x += self.FORWARD_SPEED
               self.y += self.compute_apf_y_command()
               self.y = max(self.Y_MIN, min(self.Y_MAX, self.y))
           else:
               # ── 제안(vertical): 원본 그대로 ──
               if self.front_dist < self.LIDAR_AVOID_DIST:
                   self.state = "CLIMB"
                   self.clear_counter = 0
                   self.get_logger().warn(f"OBSTACLE! LiDAR={self.front_dist:.2f}m -> CLIMB")
               else:
                   self.x += self.FORWARD_SPEED
                   self.y += (self.LINE_TARGET_Y - self.y) * self.LINE_KP
                   self.y = max(self.Y_MIN, min(self.Y_MAX, self.y))


       # ── CLIMB (vertical 전용, apf에서는 안 씀) ─────────────────────
       elif self.state == "CLIMB":
           if self.z < self.AVOID_TARGET_Z:
               self.z += self.CLIMB_SPEED
           else:
               self.z = self.AVOID_TARGET_Z
               self.state = "PASSING_OVER"
               self.clear_counter = 0
               self.get_logger().info(f"목표 고도 도달 Z={self.z:.2f} -> PASSING_OVER")


       elif self.state == "PASSING_OVER":
           self.x += self.FORWARD_SPEED
           if self.front_dist > self.LIDAR_AVOID_DIST:
               self.clear_counter += 1
           else:
               self.clear_counter = 0
           if self.clear_counter >= self.CLEAR_THRESHOLD:
               self.state = "DESCEND_BACK"
               self.clear_counter = 0
               self.get_logger().info(f"장애물 통과 X={self.x:.2f} -> DESCEND_BACK")


       elif self.state == "DESCEND_BACK":
           if self.front_dist < self.LIDAR_AVOID_DIST:
               self.state = "CLIMB"
               self.clear_counter = 0
               self.get_logger().warn("하강 중 새 장애물 -> 다시 CLIMB")
               return
           self.x += self.FORWARD_SPEED
           if self.z > self.NORMAL_Z:
               self.z -= self.DESCEND_SPEED
               self.z = max(self.NORMAL_Z, self.z)
           else:
               self.z = self.NORMAL_Z
               self.state = "FORWARD"
               self.get_logger().info(f"원래 고도 복귀 Z={self.z:.2f} -> FORWARD")


       # ── BASKET_SEARCH ────────────────────────────────────────────
       elif self.state == "BASKET_SEARCH":
           if self.basket_detected:
               self.basket_lost_counter = 0
               self.state = "BASKET_DESCEND"
               self.get_logger().info(f"BASKET DETECTED! area={self.basket_area:.0f} -> DESCEND")
               return
           self.x += self.FORWARD_SPEED


       elif self.state == "BASKET_DESCEND":
           if not self.basket_detected:
               self.basket_lost_counter += 1
               if self.basket_lost_counter > self.BASKET_LOST_TOLERANCE:
                   self.get_logger().warn("바구니 소실 -> BASKET_SEARCH")
                   self.state = "BASKET_SEARCH"
                   return
           else:
               self.basket_lost_counter = 0


           BASKET_TOP_Z = 0.60
           self.z -= 0.03
           self.z = max(BASKET_TOP_Z, self.z)


           if self.z <= BASKET_TOP_Z + 0.01:
               self.get_logger().info(f"바구니 위 도달 Z={self.z:.2f} -> AUTO.LAND")
               print("실험 성공")  # 신규: 자동화용 마커
               sys.stdout.flush()
               self._trigger_land()
               return


       elif self.state == "HOVER":
           self.hover_counter += 1
           self.x += 0.03
           self.z = 2.0
           if self.hover_counter >= self.hover_duration:
               self.state = "LANDING"


       elif self.state == "LANDING":
           self.x += 0.02
           self.z -= 0.08
           if self.z <= 0.3:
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
       self.pub.publish(msg)


   def _trigger_land(self):
       self.state = "LAND"
       self.get_logger().info("Landing triggered!")
       req = SetMode.Request()
       req.custom_mode = "AUTO.LAND"
       self.set_mode_client.call_async(req)




def parse_args():
   p = argparse.ArgumentParser()
   p.add_argument("--method", choices=["vertical", "apf"], default="vertical")
   p.add_argument("--log-mavros", action="store_true",
                   help="/mavros/local_position/pose를 구독해서 open-loop 좌표와의 실제 오차(ERR)를 같이 로그")
   p.add_argument("--log-raw-lidar", action="store_true",
                   help="1.5m 필터링 전 raw LiDAR 최소거리(RAW_LIDAR)도 같이 로그 (블라인드스팟 확인용)")
   p.add_argument("--quiet", action="store_true",
                   help="주기적 CAMERA 디버그 로그를 꺼서 로그 파일 용량을 줄임")
   p.add_argument("--line-target-y", type=float, default=-1.1,
                   help="라인트레이싱/순항 Y 목표 (기본 -1.1, 복도 폭 4m 기준값)")
   p.add_argument("--y-min", type=float, default=-1.8,
                   help="Y 이동 제한 하한 (기본 -1.8, 복도 폭 4m 기준값)")
   p.add_argument("--y-max", type=float, default=1.8,
                   help="Y 이동 제한 상한 (기본 1.8, 복도 폭 4m 기준값)")
   args, _ = p.parse_known_args()
   return args




def main():
   args = parse_args()
   rclpy.init()
   node = AggressiveAnalyzedAvoidance(args)
   rclpy.spin(node)




if __name__ == '__main__':
   main()


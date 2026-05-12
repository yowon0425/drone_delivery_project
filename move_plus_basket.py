#!/usr/bin/env python3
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








class AggressiveAnalyzedAvoidance(Node):
 def __init__(self):
     super().__init__('aggressive_analyzed_avoidance')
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




     # LiDAR
     self.front_dist = float('inf')
     self.LIDAR_AVOID_DIST = 2.0




     # 라인트레이싱
     self.line_offset = 0.0
     self.line_detected = False
     self.LINE_TARGET_Y = -1.1
     self.LINE_KP = 0.05
     self.debug_counter = 0




     # 상태
     self.state = "FORWARD"




     # [변경] 회피 설정: Y축 옆이동 → Z축 상승/하강
     self.NORMAL_Z = 2.0              # 평상시 비행 고도
     self.AVOID_TARGET_Z = 5.0       # 장애물 회피 시 올라갈 고도
     self.CLIMB_SPEED = 0.15          # 상승 속도 (0.1초마다 0.15m)
     self.DESCEND_SPEED = 0.08        # 하강 속도
     self.FORWARD_SPEED = 0.05




     self.clear_counter = 0
     self.CLEAR_THRESHOLD = 30




     # 바구니 인식 관련 변수
     self.basket_detected = False
     self.basket_cx_ratio = 0.5
     self.basket_cy_ratio = 0.5
     self.basket_area = 0
     self.BASKET_APPROACH_X = 11.5
     self.BASKET_TARGET_X = 14.0
     self.BASKET_TARGET_Y = 0.0
     self.basket_lost_counter = 0
     self.BASKET_LOST_TOLERANCE = 10




     # 착지
     self.hover_counter = 0
     self.hover_duration = 30




     self.timer = self.create_timer(0.1, self.control_loop)
     self.get_logger().info("=" * 70)
     self.get_logger().info("LiDAR AVOIDANCE (CLIMB OVER) + LINE TRACING + BASKET LANDING")
     self.get_logger().info("=" * 70)




 def lidar_callback(self, msg):
     ranges = msg.ranges
     total = len(ranges)
     if total == 0:
         return
     center = total // 2
     window = total // 3
     front_ranges = ranges[center - window : center + window]
     valid = [r for r in front_ranges if math.isfinite(r) and r > 1.5]
     self.front_dist = min(valid) if valid else float('inf')




 def camera_callback(self, msg):
     if not CV_AVAILABLE:
         return
     try:
         frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
         h, w = frame.shape[:2]




         # 라인 트레이싱 (흰색 감지)
         gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
         _, mask = cv2.threshold(gray, 120, 255, cv2.THRESH_BINARY)
         white_pixels = int(np.sum(mask > 0))




         self.line_offset = (self.y - self.LINE_TARGET_Y) * 100
         self.line_detected = white_pixels > 50




         # 바구니 인식: HSV에서 파란색 마스크 추출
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




         # 시각화
         vis = frame.copy()
         mask_color = np.zeros_like(vis)
         mask_color[mask > 0] = (0, 255, 0)
         vis = cv2.addWeighted(vis, 0.7, mask_color, 0.3, 0)




         blue_color = np.zeros_like(vis)
         blue_color[blue_mask > 0] = (255, 100, 0)
         vis = cv2.addWeighted(vis, 0.8, blue_color, 0.2, 0)




         cx = w // 2
         cy = h // 2
         cv2.line(vis, (cx, 0), (cx, h), (255, 255, 0), 2)
         cv2.line(vis, (0, cy), (w, cy), (255, 255, 0), 1)




         line_cx = int(cx - self.line_offset)
         line_cx = max(5, min(w - 5, line_cx))
         cv2.line(vis, (line_cx, 0), (line_cx, h), (0, 0, 255), 2)




         if self.basket_detected:
             cv2.drawContours(vis, [largest], -1, (0, 255, 255), 2)
             bx_px = int(self.basket_cx_ratio * w)
             by_px = int(self.basket_cy_ratio * h)
             cv2.circle(vis, (bx_px, by_px), 8, (0, 255, 255), -1)
             cv2.line(vis, (cx, cy), (bx_px, by_px), (0, 255, 255), 2)




         state_colors = {
             "FORWARD": (0, 255, 0),
             "CLIMB": (0, 165, 255),          # [변경] 상승
             "PASSING_OVER": (0, 100, 255),   # [변경] 장애물 위 통과
             "DESCEND_BACK": (255, 255, 0),   # [변경] 하강 복귀
             "BASKET_SEARCH": (255, 0, 255),
             "BASKET_DESCEND": (255, 128, 0),
             "HOVER": (255, 0, 255),
             "LANDING": (0, 0, 255),
         }
         state_color = state_colors.get(self.state, (255, 255, 255))




         cv2.putText(vis, f"STATE: {self.state}", (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, state_color, 2)
         cv2.putText(vis, f"OFFSET: {self.line_offset:+.1f}px", (10, 50),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
         lidar_color = (0, 0, 255) if self.front_dist < self.LIDAR_AVOID_DIST else (0, 255, 0)
         lidar_text = f"LiDAR: {self.front_dist:.2f}m" if self.front_dist < 99 else "LiDAR: CLEAR"
         cv2.putText(vis, lidar_text, (10, 75),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, lidar_color, 2)
         cv2.putText(vis, f"POS: ({self.x:.1f}, {self.y:.2f}, {self.z:.1f})", (10, 100),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)




         basket_color = (0, 255, 255) if self.basket_detected else (100, 100, 100)
         basket_text = (f"BASKET: area={self.basket_area:.0f} "
                        f"cx={self.basket_cx_ratio:.2f} cy={self.basket_cy_ratio:.2f}"
                        if self.basket_detected else "BASKET: NOT FOUND")
         cv2.putText(vis, basket_text, (10, 125),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, basket_color, 1)




         cv2.imshow("Line Tracing + Basket Landing", vis)
         cv2.waitKey(1)




         self.debug_counter += 1
         if self.debug_counter % 50 == 0:
             self.get_logger().info(
                 f"CAMERA: white={white_pixels}px | "
                 f"basket={'YES area=' + str(int(self.basket_area)) if self.basket_detected else 'NO'} "
                 f"cx={self.basket_cx_ratio:.2f}")




     except Exception as e:
         self.get_logger().warn(f"camera_callback error: {e}")
         self.line_detected = False
         self.basket_detected = False




 def control_loop(self):
     if self.state == "LAND":
         return




     if int(self.x * 10) % 5 == 0:
         status = "⚠️ CLOSE!" if self.front_dist < self.LIDAR_AVOID_DIST else "✅ SAFE"
         line_info = f"offset={self.line_offset:.1f}px" if self.line_detected else "NO LINE"
         basket_info = f"basket_area={self.basket_area:.0f}" if self.basket_detected else "NO BASKET"
         print(f"[📡 {status}] Drone: ({self.x:6.2f}, {self.y:6.2f}, {self.z:5.2f}) | "
               f"LiDAR: {self.front_dist:.2f}m | {line_info} | {basket_info} | {self.state}")




     # ── FORWARD ──────────────────────────────────────────────────────────
     if self.state == "FORWARD":
         if self.x >= self.BASKET_APPROACH_X:
             self.state = "BASKET_SEARCH"
             self.get_logger().info(f"🔵 X={self.x:.2f} → BASKET_SEARCH 시작")
             return




         if self.front_dist < self.LIDAR_AVOID_DIST:
             self.state = "CLIMB"
             self.clear_counter = 0
             self.get_logger().warn(
                 f"🔴 OBSTACLE! LiDAR={self.front_dist:.2f}m → CLIMB (위로 회피)")
         else:
             self.x += self.FORWARD_SPEED
             self.y += (self.LINE_TARGET_Y - self.y) * self.LINE_KP
             self.y = max(-1.8, min(1.8, self.y))




     # ── [변경] CLIMB: 장애물 감지 → 위로 상승 ────────────────────────────
     elif self.state == "CLIMB":
         if self.z < self.AVOID_TARGET_Z:
             self.z += self.CLIMB_SPEED
             self.get_logger().info(
                 f"⬆️  상승 중 Z={self.z:.2f}") if self.debug_counter % 10 == 0 else None
         else:
             self.z = self.AVOID_TARGET_Z
             self.state = "PASSING_OVER"
             self.clear_counter = 0
             self.get_logger().info(f"✅ 목표 고도 도달 Z={self.z:.2f} → PASSING_OVER")




     # ── [변경] PASSING_OVER: 높은 고도로 장애물 위 전진 ──────────────────
     elif self.state == "PASSING_OVER":
         self.x += self.FORWARD_SPEED




         if self.front_dist > self.LIDAR_AVOID_DIST:
             self.clear_counter += 1
         else:
             self.clear_counter = 0




         if self.clear_counter >= self.CLEAR_THRESHOLD:
             self.state = "DESCEND_BACK"
             self.clear_counter = 0
             self.get_logger().info(f"🟢 장애물 통과 X={self.x:.2f} → DESCEND_BACK")




     # ── [변경] DESCEND_BACK: 장애물 통과 후 원래 고도로 하강 ─────────────
     elif self.state == "DESCEND_BACK":
         if self.front_dist < self.LIDAR_AVOID_DIST:
             # 하강 중에 또 장애물이면 다시 올라감
             self.state = "CLIMB"
             self.clear_counter = 0
             self.get_logger().warn(f"🔴 하강 중 새 장애물 → 다시 CLIMB")
             return




         self.x += self.FORWARD_SPEED




         if self.z > self.NORMAL_Z:
             self.z -= self.DESCEND_SPEED
             self.z = max(self.NORMAL_Z, self.z)
         else:
             self.z = self.NORMAL_Z
             self.state = "FORWARD"
             self.get_logger().info(f"✅ 원래 고도 복귀 Z={self.z:.2f} → FORWARD")




     # ── BASKET_SEARCH ─────────────────────────────────────────────────────
     elif self.state == "BASKET_SEARCH":
         if self.basket_detected:
             self.basket_lost_counter = 0
             self.state = "BASKET_DESCEND"
             self.get_logger().info(
                 f"🔵 BASKET DETECTED! area={self.basket_area:.0f} "
                 f"pos=({self.x:.2f},{self.y:.2f}) → 즉시 DESCEND")
             return




         self.x += self.FORWARD_SPEED
         self.get_logger().info(f"🔍 바구니 탐색 중... X={self.x:.2f}") if \
             self.debug_counter % 20 == 0 else None




     # ── BASKET_DESCEND ────────────────────────────────────────────────────
     elif self.state == "BASKET_DESCEND":
         if not self.basket_detected:
             self.basket_lost_counter += 1
             if self.basket_lost_counter > self.BASKET_LOST_TOLERANCE:
                 self.get_logger().warn(
                     f"🟡 바구니 {self.basket_lost_counter}프레임 소실 → BASKET_SEARCH")
                 self.state = "BASKET_SEARCH"
                 return
         else:
             self.basket_lost_counter = 0




         BASKET_TOP_Z = 0.60
         self.z -= 0.03
         self.z = max(BASKET_TOP_Z, self.z)




         self.get_logger().info(
             f"⬇️  하강 중 Z={self.z:.2f} area={self.basket_area:.0f}") if \
             self.debug_counter % 10 == 0 else None




         if self.z <= BASKET_TOP_Z + 0.01:
             self.get_logger().info(f"🛬 바구니 위 도달 Z={self.z:.2f} → AUTO.LAND")
             self._trigger_land()
             return




     # ── HOVER (미사용, 유지) ───────────────────────────────────────────────
     elif self.state == "HOVER":
         self.hover_counter += 1
         self.x += 0.03
         self.z = 2.0
         if self.hover_counter >= self.hover_duration:
             self.state = "LANDING"
             self.get_logger().info(f"🔴 LANDING START")




     # ── LANDING ───────────────────────────────────────────────────────────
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
     self.get_logger().info("🛬 Landing triggered!")
     req = SetMode.Request()
     req.custom_mode = "AUTO.LAND"
     self.set_mode_client.call_async(req)








def main():
 rclpy.init()
 node = AggressiveAnalyzedAvoidance()
 rclpy.spin(node)








if __name__ == '__main__':
 main()


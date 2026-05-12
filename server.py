#!/usr/bin/env python3
"""
server.py
=========
Android 앱 ↔ 드론 비행 코드 연결 서버 (FastAPI)
Tailscale: https://pc-oyj-1.taila2e247.ts.net

배송 완료 흐름:
  앱 → POST /confirm_delivery
  → server: DELIVERY_FLAG 파일 생성
  → line_tracer_final.py: 파일 감지 → 착륙
  → server: status = RETURNING
"""

import subprocess
import threading
import time
import os
from fastapi import FastAPI
from fastapi.responses import Response
from fastapi.middleware.cors import CORSMiddleware
from pydantic import BaseModel
from typing import Optional

app = FastAPI()

app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_methods=["*"],
    allow_headers=["*"],
)

# ─── 경로 설정 ────────────────────────────────────────────────
TRACER_SCRIPT = os.path.expanduser("./pulse.py")
DELIVERY_FLAG = os.path.expanduser("./delivery_confirmed.flag")

# ─── 전역 상태 ────────────────────────────────────────────────
mission_state = {
    "status":           "IDLE",
    "battery":          100,
    "current_location": {"x": 0, "y": 50},
    "eta":              "",
    "mission_id":       None,
    "updated_at_ms":    None,
    "message":          "",
    "buzzer_detected":  False,
    "product":          None,
    "location":         None,
    "cancelled":        False,
}

flight_process: Optional[subprocess.Popen] = None
flight_thread:  Optional[threading.Thread] = None


# ─── 비행 코드 실행 ───────────────────────────────────────────
def run_flight():
    global flight_process

    # 플래그 파일 초기화
    if os.path.exists(DELIVERY_FLAG):
        os.remove(DELIVERY_FLAG)

    mission_state["status"]        = "MOVING"
    mission_state["updated_at_ms"] = int(time.time() * 1000)
    mission_state["message"]       = "비행 시작"

    try:
        flight_process = subprocess.Popen(
            ["python3", "-u", TRACER_SCRIPT],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True
        )

        for line in flight_process.stdout:
            line = line.strip()
            print(f"[TRACER] {line}")

            if "이륙 완료" in line:
                mission_state["status"]  = "MOVING"
                mission_state["message"] = "이륙 완료, 전진 중"
            elif "회피중" in line:
                mission_state["message"] = "장애물 회피 중"
            elif "목적지 도달" in line:
                mission_state["status"]  = "DELIVERING"
                mission_state["message"] = "목적지 도달 — 수령 대기 중"
            elif "배송 완료 확인" in line:
                mission_state["status"]  = "RETURNING"
                mission_state["message"] = "배송 완료, 귀환 중"
            elif "귀환 완료" in line:
                mission_state["message"] = "귀환 완료"

            # X/Y 위치 파싱 (-18~12 → 0~100%)
            if "드론(" in line:
                try:
                    coord = line.split("드론(")[1].split(")")[0]
                    raw_x = float(coord.split(",")[0])
                    raw_y = float(coord.split(",")[1])
                    pct_x = int((raw_x + 18) / 30 * 100)
                    pct_y = int((raw_y + 3)  /  9 * 100)
                    mission_state["current_location"]["x"] = max(0, min(100, pct_x))
                    mission_state["current_location"]["y"] = max(0, min(100, pct_y))
                    mission_state["updated_at_ms"] = int(time.time() * 1000)

                    remaining = max(0, (12.0 - raw_x) / (0.06 * 10))
                    mins = int(remaining // 60)
                    secs = int(remaining % 60)
                    mission_state["eta"] = f"{mins}분 {secs}초" if mins > 0 else f"{secs}초"
                except Exception:
                    pass

        flight_process.wait()
        if mission_state.get("cancelled"):
            mission_state["status"] = "IDLE"
            mission_state["message"] = "비행 취소됨"
            mission_state["cancelled"] = False
        elif flight_process.returncode == 0:
            mission_state["status"]  = "IDLE"
            mission_state["message"] = "임무 완료"
        else:
            mission_state["status"]  = "ERROR"
            mission_state["message"] = f"오류 (code={flight_process.returncode})"

    except FileNotFoundError:
        mission_state["status"]  = "ERROR"
        mission_state["message"] = f"스크립트 없음: {TRACER_SCRIPT}"
    except Exception as e:
        mission_state["status"]  = "ERROR"
        mission_state["message"] = str(e)
    finally:
        mission_state["updated_at_ms"] = int(time.time() * 1000)
        flight_process = None


# ─── 엔드포인트 ───────────────────────────────────────────────

@app.get("/health")
def health():
    return {"ok": True, "ts_ms": int(time.time() * 1000)}


@app.post("/start")
def start():
    global flight_thread, flight_process
    
    # 기존 비행 강제 종료 (초간단 재시작)
    if flight_process is not None:
        flight_process.terminate()
        try:
            flight_process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            flight_process.kill()
    if flight_thread and flight_thread.is_alive():
        flight_thread.join(timeout=2)

    mission_state["status"] = "IDLE"
    flight_thread = threading.Thread(target=run_flight, daemon=True)
    flight_thread.start()
    return {"ok": True, "message": "비행 강제 재시작 완료"}


class OrderRequest(BaseModel):
    product: str
    location: str
    eta_minutes: Optional[int] = None


@app.post("/order")
def order(req: OrderRequest):
    global flight_thread, flight_process

    # 기존 비행이 있으면 강제 종료 (초간단 재시작)
    if flight_process is not None:
        flight_process.terminate()
        try:
            flight_process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            flight_process.kill()
    if flight_thread and flight_thread.is_alive():
        flight_thread.join(timeout=2)

    mission_state["product"]    = req.product
    mission_state["location"]   = req.location
    mission_state["mission_id"] = f"M{int(time.time())}"
    mission_state["message"]    = f"{req.product} → {req.location} 배송 준비"
    if req.eta_minutes:
        mission_state["eta"] = f"{req.eta_minutes}분"
        
    mission_state["status"] = "IDLE"
    flight_thread = threading.Thread(target=run_flight, daemon=True)
    flight_thread.start()

    return {
        "ok":         True,
        "mission_id": mission_state["mission_id"],
        "message":    mission_state["message"],
    }


@app.post("/cancel")
def cancel():
    global flight_process
    mission_state["cancelled"] = True
    if flight_process is not None:
        flight_process.terminate()
        try:
            flight_process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            flight_process.kill()
    else:
        mission_state["status"] = "IDLE"
        mission_state["message"] = "비행 취소됨"
        mission_state["cancelled"] = False
    
    return {"ok": True, "message": "비행 취소됨"}


@app.get("/status")
def status():
    return {
        "status":           mission_state["status"],
        "battery":          mission_state["battery"],
        "current_location": mission_state["current_location"],
        "eta":              mission_state["eta"],
        "message":          mission_state["message"],
        "mission_id":       mission_state["mission_id"],
        "updated_at_ms":    mission_state["updated_at_ms"],
    }


@app.get("/buzzer")
def buzzer():
    return {
        "detected": mission_state["buzzer_detected"],
        "message":  "부저 감지됨" if mission_state["buzzer_detected"] else "정상",
    }


@app.post("/confirm_delivery")
def confirm_delivery():
    """
    앱 '받았어요' 버튼
    → delivery_confirmed.flag 파일 생성
    → line_tracer_final.py 가 파일 감지 후 착륙
    """
    if mission_state["status"] != "DELIVERING":
        return {"ok": False, "message": "현재 배송 중이 아닙니다."}

    with open(DELIVERY_FLAG, "w") as f:
        f.write(str(time.time()))

    mission_state["status"]        = "RETURNING"
    mission_state["message"]       = "배송 완료 확인됨 — 착륙 중"
    mission_state["updated_at_ms"] = int(time.time() * 1000)

    return {"ok": True, "message": "배송 완료 확인됨"}


@app.get("/camera/frame")
def camera_frame(cb: Optional[int] = None):
    try:
        result = subprocess.run(
            ["gz", "topic", "-e", "-d", "1",
             "-t", "/gazebo/school/iris_with_cam/camera_link/down_cam/image"],
            capture_output=True, timeout=2
        )
        if result.returncode == 0 and result.stdout:
            return Response(content=result.stdout, media_type="image/jpeg")
    except Exception:
        pass

    empty = bytes([
        0x89,0x50,0x4E,0x47,0x0D,0x0A,0x1A,0x0A,
        0x00,0x00,0x00,0x0D,0x49,0x48,0x44,0x52,
        0x00,0x00,0x00,0x01,0x00,0x00,0x00,0x01,
        0x08,0x02,0x00,0x00,0x00,0x90,0x77,0x53,
        0xDE,0x00,0x00,0x00,0x0C,0x49,0x44,0x41,
        0x54,0x08,0xD7,0x63,0xF8,0xCF,0xC0,0x00,
        0x00,0x00,0x02,0x00,0x01,0xE2,0x21,0xBC,
        0x33,0x00,0x00,0x00,0x00,0x49,0x45,0x4E,
        0x44,0xAE,0x42,0x60,0x82
    ])
    return Response(content=empty, media_type="image/png")


if __name__ == "__main__":
    import uvicorn
    print("=" * 50)
    print("  드론 서버 시작")
    print(f"  비행 스크립트: {TRACER_SCRIPT}")
    print(f"  배송 완료 플래그: {DELIVERY_FLAG}")
    print("=" * 50)
    uvicorn.run(app, host="0.0.0.0", port=8000)


새로운 pulse

#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from mavros_msgs.srv import SetMode
from sensor_msgs.msg import LaserScan, Image
import math
import numpy as np
import os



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
      self.yaw = 0.0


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
      self.AVOID_TARGET_Z = 4.3       # 장애물 회피 시 올라갈 고도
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
      
      self.DELIVERY_FLAG = os.path.expanduser("./delivery_confirmed.flag")
      print("이륙 완료")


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
          print(f"[📡 {status}] 드론({self.x:6.2f}, {self.y:6.2f}, {self.z:5.2f}) | "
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
              self.get_logger().info(f"🛬 바구니 위 도달 Z={self.z:.2f} → WAIT_DELIVERY")
              print("목적지 도달")
              self.state = "WAIT_DELIVERY"


      # ── WAIT_DELIVERY ──────────────────────────────────────────────────────
      elif self.state == "WAIT_DELIVERY":
          if os.path.exists(self.DELIVERY_FLAG):
              print("배송 완료 확인")
              self.yaw = math.pi  # 180도 회전
              self.turn_counter = 0
              self.state = "RETURN_TURN"

      # ── RETURN_TURN ────────────────────────────────────────────────────────
      elif self.state == "RETURN_TURN":
          self.turn_counter += 1
          if self.turn_counter > 20: # 2초 대기 (회전 완료)
              self.state = "RETURN_FORWARD"
              self.get_logger().info("🔄 180도 회전 완료, 귀환 전진 시작")

      # ── RETURN_FORWARD ─────────────────────────────────────────────────────
      elif self.state == "RETURN_FORWARD":
          if self.x <= -8.0:
              self.x = -8.0
              print("귀환 완료")
              self._trigger_land()
              return

          if self.front_dist < self.LIDAR_AVOID_DIST:
              self.state = "RETURN_CLIMB_AVOID"
              self.clear_counter = 0
              self.get_logger().warn(f"🔴 귀환 중 장애물 감지! LiDAR={self.front_dist:.2f}m → RETURN_CLIMB_AVOID")
          else:
              self.x -= self.FORWARD_SPEED  # 음의 방향으로 이동
              self.y += (-1.1 - self.y) * 0.05  # 원위치 Y로 보정

      # ── RETURN_CLIMB_AVOID ─────────────────────────────────────────────────
      elif self.state == "RETURN_CLIMB_AVOID":
          if self.z < self.AVOID_TARGET_Z:
              self.z += self.CLIMB_SPEED
          else:
              self.z = self.AVOID_TARGET_Z
              self.state = "RETURN_PASSING_OVER"
              self.clear_counter = 0

      # ── RETURN_PASSING_OVER ────────────────────────────────────────────────
      elif self.state == "RETURN_PASSING_OVER":
          self.x -= self.FORWARD_SPEED

          if self.front_dist > self.LIDAR_AVOID_DIST:
              self.clear_counter += 1
          else:
              self.clear_counter = 0

          if self.clear_counter >= self.CLEAR_THRESHOLD:
              self.state = "RETURN_DESCEND_BACK"
              self.clear_counter = 0

      # ── RETURN_DESCEND_BACK ────────────────────────────────────────────────
      elif self.state == "RETURN_DESCEND_BACK":
          if self.front_dist < self.LIDAR_AVOID_DIST:
              self.state = "RETURN_CLIMB_AVOID"
              self.clear_counter = 0
              return

          self.x -= self.FORWARD_SPEED

          if self.z > self.NORMAL_Z:
              self.z -= self.DESCEND_SPEED
              self.z = max(self.NORMAL_Z, self.z)
          else:
              self.z = self.NORMAL_Z
              self.state = "RETURN_FORWARD"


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
      
      half_yaw = self.yaw / 2.0
      msg.pose.orientation.x = 0.0
      msg.pose.orientation.y = 0.0
      msg.pose.orientation.z = math.sin(half_yaw)
      msg.pose.orientation.w = math.cos(half_yaw)
      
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



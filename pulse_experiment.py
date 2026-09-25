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
import random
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




# world 파일(main.world) 기준: pedestrian(x=2), pedestrian2(x=7), pedestrian3(x=12), 전부 y=0
# name = Gazebo /model_states 상의 모델 이름 (물리엔진 기반 충돌 판정에 사용)
OBSTACLES = [
   {"name": "pedestrian",  "x": 2.0,  "y": 0.0, "radius": 0.3},
   {"name": "pedestrian2", "x": 7.0,  "y": 0.0, "radius": 0.3},
   {"name": "pedestrian3", "x": 12.0, "y": 0.0, "radius": 0.3},
]
DRONE_RADIUS = 0.24
OBSTACLE_HEIGHT = 3.0  # world 파일: cylinder length=3.0

# main.world 벽/천장 (물리엔진 충돌 대상). 벽 y위치는 복도 폭에 따라 달라지므로
# --corridor-half-width로 받고, 두께/천장은 고정.
CORRIDOR_WALL_THICKNESS = 0.2   # wall_left/right box y-size
CEILING_Z = 5.0                 # ceiling link z
CEILING_THICKNESS = 0.05        # ceiling box z-size

# libgazebo_ros_state.so(main.world에 로드됨)가 퍼블리시하는 /model_states.
# 없으면(플러그인 미로드 등) open-loop 좌표 기반 판정으로 자동 폴백.
try:
   from gazebo_msgs.msg import ModelStates
   GAZEBO_STATE_AVAILABLE = True
except ImportError:
   GAZEBO_STATE_AVAILABLE = False




class AggressiveAnalyzedAvoidance(Node):
   def __init__(self, args):
       super().__init__('aggressive_analyzed_avoidance')
       self.method = args.method  # "vertical"(원본 그대로) or "apf"(baseline)
       self.log_mavros = args.log_mavros
       self.log_raw_lidar = args.log_raw_lidar
       self.quiet = args.quiet
       self.collision_source = args.collision_source  # "auto" | "gazebo" | "openloop"
       self.drone_model_name = args.drone_model
       self.corridor_half_width = args.corridor_half_width  # 벽 충돌 판정용 (H2에서 폭 바뀜)
       # self.x/y는 world 좌표(장애물 x=2,7,12과 같은 프레임). setpoint는 mavros
       # 로컬 프레임이라 이 오프셋을 빼서 발행한다. FSM 로직/충돌판정은 self.x 그대로 씀.
       self.origin_offset_x = args.origin_offset_x
       self.origin_offset_y = args.origin_offset_y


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

       # ── Gazebo 물리엔진 기반 실제 위치/충돌 판정 ──────────────────────
       # self.x/y/z는 open-loop 적분값이라 실제 물리 위치와 어긋날 수 있음.
       # /model_states로 드론/장애물의 "진짜" pose를 받아 충돌을 판정한다.
       self.gazebo_pose = {}            # model_name -> (x, y, z)
       self.gazebo_pose_stamp = None    # 마지막 수신 시각 (rclpy Time)
       self.GAZEBO_STALE_SEC = 1.0      # 이보다 오래되면 신뢰 안 함 -> open-loop 폴백
       self.collision_reported_by = None
       self._use_gazebo = (GAZEBO_STATE_AVAILABLE
                           and self.collision_source in ("auto", "gazebo"))
       if self._use_gazebo:
           self.model_states_sub = self.create_subscription(
               ModelStates, '/model_states', self._model_states_callback, 10)


       # 진단용 - lidar_callback()의 1.5m 필터로 버려지는 근접 실측값을 따로 보존.
       self.raw_front_dist = float('inf')


       if CV_AVAILABLE:
           self.bridge = CvBridge()


       # 드론 위치(world 좌표). x,z는 원본 그대로, y는 순항선에서 시작
       # (h2_v3 병합: 좁은 복도에서 -1.1로 시작하면 y_min 밖이거나 수렴에 시간 낭비).
       self.x = -8.0
       self.y = args.line_target_y
       self.z = 2.0


       # LiDAR
       self.front_dist = float('inf')
       # d_safe(감지 임계거리). 원본은 2.0 고정. H3(안전마진 민감도)에서
       # run_safety_margin_experiment.py가 d_safe = d_travel(0.77) + 지연항(0.1) + margin
       # 을 계산해서 --lidar-avoid-dist로 넘긴다.
       self.LIDAR_AVOID_DIST = args.lidar_avoid_dist
       # iris.sdf lidar_sensor <range><min> 값. 이보다 가까운 히트는 Gazebo가 이 값으로
       # 클램핑해서 뱉으므로(+가우시안 노이즈), 필터에서 range_min 바로 위 구간은
       # "실제 거리 불명 = 매우 근접"으로 취급한다. LaserScan.range_min으로 자동 감지하되
       # 못 받았을 때의 폴백값.
       self.lidar_scan_count = 0
       self.LIDAR_WARMUP_SCANS = 5        # 스폰 직후 완전 쓰레기 프레임만 버림
       self.LIDAR_RANGE_MIN = 0.5         # iris.sdf <range><min> (msg.range_min으로 갱신됨)
       self.LIDAR_CLAMP_BAND = 0.25       # range_min ~ range_min+이 값 = 자기감지/클램프/노이즈로 버림 (프롭 반사 ~0.7m까지 관측)
       self.LIDAR_FOV_DEG = args.lidar_fov_deg  # 전방 감지 시야 반각(도)
       # H6: 실측 LiDAR 드롭아웃율 주입 (SIM_TO_REAL_GAP_CALIBRATION.md E항목,
       # DROW 데이터셋 실측 2.5~4.9% 대비 이 프로젝트는 기존에 0%=미모델링이었음).
       # 기본 0.0 = 기존 동작과 완전히 동일 (H1~H5 재실행에 영향 없음).
       self.LIDAR_DROPOUT_PROB = args.lidar_dropout_prob
       self._dropout_rng = random.Random(args.lidar_dropout_seed)


       # 라인트레이싱
       self.line_offset = 0.0
       self.line_detected = False
       self.LINE_TARGET_Y = args.line_target_y
       self.LINE_KP = args.line_kp   # H5: P-제어기 비례이득 (논문 수식 3.3, 이론값 0.05)
       # H5 전용: DESCEND_BACK->FORWARD 복귀 시 open-loop self.y를 실측(GZ) y로 재동기화.
       # 평소(off)엔 self.y가 CLIMB/PASSING_OVER/DESCEND_BACK 내내 안 건드려져서 이미
       # LINE_TARGET_Y에 있으므로 LINE_KP가 사실상 할 일이 없음(장애물 회피로 실제
       # 드론이 드리프트해도 그건 PX4 위치제어가 알아서 원래 setpoint로 끌고 가는 것이지
       # 우리 P-제어기가 하는 게 아님). H5에서만 이 재동기화로 "실제 이탈 -> P-제어기
       # 복귀"라는 논문 3.3.1의 상황을 실제로 만들어서 측정한다. H1~H4는 이 옵션을 안
       # 켜므로 기존 결과에 영향 없음.
       self.line_kp_recovery = args.line_kp_recovery
       self.debug_counter = 0
       self.Y_MIN = args.y_min
       self.Y_MAX = args.y_max


       # 상태
       self.state = "FORWARD"


       # 수직회피(vertical) 설정
       self.NORMAL_Z = 2.0
       # 장애물 상단이 3.0m. 4.3은 천장(5.0)까지 0.7m라 상승 오버슈트 시 천장 빔이
       # 잡힘 -> 3.8로 낮춤 (장애물 위 0.8m 여유, 천장까지 1.2m).
       self.AVOID_TARGET_Z = args.avoid_target_z
       self.CLIMB_SPEED = 0.15
       self.DESCEND_SPEED = 0.08
       self.FORWARD_SPEED = 0.05
       self.clear_counter = 0
       # N_clear(통과 판정 주기). 원본은 40 고정. H4(통과 판정 주기 민감도)에서
       # run_nclear_experiment.py가 --clear-threshold로 넘긴다.
       # PASSING_OVER에서 front_dist>d_safe가 N_clear 연속으로 유지되면 통과로 판정,
       # DESCEND_BACK에서 장애물이 다시 잡히면 재상승.
       self.CLEAR_THRESHOLD = args.clear_threshold
       # DESCEND_BACK 중 재감지 거리. 동적 장애물이 하강 타이밍에 다시 다가올 때
       # 더 일찍 재상승하도록 크게 줄 수 있음 (미지정 시 LIDAR_AVOID_DIST와 동일).
       self.DESCEND_REDETECT_DIST = (args.descend_redetect_dist
                                     if args.descend_redetect_dist is not None
                                     else self.LIDAR_AVOID_DIST)


       # APF(baseline) 설정
       self.K_ATT = 0.05  # LINE_KP와 동일 크기
       self.K_REP = 0.3   # 전방 장애물 척력
       self.APF_INFLUENCE_RADIUS = 3.5  # 이 거리 밖에서부터 장애물 척력 시작
       # 벽 척력: 제대로 된 2D APF라면 벽도 장애물이다. 이게 없으면 장애물 척력이
       # 드론을 반대쪽 벽으로 밀어붙여서 좁은 복도에선 무조건 벽 충돌. (있으면 장애물↔벽
       # 사이에 평형점이 생기고, 복도가 너무 좁으면 평형점이 없어져 실패 = H2 가설)
       self.K_WALL = 0.06
       self.WALL_INFLUENCE = 0.7   # 벽 안쪽 면에서 이 거리 안이면 밀어냄
       # 장애물이 가까울수록 f_rep는 1/d라 d->0.3(바닥값)이면 한 틱에 -0.5 넘게 튐 (=5m/s
       # 상당). 위치제어 드론이 못 따라가는 속도라 실제로는 지연/오버슈트만 유발함.
       # 물리적으로 그럴듯한 최대 횡이동 속도로 한 틱당 스텝을 clip.
       self.APF_MAX_STEP = args.apf_max_step


       # 바구니 인식
       self.basket_detected = False
       self.basket_cx_ratio = 0.5
       self.basket_cy_ratio = 0.5
       self.basket_area = 0
       self.BASKET_APPROACH_X = 13.0   # h2_v3 병합: 장애물3(x=12)을 완전히 지난 뒤 바구니 탐색
       self.BASKET_TARGET_X = 14.0
       self.BASKET_TARGET_Y = 0.0
       self.basket_lost_counter = 0
       self.BASKET_LOST_TOLERANCE = 10
       # 바구니 미탐지 시 무한 전진 방지:
       #  - 한 번도 못 봤으면: 이 x를 넘어가면 "복도 끝까지 못 찾음" -> 정지
       #  - 한 번이라도 봤으면: 지나쳤을 가능성 -> 전진 멈추고 제자리 유지,
       #    BASKET_REACQUIRE_LIMIT 주기 안에 재획득 못 하면 제자리 착륙
       self.basket_ever_seen = False
       self.basket_hold_counter = 0
       self.BASKET_SEARCH_GIVEUP_X = args.basket_search_giveup_x
       self.BASKET_REACQUIRE_LIMIT = 50  # ~5s @ 10Hz


       self.hover_counter = 0
       self.hover_duration = 30


       self.timer = self.create_timer(0.1, self.control_loop)
       self.get_logger().info("=" * 70)
       self.get_logger().info(f"MODE={self.method} | LiDAR AVOIDANCE + LINE TRACING + BASKET LANDING")
       if self.collision_source == "openloop":
           self.get_logger().info("COLLISION: open-loop 좌표 기반 (기존 방식)")
       elif not GAZEBO_STATE_AVAILABLE:
           self.get_logger().warn("COLLISION: gazebo_msgs 없음 -> open-loop 폴백")
       else:
           self.get_logger().info(
               f"COLLISION: Gazebo /model_states 기반 (drone='{self.drone_model_name}', "
               f"source={self.collision_source})")
       self.get_logger().info("=" * 70)


   def _mavros_pose_callback(self, msg):
       self.real_pose = (msg.pose.position.x, msg.pose.position.y, msg.pose.position.z)


   def _model_states_callback(self, msg):
       self.gazebo_pose = {
           name: (p.position.x, p.position.y, p.position.z)
           for name, p in zip(msg.name, msg.pose)
       }
       self.gazebo_pose_stamp = self.get_clock().now()


   def _gazebo_fresh(self) -> bool:
       if self.gazebo_pose_stamp is None:
           return False
       dt = (self.get_clock().now() - self.gazebo_pose_stamp).nanoseconds / 1e9
       return dt < self.GAZEBO_STALE_SEC


   def gazebo_drone_pose(self):
       """물리엔진 상 드론 실제 pose. 데이터가 신선하지 않으면 None."""
       if not self._gazebo_fresh():
           return None
       return self.gazebo_pose.get(self.drone_model_name)


   def lidar_callback(self, msg):
       self.lidar_scan_count += 1
       ranges = msg.ranges
       total = len(ranges)
       if total == 0:
           return

       # 센서 최소거리 자동 추적 (iris.sdf <range><min>). 이보다 가까운 히트는
       # Gazebo가 이 값으로 클램핑함.
       if msg.range_min and msg.range_min > 0:
           self.LIDAR_RANGE_MIN = msg.range_min

       # 전방 시야를 ±LIDAR_FOV_DEG로 1차로 좁히고,
       angle_min = msg.angle_min
       angle_inc = msg.angle_increment if msg.angle_increment else (math.pi / total)
       half_fov = math.radians(self.LIDAR_FOV_DEG)
       lo = max(0, int((-half_fov - angle_min) / angle_inc))
       hi = min(total, int((half_fov - angle_min) / angle_inc) + 1)
       if hi <= lo:
           lo, hi = total // 2 - 20, total // 2 + 20

       # 2차 필터 - 두 가지를 걸러낸다:
       #  (a) 벽 반사: 좁은 복도(H2)에선 옆 벽이 순항선에서 0.3~0.6m밖에 안 떨어져
       #      있어서 각도만으론 벽 빔과 장애물 빔을 못 나눔. 빔 끝점의 world Y를
       #      계산해 복도 벽 안쪽에 들어오는 것만 장애물로 본다. 이때 드론 Y는
       #      **Gazebo 실측(gz)을 우선** 씀 - open-loop self.y와 실제가 0.2~0.3m만
       #      어긋나도 벽 빔이 필터를 통과해버려서 (front_dist가 벽에 붙박이는) 문제.
       #  (b) 드론 자기 몸통/프로펠러 + range_min 클램프: reject_hi 이내는 버림.
       gz = self.gazebo_drone_pose()
       ref_y = gz[1] if gz is not None else self.y
       wall_inner = self.corridor_half_width - CORRIDOR_WALL_THICKNESS / 2.0 - 0.10
       reject_hi = self.LIDAR_RANGE_MIN + self.LIDAR_CLAMP_BAND
       cand = []
       for i in range(lo, hi):
           r = ranges[i]
           if not math.isfinite(r) or r <= reject_hi:
               continue
           a = angle_min + i * angle_inc
           hit_y = ref_y + r * math.sin(a)          # 빔 끝점 world Y
           if abs(hit_y) > wall_inner:               # 벽(또는 벽 너머) -> 무시
               continue
           # H6: 이 빔은 실제로 장애물을 맞혔지만(=유효 후보), 실측 드롭아웃율만큼
           # 확률적으로 "no return"이었던 것처럼 버린다 (실제 센서가 종종 반사를
           # 못 받는 현상 재현 - 자세한 근거는 SIM_TO_REAL_GAP_CALIBRATION.md 참고).
           if self.LIDAR_DROPOUT_PROB > 0.0 and self._dropout_rng.random() < self.LIDAR_DROPOUT_PROB:
               continue
           cand.append(r)

       dist = min(cand) if cand else float('inf')

       # 스폰 직후 몇 프레임은 센서가 완전히 안정화 전이라 전부 무시
       if self.lidar_scan_count <= self.LIDAR_WARMUP_SCANS:
           dist = float('inf')

       self.front_dist = dist

       if self.log_raw_lidar:
           allf = [ranges[i] for i in range(lo, hi) if math.isfinite(ranges[i])]
           self.raw_front_dist = min(allf) if allf else float('inf')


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


   # ── open-loop 좌표 기반 충돌 판정 (기존 방식, gazebo 불가 시 폴백) ──
   # self.x/y/z는 스크립트가 적분하는 명령 좌표라, 실제 물리 위치와 어긋나면
   # 실제로 박았는데도 충돌로 안 잡히거나 그 반대가 될 수 있음.
   def check_collision_openloop(self) -> bool:
       if self.z > OBSTACLE_HEIGHT + 0.2:  # 장애물 높이 위로 충분히 올라간 상태면 충돌 아님
           return False
       for obs in OBSTACLES:
           dist = math.hypot(self.x - obs["x"], self.y - obs["y"])
           if dist < (obs["radius"] + DRONE_RADIUS):
               return True
       return False

   # ── Gazebo 물리엔진 기반 충돌 판정 ────────────────────────────────
   # /model_states의 드론/장애물 실제 pose로 판정. 장애물이 움직여도(planar_move)
   # 실제 위치를 그대로 쓰므로 하드코딩 좌표에 의존하지 않는다.
   # 장애물(pedestrian) 뿐 아니라 벽/천장 충돌도 잡는다. 벽은 복도 폭에 따라
   # 위치가 바뀌므로 --corridor-half-width로 받은 값을 쓴다 (H2 대응).
   # 반환: 충돌 원인 문자열(truthy) / "" (안전) / None (gazebo 데이터 없음)
   def check_collision_gazebo(self):
       drone = self.gazebo_drone_pose()
       if drone is None:
           return None
       dx, dy, dz = drone

       # 벽 (좌우). 벽 안쪽 면 = half_width - thickness/2, 드론 반경만큼 더 여유.
       wall_inner = self.corridor_half_width - CORRIDOR_WALL_THICKNESS / 2.0
       if abs(dy) > wall_inner - DRONE_RADIUS:
           return f"wall(y={dy:.2f})"

       # 천장. 천장 아래 면 = CEILING_Z - thickness/2.
       if dz > (CEILING_Z - CEILING_THICKNESS / 2.0) - DRONE_RADIUS:
           return f"ceiling(z={dz:.2f})"

       # 장애물 (원기둥). 드론이 장애물 상단 위로 넘어갔으면 제외.
       if dz <= OBSTACLE_HEIGHT + 0.2:
           for obs in OBSTACLES:
               opos = self.gazebo_pose.get(obs["name"])
               ox, oy = (opos[0], opos[1]) if opos is not None else (obs["x"], obs["y"])
               if math.hypot(dx - ox, dy - oy) < (obs["radius"] + DRONE_RADIUS):
                   return obs["name"]
       return ""

   # ── 통합 충돌 판정: source 정책에 따라 gazebo / open-loop 선택 ──────
   def detect_collision(self):
       """(hit: bool, source: str) 반환. source에는 원인(pedestrian2/wall/ceiling)도 포함."""
       if self.collision_source == "openloop":
           return self.check_collision_openloop(), "openloop"

       gz = self.check_collision_gazebo() if self._use_gazebo else None

       if self.collision_source == "gazebo":
           if gz is None:
               # 물리엔진만 쓰라고 했는데 데이터가 없음 -> 오판 방지 위해 충돌 아님 처리(경고)
               if not self._warned_no_gazebo:
                   self.get_logger().warn("collision-source=gazebo인데 /model_states 미수신 - 충돌 판정 불가")
                   self._warned_no_gazebo = True
               return False, "gazebo(no-data)"
           return bool(gz), (f"gazebo:{gz}" if gz else "gazebo")

       # auto: gazebo 우선, 없으면 open-loop
       if gz is not None:
           return bool(gz), (f"gazebo:{gz}" if gz else "gazebo")
       return self.check_collision_openloop(), "openloop"

   _warned_no_gazebo = False


   # ── 신규: APF 척력 계산 (방향 있음) ──────────────────────────────
   def compute_apf_y_command(self) -> float:
       f_att = self.K_ATT * (self.LINE_TARGET_Y - self.y)


       f_rep = 0.0
       if self.front_dist < self.APF_INFLUENCE_RADIUS:
           # 실제 LiDAR 값(front_dist)을 그대로 씀 - open-loop 좌표로 거리를 다시 계산하면
           # 실제 물리 위치랑 어긋날 때 회피가 늦게 발동하는 문제가 있었음.
           d = max(self.front_dist, 0.3)
           d0 = self.APF_INFLUENCE_RADIUS
           # 장애물은 전부 y≈0(복도 중앙), 순항선은 이미 중앙 아래(-Y)이므로 가까워지면 더 -Y로.
           f_rep = self.K_REP * (1.0 / d - 1.0 / d0) * -1.0

       # 벽 척력 (양쪽). 드론 실제 y를 우선 사용.
       f_wall = 0.0
       ref = self.gazebo_drone_pose()
       y = ref[1] if ref is not None else self.y
       wall_inner = self.corridor_half_width - CORRIDOR_WALL_THICKNESS / 2.0
       d_right = max((y - (-wall_inner)) - DRONE_RADIUS, 0.05)   # 오른쪽(-Y) 벽까지 몸통 여유
       d_left = max((wall_inner - y) - DRONE_RADIUS, 0.05)       # 왼쪽(+Y) 벽까지
       if d_right < self.WALL_INFLUENCE:
           f_wall += self.K_WALL * (1.0 / d_right - 1.0 / self.WALL_INFLUENCE)   # +Y로 밀어냄
       if d_left < self.WALL_INFLUENCE:
           f_wall -= self.K_WALL * (1.0 / d_left - 1.0 / self.WALL_INFLUENCE)    # -Y로 밀어냄

       y_cmd = f_att + f_rep + f_wall
       y_cmd = max(-self.APF_MAX_STEP, min(self.APF_MAX_STEP, y_cmd))  # 틱당 최대 횡이동 제한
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
           gz = self.gazebo_drone_pose()
           if gz is not None:
               gerr = math.hypot(self.x - gz[0], self.y - gz[1], self.z - gz[2])
               line += f" | GZ: ({gz[0]:6.2f}, {gz[1]:6.2f}, {gz[2]:5.2f}) | GZERR: {gerr:.2f}m"
           print(line)


       # 충돌 체크 (자동화용 마커, run_method_comparison.py가 이 문자열을 파싱함)
       hit, src = self.detect_collision()
       if hit:
           self.collision_reported_by = src
           print(f"충돌 발생 (source={src})")
           sys.stdout.flush()
           self.state = "LAND"
           self._trigger_land()
           return


       # ── FORWARD ──────────────────────────────────────────────────
       if self.state == "FORWARD":
           if self.x >= self.BASKET_APPROACH_X:
               self.state = "BASKET_SEARCH"
               self.get_logger().info(f"X={self.x:.2f} -> BASKET_SEARCH 시작")
               # h2_v3 병합: 장애물 구간을 무충돌로 통과했다는 마커. 바구니 인식
               # (카메라, 불안정)과 무관하게 회피 성능만 판정할 때 이걸 씀.
               print("회피 통과")
               sys.stdout.flush()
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
           if self.front_dist < self.DESCEND_REDETECT_DIST:
               self.state = "CLIMB"
               self.clear_counter = 0
               self.get_logger().warn(
                   f"하강 중 장애물 재감지 (LiDAR={self.front_dist:.2f} < {self.DESCEND_REDETECT_DIST}) -> 다시 CLIMB")
               return
           self.x += self.FORWARD_SPEED
           if self.z > self.NORMAL_Z:
               self.z -= self.DESCEND_SPEED
               self.z = max(self.NORMAL_Z, self.z)
           else:
               self.z = self.NORMAL_Z
               self.state = "FORWARD"
               if self.line_kp_recovery:
                   gz = self.gazebo_drone_pose()
                   if gz is not None:
                       dev = gz[1] - self.LINE_TARGET_Y
                       self.y = max(self.Y_MIN, min(self.Y_MAX, gz[1]))
                       self.get_logger().info(
                           f"원래 고도 복귀 Z={self.z:.2f} -> FORWARD | 라인 복귀 시작: "
                           f"실측y={gz[1]:.2f} 목표={self.LINE_TARGET_Y:.2f} 편차={dev:+.2f}m "
                           f"(LINE_KP={self.LINE_KP})")
                   else:
                       self.get_logger().info(f"원래 고도 복귀 Z={self.z:.2f} -> FORWARD (실측 pose 없음)")
               else:
                   self.get_logger().info(f"원래 고도 복귀 Z={self.z:.2f} -> FORWARD")


       # ── BASKET_SEARCH ────────────────────────────────────────────
       elif self.state == "BASKET_SEARCH":
           if self.basket_detected:
               self.basket_ever_seen = True
               self.basket_lost_counter = 0
               self.basket_hold_counter = 0
               self.state = "BASKET_DESCEND"
               self.get_logger().info(f"BASKET DETECTED! area={self.basket_area:.0f} -> DESCEND")
               return

           # h2_v3 병합: 폭에 따라 회피 경로 y가 달라서 바구니(y=BASKET_TARGET_Y)를
           # 못 보고 지나칠 수 있으니, 탐색 중에도 y를 바구니 쪽으로 천천히 보정.
           self.y += (self.BASKET_TARGET_Y - self.y) * self.LINE_KP
           self.y = max(self.Y_MIN, min(self.Y_MAX, self.y))

           if self.basket_ever_seen:
               # 아까 봤는데 지금 안 보임 = 지나쳤을 확률이 높음. 전진하면 더 멀어짐.
               # 제자리 유지하며 재획득 시도, 실패 시 그 자리에 착륙.
               self.basket_hold_counter += 1
               if self.basket_hold_counter > self.BASKET_REACQUIRE_LIMIT:
                   self.get_logger().warn(
                       f"바구니 재획득 실패({self.basket_hold_counter}주기) -> 제자리 착륙")
                   print("바구니 미탐지")  # 자동화용 마커 (충돌·성공과 구분)
                   sys.stdout.flush()
                   self._trigger_land()
                   return
           else:
               self.x += self.FORWARD_SPEED
               if self.x > self.BASKET_SEARCH_GIVEUP_X:
                   self.get_logger().warn(
                       f"복도 끝까지 바구니 미탐지 (X={self.x:.2f} > {self.BASKET_SEARCH_GIVEUP_X}) -> 착륙")
                   print("바구니 미탐지")  # 자동화용 마커
                   sys.stdout.flush()
                   self._trigger_land()
                   return


       elif self.state == "BASKET_DESCEND":
           if not self.basket_detected:
               self.basket_lost_counter += 1
               if self.basket_lost_counter > self.BASKET_LOST_TOLERANCE:
                   self.get_logger().warn("바구니 소실 -> BASKET_SEARCH (제자리 재탐색)")
                   self.state = "BASKET_SEARCH"
                   self.z = self.NORMAL_Z  # h2_v3 병합: 고도 복구 (안 하면 낮게 깔려서 재인식률 급락)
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
       # world 좌표 -> mavros 로컬 프레임 변환
       msg.pose.position.x = float(self.x - self.origin_offset_x)
       msg.pose.position.y = float(self.y - self.origin_offset_y)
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
   p.add_argument("--line-kp", type=float, default=0.05,
                   help="P-제어기 비례이득 (논문 수식 3.3, 이론값 0.05). H5에서 조정")
   p.add_argument("--line-kp-recovery", action="store_true",
                   help="H5 전용: DESCEND_BACK->FORWARD 복귀 시 self.y를 실측(GZ) y로 재동기화해서 "
                        "P-제어기가 실제로 복귀시킬 오차를 만든다. H1~H4는 이 플래그 안 씀(기본 off)")
   p.add_argument("--y-min", type=float, default=-1.8,
                   help="Y 이동 제한 하한 (기본 -1.8, 복도 폭 4m 기준값)")
   p.add_argument("--y-max", type=float, default=1.8,
                   help="Y 이동 제한 상한 (기본 1.8, 복도 폭 4m 기준값)")
   p.add_argument("--lidar-avoid-dist", type=float, default=2.0,
                   help="d_safe: 이 거리 이내 장애물 감지 시 CLIMB 전환 (기본 2.0, H3에서 조정)")
   p.add_argument("--clear-threshold", type=int, default=40,
                   help="N_clear: PASSING_OVER에서 통과로 판정하는 연속 clear 주기 수 (기본 40, H4에서 조정)")
   p.add_argument("--collision-source", choices=["auto", "gazebo", "openloop"], default="auto",
                   help="충돌 판정 소스: auto=Gazebo /model_states 우선+미수신 시 open-loop 폴백(기본), "
                        "gazebo=물리엔진만, openloop=기존 명령좌표 방식")
   p.add_argument("--drone-model", default="iris",
                   help="Gazebo /model_states 상의 드론 모델 이름 (PX4 SITL 기본 'iris')")
   p.add_argument("--basket-search-giveup-x", type=float, default=22.0,
                   help="BASKET_SEARCH에서 한 번도 바구니를 못 본 채 이 x를 넘으면 포기하고 착륙 "
                        "(main.world 복도 끝 ~22.5, 바구니 x=18)")
   p.add_argument("--corridor-half-width", type=float, default=2.0,
                   help="벽 충돌 판정용 복도 반폭 (main.world 기본 2.0, H2에서 폭 바뀌면 같이 전달)")
   p.add_argument("--lidar-fov-deg", type=float, default=45.0,
                   help="전방 장애물 감지 시야 반각(도). 벽 반사는 빔 끝점 world Y로 따로 거르므로 "
                        "넓게 둬도 됨 (기본 ±45°, 좌우로 움직인 동적 장애물도 잡히게)")
   p.add_argument("--origin-offset-x", type=float, default=0.0,
                   help="world 좌표 -> mavros 로컬 프레임 오프셋 x. setpoint 발행 시 self.x에서 뺀다 "
                        "(run_method_comparison.py가 스폰 위치로부터 측정해 전달)")
   p.add_argument("--origin-offset-y", type=float, default=0.0,
                   help="world 좌표 -> mavros 로컬 프레임 오프셋 y")
   p.add_argument("--apf-max-step", type=float, default=999.0,
                   help="APF y_cmd(틱당 y 이동량) 상한(m). 기본은 사실상 무제한(기존 동작). "
                        "장애물 근접 시 1/d 항이 틱당 0.5m(=5m/s급)까지 튀는 걸 물리적으로 "
                        "그럴듯한 값(예 0.08=0.8m/s)으로 눌러서 오버슈트/진동을 줄이고 싶을 때 사용")
   p.add_argument("--avoid-target-z", type=float, default=3.8,
                   help="수직 회피 시 상승 목표 고도 (장애물 상단 3.0m + 여유; 원본 4.3은 천장에 너무 가까움)")
   p.add_argument("--descend-redetect-dist", type=float, default=None,
                   help="DESCEND_BACK(하강 복귀) 중 장애물 재감지 거리. 미지정 시 LIDAR_AVOID_DIST와 동일. "
                        "동적 장애물에서 하강 타이밍에 장애물이 다시 다가올 때 더 일찍 재상승하려면 크게 (예: 3.0)")
   p.add_argument("--lidar-dropout-prob", type=float, default=0.0,
                   help="H6: 유효 LiDAR 후보 빔을 이 확률로 'no return' 처리 (실측 드롭아웃율 주입). "
                        "기본 0.0=미적용(기존 동작과 동일). DROW 실측: 전체FOV 2.5%%, 전방45도 4.9%%")
   p.add_argument("--lidar-dropout-seed", type=int, default=42,
                   help="--lidar-dropout-prob용 RNG 시드 (재현성)")
   args, _ = p.parse_known_args()
   return args




def main():
   args = parse_args()
   rclpy.init()
   node = AggressiveAnalyzedAvoidance(args)
   rclpy.spin(node)




if __name__ == '__main__':
   main()


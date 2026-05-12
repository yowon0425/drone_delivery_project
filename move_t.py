#!/usr/bin/env python3
"""
단순 T자 주차 노드 (Vision & Sensor Free)
동적 좌표 할당(Dynamic Setpoint Generation) 방식을 사용한 순차적 제어
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from mavros_msgs.srv import SetMode
import math

class SimpleTParking(Node):
    def __init__(self):
        super().__init__('simple_t_parking')
        
        # Publisher & Client
        self.pub = self.create_publisher(PoseStamped, '/mavros/setpoint_position/local', 10)
        self.set_mode_client = self.create_client(SetMode, '/mavros/set_mode')

        # 제어 변수 (가제보 기본 시작 위치 기준)
        self.x = 0.0
        self.y = 0.0
        self.z = 1.0
        self.yaw = 0.0

        # 속도 및 타겟 파라미터
        self.FORWARD_SPEED = 0.15     # 10Hz 기준 초당 1.5m 이동
        self.REVERSE_SPEED = 0.05     # 주차 시 후진 속도
        self.TURN_SPEED = 0.1         # 회전 속도 (rad/loop)
        
        self.TARGET_X_OVERSHOOT = 14.8
        self.TARGET_YAW = math.pi / 2 # +Y 방향으로 90도 회전
        self.TARGET_Y_PARK = -1.2     # 우측 벽면 근처로 후진

        # 초기 상태
        self.state = "TAKEOFF_PREP"
        self.wait_counter = 0

        self.timer = self.create_timer(0.1, self.control_loop)
        self.get_logger().info("=" * 50)
        self.get_logger().info("단순 T자 주차 시퀀스 시작")
        self.get_logger().info("=" * 50)

    def control_loop(self):
        if self.state == "LAND":
            return

        # ── 0. 대기 및 고도 확보 ──────────────────────────────────────────────
        if self.state == "TAKEOFF_PREP":
            self.wait_counter += 1
            if self.wait_counter > 30: # 3초 대기 후 전진 시작
                self.state = "FORWARD"
                self.get_logger().info("🔵 목표 고도 확보 완료 → FORWARD 시작")

        # ── 1. 바구니 지나치기 (오버슛 전진) ──────────────────────────────────
        elif self.state == "FORWARD":
            if self.x < self.TARGET_X_OVERSHOOT:
                self.x += self.FORWARD_SPEED
            else:
                self.x = self.TARGET_X_OVERSHOOT
                self.state = "TURN_90"
                self.get_logger().info(f"🟢 오버슛 지점 도달 (X={self.x:.1f}) → TURN_90 시작")

        # ── 2. 제자리 90도 회전 (헤딩을 +Y로) ─────────────────────────────────
        elif self.state == "TURN_90":
            if self.yaw < self.TARGET_YAW:
                self.yaw += self.TURN_SPEED
            else:
                self.yaw = self.TARGET_YAW
                self.state = "REVERSE_PARK"
                self.get_logger().info(f"🟡 회전 완료 (Yaw={math.degrees(self.yaw):.1f}도) → REVERSE_PARK 시작")

        # ── 3. 후진 주차 (-Y 방향으로 이동) ───────────────────────────────────
        elif self.state == "REVERSE_PARK":
            # 헤딩이 +Y이므로, y값을 감소시켜야 후진이 됨
            if self.y > self.TARGET_Y_PARK:
                self.y -= self.REVERSE_SPEED
            else:
                self.y = self.TARGET_Y_PARK
                self.state = "LANDING"
                self.get_logger().info(f"🔴 주차 위치 도달 (Y={self.y:.1f}) → LANDING 시작")

        # ── 4. 자동 착륙 ──────────────────────────────────────────────────────
        elif self.state == "LANDING":
            self._trigger_land()
            return

        # 콘솔 출력 (진행 상황 모니터링)
        if int(self.wait_counter) % 5 == 0:
            print(f"[상태: {self.state:15s}] 좌표: X={self.x:5.2f}, Y={self.y:5.2f}, Z={self.z:5.2f}, Yaw={math.degrees(self.yaw):5.1f}도")
        self.wait_counter += 1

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
        self.get_logger().info("🛬 착륙 명령(AUTO.LAND) 전송!")
        req = SetMode.Request()
        req.custom_mode = "AUTO.LAND"
        self.set_mode_client.call_async(req)

def main():
    rclpy.init()
    node = SimpleTParking()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('사용자에 의해 종료되었습니다.')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()


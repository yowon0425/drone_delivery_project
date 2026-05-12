#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import math


PEDESTRIANS_CONFIG = [
   {
       "name": "pedestrian2",
       "mode": "wobble",
       "center": 0.0,
       "amplitude": 0.3,       # 3번(1.9m)보다 훨씬 좁은 진폭
       "wobble_freq": 0.4,     # 3번(0.05)보다 빠르게
       "phase": 0.0
   },
   {
       "name": "pedestrian3",
       "mode": "wobble",
       "center": 0.0,
       "amplitude": 1.9,
       "wobble_freq": 0.05,
       "phase": 0.0
   },
]


class PedestrianController(Node):
   def __init__(self):
       super().__init__("pedestrian_controller")


       self.publishers_ = {}
       for ped in PEDESTRIANS_CONFIG:
           topic = f"/{ped['name']}/cmd_vel"
           self.publishers_[ped["name"]] = self.create_publisher(Twist, topic, 10)
           self.get_logger().info(f"[{ped['name']}] mode={ped['mode']} 설정 완료")


       self.timer = self.create_timer(0.1, self.control_loop)
       self.start_time = self.get_clock().now().nanoseconds * 1e-9


   def control_loop(self):
       now = self.get_clock().now().nanoseconds * 1e-9
       elapsed = now - self.start_time


       for ped in PEDESTRIANS_CONFIG:
           msg = Twist()


           # ── cross 모드 ──────────────────────────────────────────────────
           if ped["mode"] == "cross":
               dist = ped["y_max"] - ped["y_min"]
               cycle_time = (dist / ped["speed"]) * 2
               t = (elapsed + ped["phase"] * cycle_time) % cycle_time


               if t < cycle_time / 2:
                   msg.linear.y = ped["speed"]
               else:
                   msg.linear.y = -ped["speed"]


           # ── wobble 모드 ─────────────────────────────────────────────────
           elif ped["mode"] == "wobble":
               cmd_vel = (
                   ped["amplitude"]
                   * 2 * math.pi
                   * ped["wobble_freq"]
                   * math.cos(2 * math.pi * ped["wobble_freq"] * elapsed + ped["phase"])
               )
               msg.linear.y = cmd_vel


           self.publishers_[ped["name"]].publish(msg)
           self.get_logger().info(f"[{ped['name']}] cmd_vel.y = {msg.linear.y:.4f}")


   def stop_all(self):
       for pub in self.publishers_.values():
           pub.publish(Twist())


def main(args=None):
   rclpy.init(args=args)
   node = PedestrianController()
   try:
       rclpy.spin(node)
   except KeyboardInterrupt:
       pass
   finally:
       node.stop_all()
       node.destroy_node()
       rclpy.shutdown()


if __name__ == "__main__":
   main()


#!/usr/bin/env python3
"""설계 결함 2 원인 규명: PX4 SITL + main.world 띄운 상태에서 실행.
드론이 스폰 위치(~1,1)에 그대로 있을 때 /drone/lidar/scan 이 뭘 뱉는지 프레임별로 본다."""
import math, sys
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
try:
    from gazebo_msgs.msg import ModelStates
    HAVE_GZ = True
except ImportError:
    HAVE_GZ = False


class D(Node):
    def __init__(self):
        super().__init__("lidar_diag")
        self.frame = 0
        self.drone = None
        self.sub = self.create_subscription(LaserScan, "/drone/lidar/scan", self.on_scan, 10)
        if HAVE_GZ:
            self.create_subscription(ModelStates, "/model_states", self.on_m, 10)
        self.create_timer(2.0, self.hb)
        print("frame | finite/inf | raw_min | front_min | cnt[1.40-1.70] | pulse_filt | drone(x,y,z) | d->obs1_surf", flush=True)

    def hb(self):
        if self.frame == 0:
            print("... still no scan received", flush=True)

    def on_m(self, msg):
        d = dict(zip(msg.name, msg.pose))
        if "iris" in d:
            p = d["iris"].position
            self.drone = (p.x, p.y, p.z)

    def on_scan(self, msg):
        self.frame += 1
        r = list(msg.ranges)
        n = len(r)
        fin = [v for v in r if math.isfinite(v)]
        raw_min = min(fin) if fin else float("inf")
        c, w = n // 2, n // 3
        front = r[c - w:c + w]
        ff = [v for v in front if math.isfinite(v)]
        front_min = min(ff) if ff else float("inf")
        boundary = sum(1 for v in fin if 1.40 <= v <= 1.70)
        valid = [v for v in front if math.isfinite(v) and v > 1.5]
        filt = min(valid) if valid else float("inf")
        dp, dobs = "N/A", "N/A"
        if self.drone:
            dx, dy, dz = self.drone
            dp = f"({dx:5.2f},{dy:5.2f},{dz:4.2f})"
            dobs = f"{math.hypot(dx - 2.0, dy - 0.0) - 0.3:.2f}"
        if self.frame <= 25 or self.frame % 5 == 0:
            fs = "inf" if filt == float("inf") else f"{filt:.2f}"
            fm = "inf" if front_min == float("inf") else f"{front_min:.2f}"
            print(f"{self.frame:4d} | {len(fin):3d}/{n-len(fin):3d} | {raw_min:5.2f} | {fm:>5} | "
                  f"{boundary:3d} | {fs:>5} | {dp} | {dobs}", flush=True)
        if self.frame >= 120:
            print("[done]", flush=True)
            raise SystemExit(0)


def main():
    rclpy.init()
    try:
        rclpy.spin(D())
    except SystemExit:
        pass


main()

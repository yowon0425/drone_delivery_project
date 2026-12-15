#!/usr/bin/env python3
"""
dynamic_obstacles.py
--------------------
main.world의 장애물 3개(pedestrian, pedestrian2, pedestrian3)를 시드 기반
재현 가능한 무작위 패턴으로 복도 폭 방향(Y축)으로 움직인다.

핵심: 같은 --seed면 vertical/apf 양쪽 trial에 **완전히 동일한** 장애물
choreography를 줄 수 있다 -> 회피 방법만 놓고 공정 비교 가능.

동작:
  - libgazebo_ros_state.so(main.world에 이미 로드됨)의 /set_entity_state 서비스로
    각 장애물의 Y를 매 tick 직접 배치(kinematic). 물리엔진 관성/plugin에 안 흔들림.
  - "시간"은 노드 시작 후 tick 카운트(/rate)로 계산 -> /clock 없이도 결정론적.
  - 각 장애물 i: rng = Random(seed*997 + i)
      구간마다 dt ~ U(seg_min, seg_max), 목표속도 vy ~ U(-vmax, vmax)
      y(t)를 적분하고 [-y_limit, y_limit]에서 튕김(bounce).

사용:
  ros2 처럼 단독 실행:
    python3 dynamic_obstacles.py --seed 6 --vmax 1.0 --y-limit 1.0
  (run_dynamic_obstacle_experiment.py가 trial마다 자동 실행)
"""

import argparse
import math
import random
import sys
import time

import rclpy
from rclpy.node import Node
from gazebo_msgs.srv import SetEntityState
from gazebo_msgs.msg import EntityState


DEFAULT_MODELS = ["pedestrian", "pedestrian2", "pedestrian3"]
DEFAULT_X = [2.0, 7.0, 12.0]
OBSTACLE_LINK_Z = 0.0   # main.world: 모델 pose z=0 (링크가 +1.5 offset으로 실린더 세움)


def _reflect(y: float, lim: float) -> float:
    """y를 [-lim, lim] 안으로 삼각파(벽에서 튕김)로 접어넣는다. 벽에 안 달라붙음."""
    if lim <= 0:
        return 0.0
    p = 4.0 * lim
    y = math.fmod(y + lim, p)
    if y < 0:
        y += p
    if y > 2.0 * lim:
        y = p - y
    return y - lim


class ObstacleTrack:
    """장애물 하나의 시드 고정 Y(t) 궤적. t는 초 단위(노드 tick 기반).

    구간마다 dt ~ U(seg_min,seg_max), 속도 vy ~ U(-vmax,vmax)로 등속 이동하고,
    ±y_limit 밖으로 나가면 _reflect()로 튕겨서 접어넣는다. 완전 결정론적."""

    def __init__(self, seed: int, index: int, vmax: float, y_limit: float,
                 seg_min: float, seg_max: float):
        self.rng = random.Random(seed * 997 + index * 101 + 7)
        self.vmax = vmax
        self.y_limit = y_limit
        self.seg_min = seg_min
        self.seg_max = seg_max
        # 구간 경계: (t_start, y_raw_start, vy). y_raw는 튕김 적용 전 누적 위치.
        self._segs = [(0.0, 0.0, self._pick_v())]
        self._t_end = self._pick_dt()

    def _pick_v(self):
        return self.rng.uniform(-self.vmax, self.vmax)

    def _pick_dt(self):
        return self.rng.uniform(self.seg_min, self.seg_max)

    def _extend_to(self, t: float):
        while t >= self._t_end:
            t0, y0, vy = self._segs[-1]
            y1 = y0 + vy * (self._t_end - t0)
            self._segs.append((self._t_end, y1, self._pick_v()))
            self._t_end += self._pick_dt()
            if len(self._segs) > 200000:      # 안전장치 (사실상 도달 안 함)
                self._segs = self._segs[-2:]

    def y_at(self, t: float) -> float:
        if t <= 0:
            return 0.0
        self._extend_to(t)
        for t0, y0, vy in reversed(self._segs):
            if t >= t0:
                return _reflect(y0 + vy * (t - t0), self.y_limit)
        return 0.0


class DynamicObstacles(Node):
    def __init__(self, args):
        super().__init__("dynamic_obstacles")
        self.models = args.models
        self.base_x = args.obstacle_x
        self.rate = args.rate
        self.duration = args.duration
        self.tick = 0
        self.tracks = [
            ObstacleTrack(args.seed, i, args.vmax, args.y_limit, args.seg_min, args.seg_max)
            for i in range(len(self.models))
        ]

        self.cli = self.create_client(SetEntityState, "/set_entity_state")
        waited = 0.0
        while not self.cli.wait_for_service(timeout_sec=1.0):
            waited += 1.0
            if waited > 30.0:
                self.get_logger().error("/set_entity_state 서비스가 안 뜸 - "
                                        "libgazebo_ros_state.so 로드 확인 필요")
                raise SystemExit(1)
            self.get_logger().info("/set_entity_state 대기 중...")

        self.get_logger().info(
            f"dynamic obstacles 시작: seed={args.seed} vmax={args.vmax} "
            f"y_limit={args.y_limit} models={self.models}")
        self.timer = self.create_timer(1.0 / self.rate, self._tick_cb)

    def _tick_cb(self):
        t = self.tick / self.rate
        self.tick += 1
        if self.duration and t > self.duration:
            self.get_logger().info("duration 도달 - 종료")
            raise SystemExit(0)

        for name, bx, track in zip(self.models, self.base_x, self.tracks):
            y = track.y_at(t)
            req = SetEntityState.Request()
            st = EntityState()
            st.name = name
            st.pose.position.x = float(bx)
            st.pose.position.y = float(y)
            st.pose.position.z = float(OBSTACLE_LINK_Z)
            st.pose.orientation.w = 1.0
            st.reference_frame = "world"
            req.state = st
            self.cli.call_async(req)   # fire-and-forget (결과 안 기다림)


def parse_args():
    p = argparse.ArgumentParser(description="시드 기반 재현가능 동적 장애물")
    p.add_argument("--seed", type=int, required=True, help="장애물 패턴 시드 (재현/공정비교용)")
    p.add_argument("--vmax", type=float, default=1.0, help="장애물 최대 Y속도 (m/s)")
    p.add_argument("--y-limit", type=float, default=1.0,
                   help="장애물 Y 이동 한계(±m). 복도 반폭 - 장애물반경 - 여유로 잡을 것")
    p.add_argument("--seg-min", type=float, default=0.5, help="방향/속도 재결정 주기 하한(s)")
    p.add_argument("--seg-max", type=float, default=2.5, help="방향/속도 재결정 주기 상한(s)")
    p.add_argument("--rate", type=float, default=30.0, help="배치 업데이트 주기(Hz)")
    p.add_argument("--duration", type=float, default=180.0, help="이 시간 지나면 자동 종료(s)")
    p.add_argument("--models", nargs="+", default=DEFAULT_MODELS)
    p.add_argument("--obstacle-x", type=float, nargs="+", default=DEFAULT_X)
    args, _ = p.parse_known_args()
    if len(args.obstacle_x) != len(args.models):
        p.error("--models 와 --obstacle-x 개수가 달라요")
    return args


def main():
    args = parse_args()
    rclpy.init()
    node = DynamicObstacles(args)
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

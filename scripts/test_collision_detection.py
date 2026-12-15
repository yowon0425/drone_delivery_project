#!/usr/bin/env python3
"""
test_collision_detection.py
----------------------------
pulse_experiment.py의 Gazebo 물리엔진 기반 충돌 판정(check_collision_gazebo /
detect_collision)을 전체 SITL 없이 검증한다.

합성 /model_states 메시지를 콜백에 직접 넣어서:
  - 장애물: 조합 반경(0.3 + 0.24 = 0.54m) 경계, 장애물 상단(z>3.2) 통과 시 비충돌,
    장애물이 움직였을 때 하드코딩 좌표가 아니라 실제 pose를 쓰는지
  - 벽: 복도 반폭(--corridor-half-width)에 따라 벽 충돌 y경계가 바뀌는지
  - 천장: z 경계
  - gazebo 데이터가 없거나 stale하면 판정 불가(None) / open-loop 폴백
  - --collision-source 정책(auto/gazebo/openloop)
를 확인한다.

실행:  python3 test_collision_detection.py   (ROS 2 환경만 있으면 됨)
"""

import sys
from types import SimpleNamespace

import rclpy
from geometry_msgs.msg import Pose
from gazebo_msgs.msg import ModelStates

import pulse_experiment as pe

R_HIT = 0.3 + pe.DRONE_RADIUS   # 0.54m
OBS = [("pedestrian", 2.0, 0.0), ("pedestrian2", 7.0, 0.0), ("pedestrian3", 12.0, 0.0)]

_failures = []


def check(name, cond):
    print(f"  [{'PASS' if cond else 'FAIL'}] {name}")
    if not cond:
        _failures.append(name)


def make_args(**kw):
    base = dict(
        method="vertical", log_mavros=False, log_raw_lidar=False, quiet=True,
        line_target_y=-1.1, y_min=-1.8, y_max=1.8,
        lidar_avoid_dist=2.0, clear_threshold=40,
        collision_source="auto", drone_model="iris",
        basket_search_giveup_x=22.0, corridor_half_width=2.0,
        lidar_fov_deg=45.0, origin_offset_x=0.0, origin_offset_y=0.0,
        descend_redetect_dist=None, avoid_target_z=3.8, apf_max_step=999.0,
        line_kp=0.05, line_kp_recovery=False,
        lidar_dropout_prob=0.0, lidar_dropout_seed=42,
    )
    base.update(kw)
    return SimpleNamespace(**base)


def pose(x, y, z):
    p = Pose()
    p.position.x, p.position.y, p.position.z = float(x), float(y), float(z)
    return p


def model_states(drone_xyz, obstacles=OBS):
    m = ModelStates()
    m.name = ["iris"] + [o[0] for o in obstacles]
    m.pose = [pose(*drone_xyz)] + [pose(ox, oy, 0.0) for _, ox, oy in obstacles]
    return m


def feed(node, msg):
    node._model_states_callback(msg)


def main():
    rclpy.init()
    node = pe.AggressiveAnalyzedAvoidance(make_args())

    print("\n1) 장애물 기하 (auto, gazebo 데이터 있음)")
    feed(node, model_states((-8.0, -1.1, 2.0)))
    check("멀리 떨어짐 -> 안전('')", node.check_collision_gazebo() == "")

    feed(node, model_states((7.0, 0.0, 1.5)))
    check("장애물 정중앙 -> 'pedestrian2'", node.check_collision_gazebo() == "pedestrian2")

    feed(node, model_states((7.0, 0.0, 3.5)))
    check("장애물 위로 통과(z=3.5) -> 안전", node.check_collision_gazebo() == "")

    print("\n2) 장애물 조합 반경(0.54m) 경계")
    feed(node, model_states((7.0, R_HIT - 0.02, 1.5)))
    check(f"경계 안쪽({R_HIT - 0.02:.2f}m) -> 충돌", bool(node.check_collision_gazebo()))
    feed(node, model_states((7.0, R_HIT + 0.02, 1.5)))
    check(f"경계 바깥({R_HIT + 0.02:.2f}m) -> 안전", node.check_collision_gazebo() == "")

    print("\n3) 장애물이 움직인 경우 (실제 pose 사용)")
    moved = [("pedestrian", 2.0, 0.0), ("pedestrian2", 7.0, 1.5), ("pedestrian3", 12.0, 0.0)]
    feed(node, model_states((7.0, 0.0, 1.5), obstacles=moved))
    check("장애물이 y=1.5로 비켜섬 -> (7,0)은 안전", node.check_collision_gazebo() == "")
    feed(node, model_states((7.0, 1.5, 1.5), obstacles=moved))
    check("장애물 새 위치(7,1.5)로 가면 충돌", bool(node.check_collision_gazebo()))

    print("\n4) 벽 충돌 (corridor_half_width=2.0, 벽 안쪽면 y=1.9, 드론반경 0.24)")
    # 충돌 임계: |y| > 1.9 - 0.24 = 1.66
    feed(node, model_states((0.0, 1.60, 2.0)))
    check("y=1.60 -> 안전(벽 아직 안 닿음)", node.check_collision_gazebo() == "")
    feed(node, model_states((0.0, 1.75, 2.0)))
    r = node.check_collision_gazebo()
    check("y=1.75 -> 'wall...'", isinstance(r, str) and r.startswith("wall"))
    feed(node, model_states((0.0, -1.90, 2.0)))
    r = node.check_collision_gazebo()
    check("y=-1.90 -> 반대쪽 벽도 잡힘", isinstance(r, str) and r.startswith("wall"))

    print("\n5) 벽 충돌은 복도 폭에 따라 이동 (H2)")
    narrow = pe.AggressiveAnalyzedAvoidance(make_args(corridor_half_width=1.0))
    # 임계: |y| > 1.0 - 0.1 - 0.24 = 0.66
    feed(narrow, model_states((0.0, 0.50, 2.0)))
    check("half_width=1.0, y=0.50 -> 안전", narrow.check_collision_gazebo() == "")
    feed(narrow, model_states((0.0, 0.80, 2.0)))
    r = narrow.check_collision_gazebo()
    check("half_width=1.0, y=0.80 -> 벽 충돌", isinstance(r, str) and r.startswith("wall"))

    print("\n6) 천장 충돌 (천장 아래면 z=4.975, 임계 z > 4.735)")
    feed(node, model_states((0.0, 0.0, 4.5)))
    check("z=4.5 -> 안전", node.check_collision_gazebo() == "")
    feed(node, model_states((0.0, 0.0, 4.8)))
    r = node.check_collision_gazebo()
    check("z=4.8 -> 'ceiling...'", isinstance(r, str) and r.startswith("ceiling"))

    print("\n7) 데이터 신선도 / 폴백")
    node.gazebo_pose_stamp = None
    check("stamp 없음 -> None", node.check_collision_gazebo() is None)
    node.gazebo_pose_stamp = node.get_clock().now() - rclpy.duration.Duration(seconds=5)
    check("5초 지난 stale -> None", node.check_collision_gazebo() is None)

    print("\n8) detect_collision() 소스 정책")
    feed(node, model_states((7.0, 0.0, 1.5)))
    hit, src = node.detect_collision()
    check("auto + gazebo 충돌 -> (True, 'gazebo:pedestrian2')",
          hit is True and src == "gazebo:pedestrian2")

    node.gazebo_pose_stamp = None
    node.x, node.y, node.z = 7.0, 0.0, 1.5
    hit, src = node.detect_collision()
    check("auto + gazebo 없음 -> open-loop 폴백 (True, 'openloop')",
          hit is True and src == "openloop")

    node_ol = pe.AggressiveAnalyzedAvoidance(make_args(collision_source="openloop"))
    node_ol.x, node_ol.y, node_ol.z = 2.0, 0.0, 1.0
    hit, src = node_ol.detect_collision()
    check("source=openloop -> 항상 open-loop", hit is True and src == "openloop")
    check("source=openloop -> /model_states 구독 안 함", node_ol._use_gazebo is False)

    node_gz = pe.AggressiveAnalyzedAvoidance(make_args(collision_source="gazebo"))
    node_gz.x, node_gz.y, node_gz.z = 2.0, 0.0, 1.0
    hit, src = node_gz.detect_collision()
    check("source=gazebo + 데이터 없음 -> (False, 'gazebo(no-data)')",
          hit is False and src == "gazebo(no-data)")

    print("\n9) OBSTACLES 메타데이터")
    check("OBSTACLES에 name 필드",
          [o["name"] for o in pe.OBSTACLES] == ["pedestrian", "pedestrian2", "pedestrian3"])

    for n in (node, node_ol, node_gz, narrow):
        n.destroy_node()
    rclpy.shutdown()

    print()
    if _failures:
        print(f"FAILED ({len(_failures)}): {_failures}")
        sys.exit(1)
    print("ALL PASS")


if __name__ == "__main__":
    main()

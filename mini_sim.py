"""
mini_sim.py (v2 - 라인/장애물 위치를 복도 폭에 비례하도록 수정)
=================================================================
v1에서 발견된 문제: LINE_TARGET_Y가 폭과 무관하게 -1.1 고정이라
좁은 복도(2.0/2.5m)에서는 목표 라인 자체가 벽 밖을 가리켜서
드론이 항상 벽에 붙어 다니고, 장애물(y=0, 중앙)과는 처음부터
멀리 떨어져 있어 회피 로직 자체가 테스트되지 않는 문제가 있었음.

수정:
  - LINE_TARGET_Y = LINE_Y_RATIO * corridor_width  (4.0m일 때 -1.1이 되도록 비율 고정)
  - 장애물 Y좌표도 라인 근처(라인 압박이 실제로 걸리도록)로 비례 배치
    OBSTACLE_Y = OBS_Y_RATIO * corridor_width  (4.0m일 때 -0.8)

사용법:
    pip install numpy matplotlib
    python mini_sim.py --method apf --corridor-width 3.0
    python mini_sim.py --method vertical --corridor-width 2.0
"""

import argparse
import math
import matplotlib.pyplot as plt

DRONE_RADIUS = 0.24
OBSTACLE_RADIUS = 0.3
DT = 0.1
FORWARD_SPEED = 0.05
LIDAR_AVOID_DIST = 2.0

# 4.0m(기존 world) 기준값에서 역산한 비율 - 이 비율로 폭에 비례해서 스케일링
LINE_Y_RATIO = -1.1 / 4.0   # -0.275
OBS_Y_RATIO = -0.8 / 4.0    # -0.2  (라인 쪽으로 붙여서 실제 압박이 걸리게)

OBSTACLE_X = [2.0, 7.0, 12.0]

K_ATT = 1.0
K_REP = 1.2

NORMAL_Z, AVOID_TARGET_Z = 2.0, 4.3
CLIMB_SPEED, DESCEND_SPEED = 0.15, 0.08
CLEAR_THRESHOLD = 30


def build_obstacles(corridor_width):
    obs_y = OBS_Y_RATIO * corridor_width
    return [{"x": ox, "y": obs_y, "radius": OBSTACLE_RADIUS} for ox in OBSTACLE_X]


def check_collision(x, y, obstacles):
    for obs in obstacles:
        if math.hypot(x - obs["x"], y - obs["y"]) < (obs["radius"] + DRONE_RADIUS):
            return True
    return False


def apf_repulsion_y(x, y, obstacles):
    f_rep = 0.0
    for obs in obstacles:
        if obs["x"] <= x:
            continue
        dx, dy = x - obs["x"], y - obs["y"]
        d = math.hypot(dx, dy) - obs["radius"]
        if d <= 0:
            d = 0.01
        if d < LIDAR_AVOID_DIST:
            magnitude = K_REP * (1.0 / d - 1.0 / LIDAR_AVOID_DIST) * (1.0 / (d ** 2))
            direction = (dy / (d + obs["radius"])) if abs(dy) > 1e-3 else -1.0
            f_rep += magnitude * direction
    return f_rep


def run_apf(corridor_width, x_goal=14.0, max_steps=3000):
    line_target_y = LINE_Y_RATIO * corridor_width
    obstacles = build_obstacles(corridor_width)
    x, y = -8.0, line_target_y
    half_w = corridor_width / 2.0 - 0.3
    traj = [(x, y)]

    for _ in range(max_steps):
        f_att = K_ATT * (line_target_y - y)
        f_rep = apf_repulsion_y(x, y, obstacles)
        y_cmd = max(-1.8, min(1.8, f_att + f_rep))

        x += FORWARD_SPEED
        y += y_cmd * DT
        y = max(-half_w, min(half_w, y))
        traj.append((x, y))

        if check_collision(x, y, obstacles):
            return traj, "collision", obstacles, half_w
        if x >= x_goal:
            return traj, "success", obstacles, half_w

    return traj, "timeout", obstacles, half_w


def run_vertical(corridor_width, x_goal=14.0, max_steps=3000):
    line_target_y = LINE_Y_RATIO * corridor_width
    obstacles = build_obstacles(corridor_width)
    x, y, z = -8.0, line_target_y, NORMAL_Z
    half_w = corridor_width / 2.0 - 0.3
    state = "FORWARD"
    clear_counter = 0
    traj = [(x, y)]

    def front_dist(x, y):
        dists = [math.hypot(o["x"] - x, o["y"] - y) - o["radius"]
                  for o in obstacles if o["x"] > x]
        return min(dists) if dists else float('inf')

    for _ in range(max_steps):
        d = front_dist(x, y)

        if state == "FORWARD":
            if d < LIDAR_AVOID_DIST:
                state = "CLIMB"
                clear_counter = 0
            else:
                x += FORWARD_SPEED
                y += (line_target_y - y) * 0.05
                y = max(-half_w, min(half_w, y))
        elif state == "CLIMB":
            z += CLIMB_SPEED
            if z >= AVOID_TARGET_Z:
                z = AVOID_TARGET_Z
                state = "PASSING_OVER"
                clear_counter = 0
        elif state == "PASSING_OVER":
            x += FORWARD_SPEED
            clear_counter = clear_counter + 1 if d > LIDAR_AVOID_DIST else 0
            if clear_counter >= CLEAR_THRESHOLD:
                state = "DESCEND_BACK"
                clear_counter = 0
        elif state == "DESCEND_BACK":
            if d < LIDAR_AVOID_DIST:
                state = "CLIMB"
                clear_counter = 0
            else:
                x += FORWARD_SPEED
                z = max(NORMAL_Z, z - DESCEND_SPEED)
                if z <= NORMAL_Z:
                    state = "FORWARD"

        traj.append((x, y))
        if z < AVOID_TARGET_Z - 0.5 and check_collision(x, y, obstacles):
            return traj, "collision", obstacles, half_w
        if x >= x_goal:
            return traj, "success", obstacles, half_w

    return traj, "timeout", obstacles, half_w


def plot_trajectory(traj, obstacles, half_w, corridor_width, result, method):
    xs, ys = zip(*traj)
    fig, ax = plt.subplots(figsize=(12, 3))
    real_half_w = corridor_width / 2.0
    ax.axhspan(-real_half_w, real_half_w, color='lightyellow', alpha=0.3)
    ax.axhline(real_half_w, color='gray', linestyle='--')
    ax.axhline(-real_half_w, color='gray', linestyle='--')

    for obs in obstacles:
        circle = plt.Circle((obs["x"], obs["y"]), obs["radius"], color='red', alpha=0.6)
        ax.add_patch(circle)

    color = {"success": "green", "collision": "red", "timeout": "orange"}[result]
    ax.plot(xs, ys, color=color, linewidth=1.5)
    ax.set_xlim(-9, 16)
    ax.set_ylim(-real_half_w - 0.5, real_half_w + 0.5)
    ax.set_title(f"method={method}  corridor_width={corridor_width}m  result={result}")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    plt.tight_layout()
    plt.show()


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--method", choices=["apf", "vertical"], default="apf")
    p.add_argument("--corridor-width", type=float, default=4.0)
    p.add_argument("--no-plot", action="store_true")
    args = p.parse_args()

    run_fn = run_apf if args.method == "apf" else run_vertical
    traj, result, obstacles, half_w = run_fn(args.corridor_width)
    print(f"method={args.method} width={args.corridor_width} -> {result} "
          f"(steps={len(traj)}, final_x={traj[-1][0]:.2f})")

    if not args.no_plot:
        plot_trajectory(traj, obstacles, half_w, args.corridor_width, result, args.method)


if __name__ == "__main__":
    main()
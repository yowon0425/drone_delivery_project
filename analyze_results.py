#!/usr/bin/env python3
"""
analyze_results.py
-------------------
run_method_comparison.py가 만든 results/method_comparison.csv + results/logs/*_pulse.log를
읽어서 방법별(vertical vs apf) 요약 통계를 출력하고 궤적(경로) 시각화를 저장한다.

pulse_experiment.py의 control_loop()는 "[CLOSE]/[SAFE] Drone: (x, y, z) | LiDAR: d | STATE"
줄을 x가 0.5 단위로 바뀔 때마다 찍는다 (control_loop 안 print문) - 이 로그 한 줄 한 줄이
그 trial의 실제 비행 경로 샘플이 된다.

사용법:
    python3 analyze_results.py
    python3 analyze_results.py --csv results/method_comparison.csv --logs results/logs
"""

import argparse
import csv
import math
import re
import statistics
from collections import defaultdict
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Line3DCollection

PROJECT_DIR = Path(__file__).resolve().parent
OBSTACLES = [(2.0, 0.0, 0.3), (7.0, 0.0, 0.3), (12.0, 0.0, 0.3)]  # x, y, radius (control variable)
OBSTACLE_HEIGHT = 3.0
CORRIDOR_HALF_WIDTH = 2.0  # main.world wall_left/right y=+-2
DRONE_RADIUS = 0.24  # pulse_experiment.py의 check_collision()과 동일 (control variable)
LIDAR_COLOR_CAP = 4.0  # 이 이상 거리는 전부 "안전"으로 취급해 색상 스케일 고정

TRAJ_RE = re.compile(
    r"Drone:\s*\(\s*(-?\d+\.\d+),\s*(-?\d+\.\d+),\s*(-?\d+\.\d+)\)\s*\|\s*LiDAR:\s*([\d.]+|inf)m\s*\|\s*(\w+)"
)


def load_csv(csv_path: Path) -> list[dict]:
    with open(csv_path, newline="") as f:
        return list(csv.DictReader(f))


def load_trajectory(pulse_log_path: Path):
    if not pulse_log_path.exists():
        return []
    traj = []
    with open(pulse_log_path, errors="replace") as f:
        for line in f:
            m = TRAJ_RE.search(line)
            if m:
                x, y, z = float(m.group(1)), float(m.group(2)), float(m.group(3))
                lidar = float(m.group(4)) if m.group(4) != "inf" else float("inf")
                state = m.group(5)
                traj.append((x, y, z, lidar, state))
    return traj


# ─────────────────────────────────────────────
# 요약 통계
# ─────────────────────────────────────────────

def print_summary(rows: list[dict]):
    by_method = defaultdict(list)
    for r in rows:
        by_method[r["method"]].append(r)

    print("=" * 70)
    print(f"총 {len(rows)} trial")
    print("=" * 70)

    for method, trials in by_method.items():
        results = defaultdict(int)
        for t in trials:
            results[t["result"]] += 1
        n = len(trials)
        success = results.get("success", 0)
        collision = results.get("collision", 0)

        print(f"\n[{method}]  n={n}")
        for result_type, count in sorted(results.items(), key=lambda kv: -kv[1]):
            print(f"  {result_type:15s} {count:3d}  ({100*count/n:.1f}%)")

        elapsed = [float(t["elapsed_sec"]) for t in trials
                   if t["result"] == "success" and t["elapsed_sec"]]
        if elapsed:
            print(f"  성공 trial 소요시간: mean={statistics.mean(elapsed):.2f}s  "
                  f"std={statistics.pstdev(elapsed):.2f}s  "
                  f"min={min(elapsed):.2f}s  max={max(elapsed):.2f}s")

        collision_notes = [t["note"] for t in trials if t["result"] == "collision" and t["note"]]
        if collision_notes:
            print(f"  충돌 위치: {collision_notes}")

    total_collisions = sum(1 for r in rows if r["result"] == "collision")

    print()
    print("-" * 70)
    print("해석 시 주의할 점:")
    if total_collisions == 0:
        print("  * 이번 배치에서는 두 방법 다 충돌이 0건입니다 -> 지금 main.world의 복도 폭(4m)")
        print("    에서는 vertical/apf 둘 다 '항상 성공'하는 조건이라, 성공률로는 두 방법의")
        print("    우열을 가릴 수 없습니다. 교수님께 보낸 계획서의 핵심 가설")
        print("    ('복도가 좁아질수록 apf 성공률이 급감, vertical은 유지')을 실제로 검증하려면")
        print("    corridor_width를 좁혀가며 도는 실험(run_batch.py의 Track1 설계 방향)이 꼭 필요합니다.")
    print("-" * 70)


# ─────────────────────────────────────────────
# 장애물 근접(clearance) 진단 — open-loop 좌표 기준
# pulse_experiment.py의 check_collision()과 동일한 공식(hypot 포함)을 그대로 씀.
# ─────────────────────────────────────────────

def report_close_calls(trajectories_by_method: dict, top_n: int = 5):
    print()
    print("=" * 70)
    print("장애물 근접(clearance) 진단 - open-loop 좌표 기준, check_collision()과 동일 공식")
    print("(주의: 실제 mavros 위치가 아니라 스크립트 내부 좌표 기준. 실물 검증은 아님)")
    print("=" * 70)

    for method, trajs in trajectories_by_method.items():
        rows = []  # (clearance, trial_idx, x, y, z, state, lidar, obs_x)
        for i, traj in enumerate(trajs):
            for x, y, z, lidar, state in traj:
                if z > OBSTACLE_HEIGHT + 0.2:
                    continue  # check_collision()과 동일한 얼리 리턴
                for ox, oy, orad in OBSTACLES:
                    dist = math.hypot(x - ox, y - oy)
                    clearance = dist - (orad + DRONE_RADIUS)
                    rows.append((clearance, i + 1, x, y, z, state, lidar, ox))

        if not rows:
            continue
        rows.sort(key=lambda r: r[0])
        print(f"\n[{method}] 여유거리 최소 {top_n}개 (전체 {len(rows)}개 근접샘플 중):")
        for clearance, tid, x, y, z, state, lidar, ox in rows[:top_n]:
            lidar_str = "inf" if lidar == float("inf") else f"{lidar:.2f}"
            print(f"  clearance={clearance:5.2f}m  trial={tid:2d}  "
                  f"(x={x:6.2f}, y={y:6.2f}, z={z:5.2f})  state={state:14s} "
                  f"lidar={lidar_str:>5}m  obs_x={ox}")

        # lidar가 inf인데 open-loop 여유거리도 좁은(<1.5m, 즉 원래 유효 측정범위인데) 샘플
        # -> "가까운데 안 잡힌" 진짜 블라인드스팟 후보
        blind_spots = [r for r in rows if r[6] == float("inf") and r[0] < 1.5]
        if blind_spots:
            print(f"  ! lidar=inf인데 open-loop 여유거리<1.5m인 샘플 {len(blind_spots)}개 "
                  f"(진짜 근접인데 놓쳤을 가능성, front_dist의 'r>1.5' 필터 때문일 수 있음)")
        else:
            print("  블라인드스팟 후보 없음 (lidar=inf 샘플들은 open-loop상으로도 충분히 멀리 있었음)")


# ─────────────────────────────────────────────
# 궤적 시각화
# ─────────────────────────────────────────────

def _draw_obstacles_topdown(ax):
    for ox, oy, r in OBSTACLES:
        ax.add_patch(plt.Circle((ox, oy), r, color="red", alpha=0.3, zorder=0))
    ax.axhline(CORRIDOR_HALF_WIDTH, color="gray", lw=1)
    ax.axhline(-CORRIDOR_HALF_WIDTH, color="gray", lw=1)


def _draw_obstacles_side(ax):
    for ox, oy, r in OBSTACLES:
        ax.add_patch(plt.Rectangle((ox - r, 0), 2 * r, OBSTACLE_HEIGHT, color="red", alpha=0.3, zorder=0))


def plot_trajectories(trajectories_by_method: dict, out_dir: Path):
    out_dir.mkdir(parents=True, exist_ok=True)
    colors = {"vertical": "tab:blue", "apf": "tab:orange"}

    # --- Top-down (X-Y) ---
    fig, ax = plt.subplots(figsize=(12, 4))
    _draw_obstacles_topdown(ax)
    for method, trajs in trajectories_by_method.items():
        for i, traj in enumerate(trajs):
            if not traj:
                continue
            xs = [p[0] for p in traj]
            ys = [p[1] for p in traj]
            ax.plot(xs, ys, color=colors.get(method, "gray"), alpha=0.25, lw=1,
                     label=method if i == 0 else None)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title("Top-down trajectory (X-Y) — vertical vs apf")
    ax.legend()
    ax.set_aspect("equal", adjustable="datalim")
    fig.tight_layout()
    fig.savefig(out_dir / "trajectory_topdown.png", dpi=150)
    plt.close(fig)

    # --- Side view (X-Z) ---
    fig, ax = plt.subplots(figsize=(12, 4))
    _draw_obstacles_side(ax)
    for method, trajs in trajectories_by_method.items():
        for i, traj in enumerate(trajs):
            if not traj:
                continue
            xs = [p[0] for p in traj]
            zs = [p[2] for p in traj]
            ax.plot(xs, zs, color=colors.get(method, "gray"), alpha=0.25, lw=1,
                     label=method if i == 0 else None)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("z (m)")
    ax.set_title("Side-view trajectory (X-Z) — vertical climbs over, apf stays level")
    ax.legend()
    fig.tight_layout()
    fig.savefig(out_dir / "trajectory_side.png", dpi=150)
    plt.close(fig)

    print(f"저장됨: {out_dir / 'trajectory_topdown.png'}")
    print(f"저장됨: {out_dir / 'trajectory_side.png'}")


def _draw_obstacle_cylinder_3d(ax, ox, oy, radius, height, color="red"):
    theta = np.linspace(0, 2 * np.pi, 24)
    z = np.linspace(0, height, 2)
    theta_grid, z_grid = np.meshgrid(theta, z)
    x_grid = ox + radius * np.cos(theta_grid)
    y_grid = oy + radius * np.sin(theta_grid)
    ax.plot_surface(x_grid, y_grid, z_grid, color=color, alpha=0.25, linewidth=0, shade=False)


def plot_3d_trajectory(trajectories_by_method: dict, out_dir: Path, n_sample_trials: int = 3):
    """경로를 3D로 그리고, LiDAR 실측 거리로 색을 입힌다(가까울수록 빨강).
    lidar=inf(측정 안 됨/장애물이 시야 밖)인 구간은 회색 점으로 따로 표시."""
    out_dir.mkdir(parents=True, exist_ok=True)
    fig = plt.figure(figsize=(14, 6))
    ax = fig.add_subplot(111, projection="3d")

    for ox, oy, orad in OBSTACLES:
        _draw_obstacle_cylinder_3d(ax, ox, oy, orad, OBSTACLE_HEIGHT)

    linestyles = {"vertical": "-", "apf": "--"}
    all_segments, all_colors = [], []
    inf_pts = []

    for method, trajs in trajectories_by_method.items():
        sample = [t for t in trajs if t][:n_sample_trials]
        for traj in sample:
            pts = np.array([[p[0], p[1], p[2]] for p in traj])
            lidars = [min(p[3], LIDAR_COLOR_CAP) for p in traj]
            for j in range(len(pts) - 1):
                all_segments.append([pts[j], pts[j + 1]])
                all_colors.append(lidars[j])
            for p in traj:
                if p[3] == float("inf"):
                    inf_pts.append((p[0], p[1], p[2]))

    if all_segments:
        lc = Line3DCollection(all_segments, cmap="RdYlGn", array=np.array(all_colors),
                               norm=plt.Normalize(0, LIDAR_COLOR_CAP), linewidths=2)
        ax.add_collection3d(lc)
        cbar = fig.colorbar(lc, ax=ax, shrink=0.6, pad=0.08)
        cbar.set_label(f"LiDAR distance (m, capped at {LIDAR_COLOR_CAP}m)")

    if inf_pts:
        xs, ys, zs = zip(*inf_pts)
        ax.scatter(xs, ys, zs, color="lightgray", s=4, alpha=0.5, label="lidar = inf (no return)")

    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_zlabel("z (m)")
    ax.set_title(f"3D trajectory colored by LiDAR distance "
                 f"(vertical: solid sample x{n_sample_trials}, apf: dashed sample x{n_sample_trials})")
    ax.set_xlim(-9, 18)
    ax.set_ylim(-3, 3)
    ax.set_zlim(0, 5)
    ax.legend(loc="upper left")
    fig.tight_layout()
    fig.savefig(out_dir / "trajectory_3d.png", dpi=150)
    plt.close(fig)
    print(f"저장됨: {out_dir / 'trajectory_3d.png'}")


def plot_elapsed(rows: list[dict], out_dir: Path):
    by_method = defaultdict(list)
    for r in rows:
        if r["result"] == "success" and r["elapsed_sec"]:
            by_method[r["method"]].append(float(r["elapsed_sec"]))

    if not by_method:
        return

    methods = list(by_method.keys())
    fig, ax = plt.subplots(figsize=(5, 4))
    ax.boxplot([by_method[m] for m in methods], labels=methods)
    ax.set_ylabel("elapsed_sec (successful trials only)")
    ax.set_title("Elapsed time comparison (success trials)")
    fig.tight_layout()
    fig.savefig(out_dir / "elapsed_sec_boxplot.png", dpi=150)
    plt.close(fig)
    print(f"저장됨: {out_dir / 'elapsed_sec_boxplot.png'}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--csv", default="results/method_comparison.csv")
    parser.add_argument("--logs", default="results/logs/method_comparison")
    parser.add_argument("--out", default="results/plots")
    args = parser.parse_args()

    csv_path = PROJECT_DIR / args.csv
    logs_dir = PROJECT_DIR / args.logs
    out_dir = PROJECT_DIR / args.out

    rows = load_csv(csv_path)
    print_summary(rows)

    trajectories_by_method = defaultdict(list)
    for r in rows:
        pulse_log = logs_dir / f"trial{int(r['trial_id']):03d}_{r['method']}_pulse.log"
        trajectories_by_method[r["method"]].append(load_trajectory(pulse_log))

    report_close_calls(trajectories_by_method)

    plot_trajectories(trajectories_by_method, out_dir)
    plot_3d_trajectory(trajectories_by_method, out_dir)
    plot_elapsed(rows, out_dir)


if __name__ == "__main__":
    main()

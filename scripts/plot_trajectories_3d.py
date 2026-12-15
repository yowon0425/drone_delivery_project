#!/usr/bin/env python3
"""
plot_trajectories_3d.py
-------------------------
analyze_results.py의 plot_3d_trajectory()를 일반화한 버전. 어떤 실험 CSV/로그
디렉토리든 넣으면 3D 궤적(LiDAR 거리로 색칠) + 장애물 + 복도 벽을 그린다.

기존과 다른 점:
  - open-loop 좌표 대신 **GZ(Gazebo 실측) 좌표를 우선 사용** — 이번 세션에서
    프레임 오프셋을 고치기 전에는 open-loop이 실제 위치와 1m 넘게 어긋났었음.
    GZ가 없는 줄(로그에 GZ가 안 찍힌 옛날 데이터)은 open-loop으로 폴백.
  - 정적 장애물(H2/H3/H4)은 고정 원기둥, 동적 장애물(dynamic_obstacle*)은
    Y로 스윕한 반투명 밴드로 표시 (실제 위치를 매 프레임 모르므로 가능 범위만 표시).
  - 복도 벽을 반투명 평면으로 같이 그림 (벽 충돌이 이제 실제로 잡히므로).
  - 여러 그룹(예: margin별, N_clear별, 폭별)으로 나눠서 그리고 싶으면 --group-by.

사용 예:
  python3 plot_trajectories_3d.py --csv results/corridor_width_v2.csv \
      --logs results/logs/corridor_width_v2 --group-by corridor_width

  python3 plot_trajectories_3d.py --csv results/dynamic_obstacle_v2.csv \
      --logs results/logs/dynamic_obstacle_v2 --dynamic --y-limit 1.0

  python3 plot_trajectories_3d.py --csv results/h3_dynamic.csv \
      --logs results/logs/h3_dynamic --dynamic --y-limit 1.0 --group-by safety_margin
"""
import argparse
import csv
import math
import re
from collections import defaultdict
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Line3DCollection

PROJECT_DIR = Path(__file__).resolve().parent.parent
OBSTACLES_X = [2.0, 7.0, 12.0]
OBSTACLE_RADIUS = 0.3
OBSTACLE_HEIGHT = 3.0
CEILING_Z = 5.0
WALL_THICKNESS = 0.2
LIDAR_COLOR_CAP = 4.0

TRAJ_RE = re.compile(
    r"Drone:\s*\(\s*(-?\d+\.\d+),\s*(-?\d+\.\d+),\s*(-?\d+\.\d+)\)\s*\|\s*LiDAR:\s*([\d.]+|inf)m")
GZ_RE = re.compile(r"GZ:\s*\(\s*(-?\d+\.\d+),\s*(-?\d+\.\d+),\s*(-?\d+\.\d+)\)")


def load_trajectory(pulse_log_path: Path):
    """[(x,y,z,lidar), ...] - GZ(실측)가 있으면 그걸, 없으면 open-loop으로."""
    if not pulse_log_path.exists():
        return []
    traj = []
    with open(pulse_log_path, errors="replace") as f:
        for line in f:
            m = TRAJ_RE.search(line)
            if not m:
                continue
            lidar = float(m.group(4)) if m.group(4) != "inf" else float("inf")
            gz = GZ_RE.search(line)
            if gz:
                x, y, z = float(gz.group(1)), float(gz.group(2)), float(gz.group(3))
            else:
                x, y, z = float(m.group(1)), float(m.group(2)), float(m.group(3))
            traj.append((x, y, z, lidar))
    return traj


def draw_obstacle_cylinder(ax, ox, oy, radius, height, color="red"):
    theta = np.linspace(0, 2 * np.pi, 24)
    z = np.linspace(0, height, 2)
    tg, zg = np.meshgrid(theta, z)
    ax.plot_surface(ox + radius * np.cos(tg), oy + radius * np.sin(tg), zg,
                     color=color, alpha=0.25, linewidth=0, shade=False)


def draw_dynamic_band(ax, ox, y_limit, radius, height, color="red"):
    """동적 장애물: 실제 y(t)는 모르니 도달 가능한 y범위 전체를 반투명 밴드로."""
    yy = np.linspace(-y_limit - radius, y_limit + radius, 2)
    zz = np.linspace(0, height, 2)
    yg, zg = np.meshgrid(yy, zz)
    xg_front = np.full_like(yg, ox - radius)
    xg_back = np.full_like(yg, ox + radius)
    ax.plot_surface(xg_front, yg, zg, color=color, alpha=0.10, linewidth=0, shade=False)
    ax.plot_surface(xg_back, yg, zg, color=color, alpha=0.10, linewidth=0, shade=False)


def draw_walls(ax, half_width, x_range=(-9, 23), z_top=CEILING_Z):
    xx = np.linspace(*x_range, 2)
    zz = np.linspace(0, z_top, 2)
    xg, zg = np.meshgrid(xx, zz)
    for side in (1, -1):
        yg = np.full_like(xg, side * half_width)
        ax.plot_surface(xg, yg, zg, color="gray", alpha=0.12, linewidth=0, shade=False)


def plot_group(trajs_by_method, title, out_path, half_width, dynamic, y_limit,
                n_sample=4, x_range=(-9, 23)):
    methods = list(trajs_by_method.keys())
    fig = plt.figure(figsize=(8 * len(methods), 7))
    last_lc = None

    for i, method in enumerate(methods):
        ax = fig.add_subplot(1, len(methods), i + 1, projection="3d")
        draw_walls(ax, half_width, x_range=x_range)
        for ox in OBSTACLES_X:
            if dynamic:
                draw_dynamic_band(ax, ox, y_limit, OBSTACLE_RADIUS, OBSTACLE_HEIGHT)
            else:
                draw_obstacle_cylinder(ax, ox, 0.0, OBSTACLE_RADIUS, OBSTACLE_HEIGHT)

        segs, colors, inf_pts = [], [], []
        sample = [t for t in trajs_by_method[method] if t][:n_sample]
        for traj in sample:
            pts = np.array([[p[0], p[1], p[2]] for p in traj])
            lidars = [min(p[3], LIDAR_COLOR_CAP) for p in traj]
            for j in range(len(pts) - 1):
                segs.append([pts[j], pts[j + 1]])
                colors.append(lidars[j])
            for p in traj:
                if p[3] == float("inf"):
                    inf_pts.append((p[0], p[1], p[2]))

        if segs:
            lc = Line3DCollection(segs, cmap="RdYlGn", array=np.array(colors),
                                   norm=plt.Normalize(0, LIDAR_COLOR_CAP), linewidths=2.2)
            ax.add_collection3d(lc)
            last_lc = lc
        if inf_pts:
            xs, ys, zs = zip(*inf_pts)
            ax.scatter(xs, ys, zs, color="lightgray", s=3, alpha=0.4, label="lidar = inf")

        ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)"); ax.set_zlabel("z (m)")
        ax.set_title(f"{method}  (n={len(sample)} trials shown)")
        ax.set_xlim(*x_range); ax.set_ylim(-half_width - 0.3, half_width + 0.3); ax.set_zlim(0, CEILING_Z)
        if inf_pts:
            ax.legend(loc="upper left", fontsize=8)

    if last_lc is not None:
        cbar = fig.colorbar(last_lc, ax=fig.axes, shrink=0.6, pad=0.02)
        cbar.set_label(f"LiDAR distance (m, capped {LIDAR_COLOR_CAP}m)")
    fig.suptitle(f"{title}  ({'dynamic obstacle band' if dynamic else 'static obstacles'} shown, "
                 f"GZ real pose)")
    fig.savefig(out_path, dpi=140)
    plt.close(fig)
    print(f"저장됨: {out_path}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", required=True)
    ap.add_argument("--logs", default=None, help="기본: <csv 위치>/logs/<csv 이름(확장자 제외)>")
    ap.add_argument("--out", default=None, help="기본: results/plots_final/traj3d_<csv 이름>")
    ap.add_argument("--group-by", default=None,
                     help="CSV 컬럼명으로 그림을 나눠 찍음 (예: corridor_width, safety_margin, n_clear)")
    ap.add_argument("--dynamic", action="store_true", help="장애물을 동적(스윕 밴드)으로 표시")
    ap.add_argument("--y-limit", type=float, default=1.0, help="--dynamic일 때 장애물 Y 이동 한계")
    ap.add_argument("--half-width", type=float, default=2.0, help="복도 반폭 (그룹 컬럼이 폭이면 자동 사용)")
    ap.add_argument("--n-sample", type=int, default=4, help="방법당 그릴 궤적 수")
    args = ap.parse_args()

    csv_path = PROJECT_DIR / args.csv
    logs_dir = Path(args.logs) if args.logs else csv_path.parent / "logs" / csv_path.stem
    out_dir = Path(args.out) if args.out else PROJECT_DIR / "results" / "plots_final" / f"traj3d_{csv_path.stem}"
    out_dir.mkdir(parents=True, exist_ok=True)

    rows = list(csv.DictReader(open(csv_path)))
    group_vals = sorted({r[args.group_by] for r in rows}, key=lambda v: float(v)) if args.group_by else [None]

    for gv in group_vals:
        grows = rows if gv is None else [r for r in rows if r[args.group_by] == gv]
        half_width = float(gv) / 2.0 if args.group_by == "corridor_width" and gv else args.half_width

        trajs_by_method = defaultdict(list)
        for r in grows:
            tag = f"trial{int(r['trial_id']):03d}_{r['method']}"
            sub = ""
            if "corridor_width" in r and args.group_by != "corridor_width":
                pass
            p = None
            for cand in logs_dir.glob(f"**/{tag}_pulse.log"):
                p = cand; break
            trajs_by_method[r["method"]].append(load_trajectory(p) if p else [])

        title = csv_path.stem if gv is None else f"{csv_path.stem}  ({args.group_by}={gv})"
        fname = "trajectory_3d.png" if gv is None else f"trajectory_3d_{args.group_by}_{gv}.png"
        plot_group(trajs_by_method, title, out_dir / fname, half_width,
                   args.dynamic, args.y_limit, n_sample=args.n_sample)


if __name__ == "__main__":
    main()

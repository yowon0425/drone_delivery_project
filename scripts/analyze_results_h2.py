#!/usr/bin/env python3
"""
analyze_corridor_width.py
--------------------------
run_corridor_width_experiment.py가 만든 results/corridor_width.csv +
results/logs/corridor_width/width_{W}/*_pulse.log 를 읽어서
복도 폭(corridor_width) x 방법(vertical/apf) 조합별 요약 통계를 출력하고
"H2 핵심 그래프"인 폭에 따른 충돌률 변화 곡선을 저장한다.

analyze_results.py(H1: method_comparison.csv)와 구조는 같지만, corridor_width
축이 하나 더 있다는 게 핵심 차이:
  - CSV에 method 말고 corridor_width 컬럼이 추가로 있음
  - 로그 경로가 logs/corridor_width/width_{W:.1f}/trial{id:03d}_{method}_pulse.log
    로 폭별 서브폴더 밑에 있음 (run_corridor_width_experiment.py의 log_dir 참고)
  - 장애물 위치/반경(x=2,7,12, r=0.3)은 폭이 바뀌어도 control variable이라
    그대로지만, 복도 벽(CORRIDOR_HALF_WIDTH)은 폭마다 다르므로 top-down
    시각화에서 벽 선을 폭별로 다시 그려야 함
  - H2의 핵심 가설("복도가 좁아질수록 apf 성공률 급감, vertical은 유지")을
    검증하는 그래프(collision_rate_vs_width.png)가 새로 추가됨

사용법:
    python3 analyze_corridor_width.py
    python3 analyze_corridor_width.py --csv results/corridor_width.csv --logs results/logs/corridor_width
"""
from __future__ import annotations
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

PROJECT_DIR = Path(__file__).resolve().parent.parent
OBSTACLES = [(2.0, 0.0, 0.3), (7.0, 0.0, 0.3), (12.0, 0.0, 0.3)]  # x, y, radius (control variable, 폭 무관)
OBSTACLE_HEIGHT = 3.0
DRONE_RADIUS = 0.24  # pulse_experiment.py의 check_collision()과 동일 (control variable)
LIDAR_COLOR_CAP = 4.0  # 이 이상 거리는 전부 "안전"으로 취급해 색상 스케일 고정

TRAJ_RE = re.compile(
    r"Drone:\s*\(\s*(-?\d+\.\d+),\s*(-?\d+\.\d+),\s*(-?\d+\.\d+)\)\s*\|\s*LiDAR:\s*([\d.]+|inf)m\s*\|\s*(\w+)"
)


def load_csv(csv_path: Path) -> list[dict]:
    with open(csv_path, newline="") as f:
        rows = list(csv.DictReader(f))
    for r in rows:
        r["corridor_width"] = float(r["corridor_width"])
    return rows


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


def pulse_log_path_for(logs_dir: Path, row: dict) -> Path:
    width_tag = f"{row['corridor_width']:.1f}"
    tag = f"trial{int(row['trial_id']):03d}_{row['method']}"
    return logs_dir / f"width_{width_tag}" / f"{tag}_pulse.log"


def sorted_widths(rows: list[dict]) -> list[float]:
    return sorted({r["corridor_width"] for r in rows}, reverse=True)  # 넓은 폭 -> 좁은 폭 순


# ─────────────────────────────────────────────
# 요약 통계 (폭 x 방법)
# ─────────────────────────────────────────────

def print_summary(rows: list[dict]):
    widths = sorted_widths(rows)
    by_width_method = defaultdict(list)
    for r in rows:
        by_width_method[(r["corridor_width"], r["method"])].append(r)

    print("=" * 78)
    print(f"총 {len(rows)} trial  (폭: {widths})")
    print("=" * 78)

    for width in widths:
        print(f"\n### 복도 폭 {width:.1f}m ###")
        methods = sorted({r["method"] for r in rows if r["corridor_width"] == width})
        for method in methods:
            trials = by_width_method[(width, method)]
            n = len(trials)
            results = defaultdict(int)
            for t in trials:
                results[t["result"]] += 1

            print(f"  [{method:8s}] n={n}")
            for result_type, count in sorted(results.items(), key=lambda kv: -kv[1]):
                print(f"      {result_type:15s} {count:3d}  ({100*count/n:.1f}%)")

            elapsed = [float(t["elapsed_sec"]) for t in trials
                       if t["result"] == "success" and t["elapsed_sec"]]
            if elapsed:
                print(f"      성공 trial 소요시간: mean={statistics.mean(elapsed):.2f}s  "
                      f"std={statistics.pstdev(elapsed):.2f}s  "
                      f"min={min(elapsed):.2f}s  max={max(elapsed):.2f}s")

            collision_notes = [t["note"] for t in trials if t["result"] == "collision" and t["note"]]
            if collision_notes:
                print(f"      충돌 위치: {collision_notes}")

    print()
    print("-" * 78)
    print("해석 시 주의할 점:")
    print("  * H2 핵심 가설은 '폭이 좁아질수록 apf 성공률(또는 충돌률)이 vertical보다")
    print("    더 크게 나빠지는가' 이므로, 위 표를 폭 오름차순으로 눈으로 훑는 것보다")
    print("    collision_rate_vs_width.png (아래 plot_collision_rate_vs_width 함수)를")
    print("    먼저 보는 게 빠릅니다.")
    print("-" * 78)


# ─────────────────────────────────────────────
# H2 핵심 그래프: 폭에 따른 충돌률/성공률 변화
# ─────────────────────────────────────────────

def compute_rate_curves(rows: list[dict]):
    """widths(내림차순 아님, 오름차순으로 반환 - 그래프 x축용), method -> [rate...] 딕셔너리 생성."""
    widths = sorted({r["corridor_width"] for r in rows})  # 그래프는 좁은 -> 넓은 순이 보기 편함
    methods = sorted({r["method"] for r in rows})

    collision_rate = {m: [] for m in methods}
    success_rate = {m: [] for m in methods}

    for width in widths:
        for method in methods:
            trials = [r for r in rows if r["corridor_width"] == width and r["method"] == method]
            n = len(trials)
            if n == 0:
                collision_rate[method].append(float("nan"))
                success_rate[method].append(float("nan"))
                continue
            n_collision = sum(1 for t in trials if t["result"] == "collision")
            n_success = sum(1 for t in trials if t["result"] == "success")
            collision_rate[method].append(100 * n_collision / n)
            success_rate[method].append(100 * n_success / n)

    return widths, collision_rate, success_rate


def plot_collision_rate_vs_width(rows: list[dict], out_dir: Path):
    """H2 핵심 그래프: x=corridor_width, y=충돌률(%). vertical vs apf 비교.
    가설이 맞다면 apf 선이 폭이 좁아질수록(왼쪽으로 갈수록) 급격히 올라가고
    vertical 선은 낮게 유지돼야 함."""
    out_dir.mkdir(parents=True, exist_ok=True)
    widths, collision_rate, success_rate = compute_rate_curves(rows)
    markers = {"vertical": "o", "apf": "s"}
    colors = {"vertical": "tab:blue", "apf": "tab:orange"}

    fig, axes = plt.subplots(1, 2, figsize=(11, 4.5))

    ax = axes[0]
    for method, rates in collision_rate.items():
        ax.plot(widths, rates, marker=markers.get(method, "x"), color=colors.get(method, "gray"),
                label=method)
    ax.set_xlabel("corridor width (m)")
    ax.set_ylabel("collision rate (%)")
    ax.set_title("Collision rate vs corridor width")
    ax.invert_xaxis()  # 왼쪽으로 갈수록 좁아지게(가설 읽기 편하도록)
    ax.set_ylim(-5, 105)
    ax.grid(alpha=0.3)
    ax.legend()

    ax = axes[1]
    for method, rates in success_rate.items():
        ax.plot(widths, rates, marker=markers.get(method, "x"), color=colors.get(method, "gray"),
                label=method)
    ax.set_xlabel("corridor width (m)")
    ax.set_ylabel("success rate (%)")
    ax.set_title("Success rate vs corridor width")
    ax.invert_xaxis()
    ax.set_ylim(-5, 105)
    ax.grid(alpha=0.3)
    ax.legend()

    fig.tight_layout()
    fig.savefig(out_dir / "collision_rate_vs_width.png", dpi=150)
    plt.close(fig)
    print(f"저장됨: {out_dir / 'collision_rate_vs_width.png'}  <- H2 핵심 그래프")


# ─────────────────────────────────────────────
# 장애물 근접(clearance) 진단 — 폭별로 분리
# ─────────────────────────────────────────────

def report_close_calls(rows: list[dict], logs_dir: Path, top_n: int = 5):
    print()
    print("=" * 78)
    print("장애물 근접(clearance) 진단 - open-loop 좌표 기준, check_collision()과 동일 공식")
    print("(주의: 실제 mavros 위치가 아니라 스크립트 내부 좌표 기준. 실물 검증은 아님)")
    print("=" * 78)

    widths = sorted_widths(rows)
    for width in widths:
        width_rows = [r for r in rows if r["corridor_width"] == width]
        methods = sorted({r["method"] for r in width_rows})
        print(f"\n### 복도 폭 {width:.1f}m ###")
        for method in methods:
            trials = [r for r in width_rows if r["method"] == method]
            entries = []  # (clearance, trial_id, x, y, z, state, lidar, obs_x)
            for r in trials:
                traj = load_trajectory(pulse_log_path_for(logs_dir, r))
                for x, y, z, lidar, state in traj:
                    if z > OBSTACLE_HEIGHT + 0.2:
                        continue
                    for ox, oy, orad in OBSTACLES:
                        dist = math.hypot(x - ox, y - oy)
                        clearance = dist - (orad + DRONE_RADIUS)
                        entries.append((clearance, r["trial_id"], x, y, z, state, lidar, ox))

            if not entries:
                continue
            entries.sort(key=lambda e: e[0])
            print(f"  [{method}] 여유거리 최소 {top_n}개 (전체 {len(entries)}개 근접샘플 중):")
            for clearance, tid, x, y, z, state, lidar, ox in entries[:top_n]:
                lidar_str = "inf" if lidar == float("inf") else f"{lidar:.2f}"
                print(f"      clearance={clearance:5.2f}m  trial={tid:>3}  "
                      f"(x={x:6.2f}, y={y:6.2f}, z={z:5.2f})  state={state:14s} "
                      f"lidar={lidar_str:>5}m  obs_x={ox}")

            blind_spots = [e for e in entries if e[6] == float("inf") and e[0] < 1.5]
            if blind_spots:
                print(f"      ! lidar=inf인데 open-loop 여유거리<1.5m인 샘플 {len(blind_spots)}개 "
                      f"(진짜 근접인데 놓쳤을 가능성)")
            else:
                print("      블라인드스팟 후보 없음")


# ─────────────────────────────────────────────
# 궤적 시각화 (폭별로 그림을 따로 저장)
# ─────────────────────────────────────────────

def _draw_obstacles_topdown(ax, half_width: float):
    for ox, oy, r in OBSTACLES:
        ax.add_patch(plt.Circle((ox, oy), r, color="red", alpha=0.3, zorder=0))
    ax.axhline(half_width, color="gray", lw=1)
    ax.axhline(-half_width, color="gray", lw=1)


def _draw_obstacles_side(ax):
    for ox, oy, r in OBSTACLES:
        ax.add_patch(plt.Rectangle((ox - r, 0), 2 * r, OBSTACLE_HEIGHT, color="red", alpha=0.3, zorder=0))


def plot_trajectories_per_width(rows: list[dict], logs_dir: Path, out_dir: Path):
    out_dir.mkdir(parents=True, exist_ok=True)
    colors = {"vertical": "tab:blue", "apf": "tab:orange"}
    widths = sorted_widths(rows)

    for width in widths:
        width_rows = [r for r in rows if r["corridor_width"] == width]
        methods = sorted({r["method"] for r in width_rows})
        trajs_by_method = {
            m: [load_trajectory(pulse_log_path_for(logs_dir, r))
                for r in width_rows if r["method"] == m]
            for m in methods
        }
        half_width = width / 2.0
        tag = f"{width:.1f}".replace(".", "_")

        # --- Top-down (X-Y) ---
        fig, ax = plt.subplots(figsize=(12, 4))
        _draw_obstacles_topdown(ax, half_width)
        for method, trajs in trajs_by_method.items():
            for i, traj in enumerate(trajs):
                if not traj:
                    continue
                xs = [p[0] for p in traj]
                ys = [p[1] for p in traj]
                ax.plot(xs, ys, color=colors.get(method, "gray"), alpha=0.25, lw=1,
                         label=method if i == 0 else None)
        ax.set_xlabel("x (m)")
        ax.set_ylabel("y (m)")
        ax.set_title(f"Top-down trajectory (X-Y) — width={width:.1f}m — vertical vs apf")
        ax.legend()
        ax.set_aspect("equal", adjustable="datalim")
        fig.tight_layout()
        fig.savefig(out_dir / f"trajectory_topdown_w{tag}.png", dpi=150)
        plt.close(fig)

        # --- Side view (X-Z) ---
        fig, ax = plt.subplots(figsize=(12, 4))
        _draw_obstacles_side(ax)
        for method, trajs in trajs_by_method.items():
            for i, traj in enumerate(trajs):
                if not traj:
                    continue
                xs = [p[0] for p in traj]
                zs = [p[2] for p in traj]
                ax.plot(xs, zs, color=colors.get(method, "gray"), alpha=0.25, lw=1,
                         label=method if i == 0 else None)
        ax.set_xlabel("x (m)")
        ax.set_ylabel("z (m)")
        ax.set_title(f"Side-view trajectory (X-Z) — width={width:.1f}m")
        ax.legend()
        fig.tight_layout()
        fig.savefig(out_dir / f"trajectory_side_w{tag}.png", dpi=150)
        plt.close(fig)

        print(f"저장됨: {out_dir / f'trajectory_topdown_w{tag}.png'}")
        print(f"저장됨: {out_dir / f'trajectory_side_w{tag}.png'}")


def plot_3d_trajectory_per_width(rows: list[dict], logs_dir: Path, out_dir: Path, n_sample_trials: int = 3):
    """가장 좁은 폭 하나만 3D로 그림 (전체 폭 다 그리면 너무 많음).
    필요하면 widths_to_plot 인자로 조정."""
    out_dir.mkdir(parents=True, exist_ok=True)
    widths = sorted_widths(rows)
    narrowest = min(widths)
    width_rows = [r for r in rows if r["corridor_width"] == narrowest]
    methods = sorted({r["method"] for r in width_rows})

    fig = plt.figure(figsize=(14, 6))
    ax = fig.add_subplot(111, projection="3d")

    for ox, oy, orad in OBSTACLES:
        theta = np.linspace(0, 2 * np.pi, 24)
        z = np.linspace(0, OBSTACLE_HEIGHT, 2)
        theta_grid, z_grid = np.meshgrid(theta, z)
        x_grid = ox + orad * np.cos(theta_grid)
        y_grid = oy + orad * np.sin(theta_grid)
        ax.plot_surface(x_grid, y_grid, z_grid, color="red", alpha=0.25, linewidth=0, shade=False)

    all_segments, all_colors = [], []
    inf_pts = []
    for method in methods:
        trajs = [load_trajectory(pulse_log_path_for(logs_dir, r))
                 for r in width_rows if r["method"] == method]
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

    half_width = narrowest / 2.0
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_zlabel("z (m)")
    ax.set_title(f"3D trajectory colored by LiDAR distance — narrowest width={narrowest:.1f}m "
                 f"(sample x{n_sample_trials} per method)")
    ax.set_xlim(-9, 18)
    ax.set_ylim(-half_width - 1, half_width + 1)
    ax.set_zlim(0, 5)
    ax.legend(loc="upper left")
    fig.tight_layout()
    tag = f"{narrowest:.1f}".replace(".", "_")
    fig.savefig(out_dir / f"trajectory_3d_w{tag}.png", dpi=150)
    plt.close(fig)
    print(f"저장됨: {out_dir / f'trajectory_3d_w{tag}.png'}")


def plot_elapsed_by_width(rows: list[dict], out_dir: Path):
    widths = sorted_widths(rows)
    methods = sorted({r["method"] for r in rows})
    colors = {"vertical": "tab:blue", "apf": "tab:orange"}

    fig, ax = plt.subplots(figsize=(8, 4.5))
    n_methods = len(methods)
    box_width = 0.8 / n_methods

    for mi, method in enumerate(methods):
        positions = []
        data = []
        for wi, width in enumerate(widths):
            vals = [float(r["elapsed_sec"]) for r in rows
                    if r["corridor_width"] == width and r["method"] == method
                    and r["result"] == "success" and r["elapsed_sec"]]
            if vals:
                positions.append(wi + (mi - (n_methods - 1) / 2) * box_width)
                data.append(vals)
        if data:
            bp = ax.boxplot(data, positions=positions, widths=box_width * 0.9,
                             patch_artist=True)
            for box in bp["boxes"]:
                box.set_facecolor(colors.get(method, "gray"))
                box.set_alpha(0.5)

    ax.set_xticks(range(len(widths)))
    ax.set_xticklabels([f"{w:.1f}" for w in widths])
    ax.set_xlabel("corridor width (m)")
    ax.set_ylabel("elapsed_sec (successful trials only)")
    ax.set_title("Elapsed time by corridor width and method")
    handles = [plt.Rectangle((0, 0), 1, 1, color=colors.get(m, "gray"), alpha=0.5) for m in methods]
    ax.legend(handles, methods)
    fig.tight_layout()
    fig.savefig(out_dir / "elapsed_sec_by_width_boxplot.png", dpi=150)
    plt.close(fig)
    print(f"저장됨: {out_dir / 'elapsed_sec_by_width_boxplot.png'}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--csv", default="results/corridor_width.csv")
    parser.add_argument("--logs", default="results/logs/corridor_width")
    parser.add_argument("--out", default="results/plots_corridor_width")
    parser.add_argument("--skip-trajectories", action="store_true",
                         help="폭별 top-down/side 궤적 그림은 시간이 걸리므로(폭 수 x 2장) 건너뛰고 싶을 때")
    args = parser.parse_args()

    csv_path = PROJECT_DIR / args.csv
    logs_dir = PROJECT_DIR / args.logs
    out_dir = PROJECT_DIR / args.out

    rows = load_csv(csv_path)
    print_summary(rows)
    report_close_calls(rows, logs_dir)

    plot_collision_rate_vs_width(rows, out_dir)
    plot_elapsed_by_width(rows, out_dir)

    if not args.skip_trajectories:
        plot_trajectories_per_width(rows, logs_dir, out_dir)
        plot_3d_trajectory_per_width(rows, logs_dir, out_dir)


if __name__ == "__main__":
    main()
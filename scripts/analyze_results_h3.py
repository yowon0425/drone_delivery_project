#!/usr/bin/env python3
"""
analyze_results_h3.py
----------------------
run_safety_margin_experiment.py가 만든 results/safety_margin.csv +
results/logs/safety_margin/margin_{M}/*_pulse.log 를 읽어서
안전 여유(safety_margin) / 감지 임계거리(d_safe)별 요약 통계를 출력하고
H3 핵심 그래프(마진에 따른 충돌률 / 통과 소요시간 변화)를 저장한다.

analyze_results_h2.py(복도 폭 축)와 구조는 같고, 축이 corridor_width 대신
safety_margin 하나라는 점, 기본 방법이 vertical 하나라는 점이 다르다.

H3 가설: margin이 이론값(1.1m)보다 작으면 충돌률이 오르고, 크면 통과
소요시간(비행효율)이 나빠진다 -> 이론값 부근이 최적.

사용법:
    python3 analyze_results_h3.py
    python3 analyze_results_h3.py --csv results/safety_margin.csv --logs results/logs/safety_margin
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

PROJECT_DIR = Path(__file__).resolve().parent.parent
OBSTACLES = [(2.0, 0.0, 0.3), (7.0, 0.0, 0.3), (12.0, 0.0, 0.3)]  # control variable
OBSTACLE_HEIGHT = 3.0
CORRIDOR_HALF_WIDTH = 2.0  # main.world 4m 고정 (H3에서는 폭 안 바꿈)
DRONE_RADIUS = 0.24
THEORY_MARGIN = 1.1  # 논문 수식 3.6 이론값

TRAJ_RE = re.compile(
    r"Drone:\s*\(\s*(-?\d+\.\d+),\s*(-?\d+\.\d+),\s*(-?\d+\.\d+)\)\s*\|\s*LiDAR:\s*([\d.]+|inf)m\s*\|\s*(\w+)"
)


def load_csv(csv_path: Path) -> list[dict]:
    with open(csv_path, newline="") as f:
        rows = list(csv.DictReader(f))
    for r in rows:
        r["safety_margin"] = float(r["safety_margin"])
        r["d_safe"] = float(r["d_safe"])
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
                traj.append((x, y, z, lidar, m.group(5)))
    return traj


def pulse_log_path_for(logs_dir: Path, row: dict) -> Path:
    tag = f"trial{int(row['trial_id']):03d}_{row['method']}"
    return logs_dir / f"margin_{row['safety_margin']:.2f}" / f"{tag}_pulse.log"


def sorted_margins(rows: list[dict]) -> list[float]:
    return sorted({r["safety_margin"] for r in rows})


# ─────────────────────────────────────────────
# 요약 통계 (margin x 방법)
# ─────────────────────────────────────────────

def print_summary(rows: list[dict]):
    margins = sorted_margins(rows)
    by_key = defaultdict(list)
    for r in rows:
        by_key[(r["safety_margin"], r["method"])].append(r)

    print("=" * 78)
    print(f"총 {len(rows)} trial  (margin: {margins},  이론값 {THEORY_MARGIN}m)")
    print("=" * 78)

    for margin in margins:
        d_safe = next((r["d_safe"] for r in rows if r["safety_margin"] == margin), None)
        print(f"\n### safety_margin {margin:.2f}m  (d_safe={d_safe:.2f}m) ###")
        methods = sorted({r["method"] for r in rows if r["safety_margin"] == margin})
        for method in methods:
            trials = by_key[(margin, method)]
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
    print("해석: margin이 이론값(1.1m)보다 작으면 충돌률↑, 크면 통과 소요시간↑ 를 기대.")
    print("      collision_elapsed_vs_margin.png 를 먼저 볼 것.")
    print("-" * 78)


# ─────────────────────────────────────────────
# H3 핵심 그래프
# ─────────────────────────────────────────────

def compute_curves(rows: list[dict]):
    margins = sorted_margins(rows)
    methods = sorted({r["method"] for r in rows})
    collision_rate = {m: [] for m in methods}
    elapsed_mean = {m: [] for m in methods}
    elapsed_std = {m: [] for m in methods}

    for margin in margins:
        for method in methods:
            trials = [r for r in rows if r["safety_margin"] == margin and r["method"] == method]
            n = len(trials)
            if n == 0:
                collision_rate[method].append(float("nan"))
                elapsed_mean[method].append(float("nan"))
                elapsed_std[method].append(float("nan"))
                continue
            n_collision = sum(1 for t in trials if t["result"] == "collision")
            collision_rate[method].append(100 * n_collision / n)
            elapsed = [float(t["elapsed_sec"]) for t in trials
                       if t["result"] == "success" and t["elapsed_sec"]]
            elapsed_mean[method].append(statistics.mean(elapsed) if elapsed else float("nan"))
            elapsed_std[method].append(statistics.pstdev(elapsed) if len(elapsed) > 1 else 0.0)

    return margins, collision_rate, elapsed_mean, elapsed_std


def plot_collision_elapsed_vs_margin(rows: list[dict], out_dir: Path):
    out_dir.mkdir(parents=True, exist_ok=True)
    margins, collision_rate, elapsed_mean, elapsed_std = compute_curves(rows)
    markers = {"vertical": "o", "apf": "s"}
    colors = {"vertical": "tab:blue", "apf": "tab:orange"}

    fig, axes = plt.subplots(1, 2, figsize=(11, 4.5))

    ax = axes[0]
    for method, rates in collision_rate.items():
        ax.plot(margins, rates, marker=markers.get(method, "x"),
                color=colors.get(method, "gray"), label=method)
    ax.axvline(THEORY_MARGIN, color="red", ls="--", alpha=0.6, label=f"이론값 {THEORY_MARGIN}m")
    ax.set_xlabel("safety margin (m)")
    ax.set_ylabel("collision rate (%)")
    ax.set_title("Collision rate vs safety margin")
    ax.set_ylim(-5, 105)
    ax.grid(alpha=0.3)
    ax.legend()

    ax = axes[1]
    for method in elapsed_mean:
        ax.errorbar(margins, elapsed_mean[method], yerr=elapsed_std[method],
                    marker=markers.get(method, "x"), color=colors.get(method, "gray"),
                    capsize=3, label=method)
    ax.axvline(THEORY_MARGIN, color="red", ls="--", alpha=0.6, label=f"이론값 {THEORY_MARGIN}m")
    ax.set_xlabel("safety margin (m)")
    ax.set_ylabel("elapsed time (s, success trials)")
    ax.set_title("Passage time vs safety margin (flight efficiency)")
    ax.grid(alpha=0.3)
    ax.legend()

    fig.tight_layout()
    fig.savefig(out_dir / "collision_elapsed_vs_margin.png", dpi=150)
    plt.close(fig)
    print(f"저장됨: {out_dir / 'collision_elapsed_vs_margin.png'}  <- H3 핵심 그래프")


# ─────────────────────────────────────────────
# 장애물 근접(clearance) 진단 — margin별
# ─────────────────────────────────────────────

def report_close_calls(rows: list[dict], logs_dir: Path, top_n: int = 5):
    print()
    print("=" * 78)
    print("장애물 근접(clearance) 진단 - open-loop 좌표 기준, check_collision()과 동일 공식")
    print("=" * 78)
    for margin in sorted_margins(rows):
        margin_rows = [r for r in rows if r["safety_margin"] == margin]
        print(f"\n### safety_margin {margin:.2f}m ###")
        for method in sorted({r["method"] for r in margin_rows}):
            entries = []
            for r in [x for x in margin_rows if x["method"] == method]:
                for x, y, z, lidar, state in load_trajectory(pulse_log_path_for(logs_dir, r)):
                    if z > OBSTACLE_HEIGHT + 0.2:
                        continue
                    for ox, oy, orad in OBSTACLES:
                        clearance = math.hypot(x - ox, y - oy) - (orad + DRONE_RADIUS)
                        entries.append((clearance, r["trial_id"], x, y, z, state, ox))
            if not entries:
                continue
            entries.sort(key=lambda e: e[0])
            print(f"  [{method}] 여유거리 최소 {top_n}개 (전체 {len(entries)}개 근접샘플 중):")
            for clearance, tid, x, y, z, state, ox in entries[:top_n]:
                print(f"      clearance={clearance:5.2f}m  trial={tid:>3}  "
                      f"(x={x:6.2f}, y={y:6.2f}, z={z:5.2f})  state={state:14s} obs_x={ox}")


# ─────────────────────────────────────────────
# 궤적 시각화 (margin별 side view)
# ─────────────────────────────────────────────

def plot_trajectories_per_margin(rows: list[dict], logs_dir: Path, out_dir: Path):
    out_dir.mkdir(parents=True, exist_ok=True)
    colors = {"vertical": "tab:blue", "apf": "tab:orange"}
    for margin in sorted_margins(rows):
        margin_rows = [r for r in rows if r["safety_margin"] == margin]
        tag = f"{margin:.2f}".replace(".", "_")

        fig, (ax_xy, ax_xz) = plt.subplots(2, 1, figsize=(12, 7))
        for ox, oy, r in OBSTACLES:
            ax_xy.add_patch(plt.Circle((ox, oy), r, color="red", alpha=0.3, zorder=0))
            ax_xz.add_patch(plt.Rectangle((ox - r, 0), 2 * r, OBSTACLE_HEIGHT, color="red", alpha=0.3, zorder=0))
        ax_xy.axhline(CORRIDOR_HALF_WIDTH, color="gray", lw=1)
        ax_xy.axhline(-CORRIDOR_HALF_WIDTH, color="gray", lw=1)

        for method in sorted({r["method"] for r in margin_rows}):
            for i, r in enumerate(x for x in margin_rows if x["method"] == method):
                traj = load_trajectory(pulse_log_path_for(logs_dir, r))
                if not traj:
                    continue
                xs = [p[0] for p in traj]
                ax_xy.plot(xs, [p[1] for p in traj], color=colors.get(method, "gray"),
                           alpha=0.25, lw=1, label=method if i == 0 else None)
                ax_xz.plot(xs, [p[2] for p in traj], color=colors.get(method, "gray"),
                           alpha=0.25, lw=1, label=method if i == 0 else None)

        ax_xy.set_title(f"Top-down (X-Y) — margin={margin:.2f}m")
        ax_xy.set_xlabel("x (m)"); ax_xy.set_ylabel("y (m)"); ax_xy.legend()
        ax_xz.set_title(f"Side-view (X-Z) — margin={margin:.2f}m  (d_safe 클수록 일찍/높이 상승)")
        ax_xz.set_xlabel("x (m)"); ax_xz.set_ylabel("z (m)"); ax_xz.legend()
        fig.tight_layout()
        fig.savefig(out_dir / f"trajectory_margin_{tag}.png", dpi=150)
        plt.close(fig)
        print(f"저장됨: {out_dir / f'trajectory_margin_{tag}.png'}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--csv", default="results/safety_margin.csv")
    parser.add_argument("--logs", default="results/logs/safety_margin")
    parser.add_argument("--out", default="results/plots_safety_margin")
    parser.add_argument("--skip-trajectories", action="store_true")
    args = parser.parse_args()

    rows = load_csv(PROJECT_DIR / args.csv)
    logs_dir = PROJECT_DIR / args.logs
    out_dir = PROJECT_DIR / args.out

    print_summary(rows)
    report_close_calls(rows, logs_dir)
    plot_collision_elapsed_vs_margin(rows, out_dir)
    if not args.skip_trajectories:
        plot_trajectories_per_margin(rows, logs_dir, out_dir)


if __name__ == "__main__":
    main()

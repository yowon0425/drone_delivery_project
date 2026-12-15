#!/usr/bin/env python3
"""
analyze_results_h4.py
----------------------
run_nclear_experiment.py가 만든 results/nclear.csv +
results/logs/nclear/nclear_{NNN}/*_pulse.log 를 읽어서
통과 판정 주기(N_clear)별 요약 통계를 출력하고 H4 핵심 그래프
(N_clear에 따른 충돌률 / 통과 소요시간 / 하강 중 재상승 빈도)를 저장한다.

analyze_results_h3.py와 구조는 같고, 축이 safety_margin 대신 n_clear다.
추가로 pulse 로그의 "다시 CLIMB" 경고를 세서 "하강 중 재상승 빈도"를 집계한다
(N_clear가 너무 작으면 아직 장애물 위인데 통과로 오판 -> DESCEND_BACK에서
다시 장애물이 잡혀 재상승, 즉 요요 현상).

H4 가설: N_clear가 너무 작으면 재상승↑·충돌↑, 너무 크면 통과 소요시간↑.
설계값(코드 CLEAR_THRESHOLD) = 40주기(4.0s). 논문도 이 값 기준으로 재서술.

사용법:
    python3 analyze_results_h4.py
    python3 analyze_results_h4.py --csv results/nclear.csv --logs results/logs/nclear
"""
from __future__ import annotations
import argparse
import csv
import math
import re
import statistics
from collections import defaultdict
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

PROJECT_DIR = Path(__file__).resolve().parent.parent
OBSTACLES = [(2.0, 0.0, 0.3), (7.0, 0.0, 0.3), (12.0, 0.0, 0.3)]  # control variable
OBSTACLE_HEIGHT = 3.0
CORRIDOR_HALF_WIDTH = 2.0
DRONE_RADIUS = 0.24
THEORY_N_CLEAR = 40  # 설계값 (현재 코드 CLEAR_THRESHOLD = 40, 4.0s). 논문도 이 값 기준으로 재서술.

TRAJ_RE = re.compile(
    r"Drone:\s*\(\s*(-?\d+\.\d+),\s*(-?\d+\.\d+),\s*(-?\d+\.\d+)\)\s*\|\s*LiDAR:\s*([\d.]+|inf)m\s*\|\s*(\w+)"
)
RECLIMB_RE = re.compile(r"다시 CLIMB")


def load_csv(csv_path: Path) -> list[dict]:
    with open(csv_path, newline="") as f:
        rows = list(csv.DictReader(f))
    for r in rows:
        r["n_clear"] = int(r["n_clear"])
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


def count_reclimbs(pulse_log_path: Path) -> int:
    if not pulse_log_path.exists():
        return 0
    with open(pulse_log_path, errors="replace") as f:
        return sum(1 for line in f if RECLIMB_RE.search(line))


def pulse_log_path_for(logs_dir: Path, row: dict) -> Path:
    tag = f"trial{int(row['trial_id']):03d}_{row['method']}"
    return logs_dir / f"nclear_{row['n_clear']:03d}" / f"{tag}_pulse.log"


def sorted_nclears(rows: list[dict]) -> list[int]:
    return sorted({r["n_clear"] for r in rows})


# ─────────────────────────────────────────────
# 요약 통계
# ─────────────────────────────────────────────

def print_summary(rows: list[dict], logs_dir: Path):
    nclears = sorted_nclears(rows)
    by_key = defaultdict(list)
    for r in rows:
        by_key[(r["n_clear"], r["method"])].append(r)

    print("=" * 78)
    print(f"총 {len(rows)} trial  (N_clear: {nclears},  설계값 {THEORY_N_CLEAR}주기 = 4.0s)")
    print("=" * 78)

    for n_clear in nclears:
        print(f"\n### N_clear {n_clear}주기  (~{n_clear * 0.1:.1f}s) ###")
        for method in sorted({r["method"] for r in rows if r["n_clear"] == n_clear}):
            trials = by_key[(n_clear, method)]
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
                      f"std={statistics.pstdev(elapsed):.2f}s")

            reclimbs = [count_reclimbs(pulse_log_path_for(logs_dir, t)) for t in trials]
            total_rc = sum(reclimbs)
            n_with_rc = sum(1 for c in reclimbs if c > 0)
            print(f"      하강 중 재상승: 총 {total_rc}회  "
                  f"({n_with_rc}/{n} trial에서 발생, trial당 평균 {total_rc/n:.2f}회)")

            collision_notes = [t["note"] for t in trials if t["result"] == "collision" and t["note"]]
            if collision_notes:
                print(f"      충돌 위치: {collision_notes}")

    print()
    print("-" * 78)
    print("해석: N_clear↓ -> 재상승·충돌↑ (장애물 위인데 통과로 오판),")
    print("      N_clear↑ -> 통과 소요시간↑ (다 지났는데도 계속 고도 유지).")
    print("      collision_elapsed_vs_nclear.png 를 먼저 볼 것.")
    print("-" * 78)


# ─────────────────────────────────────────────
# H4 핵심 그래프
# ─────────────────────────────────────────────

def compute_curves(rows: list[dict], logs_dir: Path):
    nclears = sorted_nclears(rows)
    methods = sorted({r["method"] for r in rows})
    collision_rate = {m: [] for m in methods}
    elapsed_mean = {m: [] for m in methods}
    elapsed_std = {m: [] for m in methods}
    reclimb_mean = {m: [] for m in methods}

    for n_clear in nclears:
        for method in methods:
            trials = [r for r in rows if r["n_clear"] == n_clear and r["method"] == method]
            n = len(trials)
            if n == 0:
                for d in (collision_rate, elapsed_mean, elapsed_std, reclimb_mean):
                    d[method].append(float("nan"))
                continue
            n_collision = sum(1 for t in trials if t["result"] == "collision")
            collision_rate[method].append(100 * n_collision / n)
            elapsed = [float(t["elapsed_sec"]) for t in trials
                       if t["result"] == "success" and t["elapsed_sec"]]
            elapsed_mean[method].append(statistics.mean(elapsed) if elapsed else float("nan"))
            elapsed_std[method].append(statistics.pstdev(elapsed) if len(elapsed) > 1 else 0.0)
            reclimbs = [count_reclimbs(pulse_log_path_for(logs_dir, t)) for t in trials]
            reclimb_mean[method].append(sum(reclimbs) / n)

    return nclears, collision_rate, elapsed_mean, elapsed_std, reclimb_mean


def plot_vs_nclear(rows: list[dict], logs_dir: Path, out_dir: Path):
    out_dir.mkdir(parents=True, exist_ok=True)
    nclears, collision_rate, elapsed_mean, elapsed_std, reclimb_mean = compute_curves(rows, logs_dir)
    markers = {"vertical": "o", "apf": "s"}
    colors = {"vertical": "tab:blue", "apf": "tab:orange"}

    fig, axes = plt.subplots(1, 3, figsize=(15, 4.5))

    ax = axes[0]
    for method, rates in collision_rate.items():
        ax.plot(nclears, rates, marker=markers.get(method, "x"),
                color=colors.get(method, "gray"), label=method)
    ax.axvline(THEORY_N_CLEAR, color="red", ls="--", alpha=0.6, label=f"설계값 {THEORY_N_CLEAR}")
    ax.set_xlabel("N_clear (cycles)")
    ax.set_ylabel("collision rate (%)")
    ax.set_title("Collision rate vs N_clear")
    ax.set_ylim(-5, 105)
    ax.grid(alpha=0.3)
    ax.legend()

    ax = axes[1]
    for method in elapsed_mean:
        ax.errorbar(nclears, elapsed_mean[method], yerr=elapsed_std[method],
                    marker=markers.get(method, "x"), color=colors.get(method, "gray"),
                    capsize=3, label=method)
    ax.axvline(THEORY_N_CLEAR, color="red", ls="--", alpha=0.6, label=f"설계값 {THEORY_N_CLEAR}")
    ax.set_xlabel("N_clear (cycles)")
    ax.set_ylabel("elapsed time (s, success trials)")
    ax.set_title("Passage time vs N_clear (flight efficiency)")
    ax.grid(alpha=0.3)
    ax.legend()

    ax = axes[2]
    for method, vals in reclimb_mean.items():
        ax.plot(nclears, vals, marker=markers.get(method, "x"),
                color=colors.get(method, "gray"), label=method)
    ax.axvline(THEORY_N_CLEAR, color="red", ls="--", alpha=0.6, label=f"설계값 {THEORY_N_CLEAR}")
    ax.set_xlabel("N_clear (cycles)")
    ax.set_ylabel("re-climbs per trial")
    ax.set_title("Descent re-climb frequency vs N_clear")
    ax.grid(alpha=0.3)
    ax.legend()

    fig.tight_layout()
    fig.savefig(out_dir / "collision_elapsed_vs_nclear.png", dpi=150)
    plt.close(fig)
    print(f"저장됨: {out_dir / 'collision_elapsed_vs_nclear.png'}  <- H4 핵심 그래프")


# ─────────────────────────────────────────────
# 궤적 시각화 (N_clear별 side view)
# ─────────────────────────────────────────────

def plot_trajectories_per_nclear(rows: list[dict], logs_dir: Path, out_dir: Path):
    out_dir.mkdir(parents=True, exist_ok=True)
    colors = {"vertical": "tab:blue", "apf": "tab:orange"}
    for n_clear in sorted_nclears(rows):
        nc_rows = [r for r in rows if r["n_clear"] == n_clear]

        fig, ax_xz = plt.subplots(figsize=(12, 4))
        for ox, oy, r in OBSTACLES:
            ax_xz.add_patch(plt.Rectangle((ox - r, 0), 2 * r, OBSTACLE_HEIGHT,
                                          color="red", alpha=0.3, zorder=0))
        for method in sorted({r["method"] for r in nc_rows}):
            for i, row in enumerate(x for x in nc_rows if x["method"] == method):
                traj = load_trajectory(pulse_log_path_for(logs_dir, row))
                if not traj:
                    continue
                ax_xz.plot([p[0] for p in traj], [p[2] for p in traj],
                           color=colors.get(method, "gray"), alpha=0.25, lw=1,
                           label=method if i == 0 else None)
        ax_xz.set_title(f"Side-view (X-Z) — N_clear={n_clear}  "
                        f"(작을수록 요요, 클수록 고도 유지 길어짐)")
        ax_xz.set_xlabel("x (m)"); ax_xz.set_ylabel("z (m)"); ax_xz.legend()
        fig.tight_layout()
        fig.savefig(out_dir / f"trajectory_nclear_{n_clear:03d}.png", dpi=150)
        plt.close(fig)
        print(f"저장됨: {out_dir / f'trajectory_nclear_{n_clear:03d}.png'}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--csv", default="results/nclear.csv")
    parser.add_argument("--logs", default="results/logs/nclear")
    parser.add_argument("--out", default="results/plots_nclear")
    parser.add_argument("--skip-trajectories", action="store_true")
    args = parser.parse_args()

    rows = load_csv(PROJECT_DIR / args.csv)
    logs_dir = PROJECT_DIR / args.logs
    out_dir = PROJECT_DIR / args.out

    print_summary(rows, logs_dir)
    plot_vs_nclear(rows, logs_dir, out_dir)
    if not args.skip_trajectories:
        plot_trajectories_per_nclear(rows, logs_dir, out_dir)


if __name__ == "__main__":
    main()

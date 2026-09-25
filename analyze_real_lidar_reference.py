#!/usr/bin/env python3
"""
analyze_real_lidar_reference.py

목적: 실제 2D LiDAR가 실내에서 사람을 스캔했을 때의 노이즈/드롭아웃 특성을
DROW 데이터셋(SICK S300, 225 FOV, 450 points, 37cm 높이, 요양시설 실내 복도)에서
직접 계산하여, 이 프로젝트의 Gazebo 시뮬레이션 LiDAR 가정(range noise stddev=0.01m,
range_min=0.5m 클램핑, 드롭아웃 미모델링)과 "자릿수(order of magnitude)" 수준에서
비교한다. SIM_TO_REAL_GAP_CALIBRATION.md E항목("LiDAR")의 실측 근거 보강용.

주의: DROW는 지상로봇 무릎높이(37cm) 장착 센서라 드론 순항고도(2.0m)와는 다른
높이에서 사람 다리를 스캔한 데이터다. 따라서 여기서 뽑는 통계는 "센서 자체의
노이즈/드롭아웃 규모"에 대한 참고값이지, "장애물의 겉보기 형상"에 대한 근거로는
쓰지 않는다(형상 근거는 인체측정 표준을 별도로 사용).

데이터: external_data/DROWv2-data/test/*.csv (+.wp) — MIT 라이선스, 원출처
https://github.com/VisualComputingInstitute/DROW (Beyer et al., RA-L 2018).
"""
import glob
import json
import math
import os
import re

import numpy as np

DATA_DIR = "external_data/DROWv2-data/test"
OUT_DIR = "results/real_lidar_reference"
FOV_DEG = 225.0
N_BEAMS = 451  # 실측: 452필드(seq+451) -> 225/(451-1)=0.5deg/beam (README의 "450"은 근사 서술)
ANGLE_STEP_DEG = FOV_DEG / (N_BEAMS - 1)  # 0.5 deg/beam -> matches this project's LiDAR (180/360=0.5 deg)
DROPOUT_VALUE = 29.96  # DROW "no return" magic value
DROPOUT_TOL = 1e-3

# 이 프로젝트(iris.sdf)의 시뮬레이션 가정값 (비교 기준선)
SIM_RANGE_NOISE_STDDEV = 0.01   # iris.sdf <noise><stddev>
SIM_RANGE_MIN = 0.5
SIM_ANGLE_STEP_DEG = 0.5        # (max_angle-min_angle)/samples = 180/360


def angle_deg(beam_idx):
    """beam index -> phi(deg). idx=0(leftmost)=+112.5deg, idx=449(rightmost)=-112deg."""
    return 112.5 - beam_idx * ANGLE_STEP_DEG


def load_scans(csv_path):
    """Returns dict seq -> np.array(450,) of float ranges."""
    scans = {}
    with open(csv_path, "r") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            parts = line.split(",")
            seq = int(parts[0])
            vals = np.array(parts[1:], dtype=np.float64)
            if vals.shape[0] != N_BEAMS:
                continue
            scans[seq] = vals
    return scans


def load_person_annotations(wp_path):
    """Returns dict seq -> list of (r, phi_rad)."""
    anns = {}
    if not os.path.exists(wp_path):
        return anns
    with open(wp_path, "r") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            seq_str, json_part = line.split(",", 1)
            seq = int(seq_str)
            dets = json.loads(json_part)
            if dets:
                anns[seq] = [(d[0], d[1]) for d in dets]
    return anns


def local_quadratic_residual_rms(ranges, center_idx, half_win, max_spread):
    """center_idx 주변 (2*half_win+1)개 빔에 2차 다항식을 적합해 잔차 RMS를 반환.
    드롭아웃이 섞여 있거나 스프레드가 너무 크면 (평면/다리로 보기 어려우면) None."""
    lo = center_idx - half_win
    hi = center_idx + half_win + 1
    if lo < 0 or hi > N_BEAMS:
        return None
    window = ranges[lo:hi]
    if np.any(np.abs(window - DROPOUT_VALUE) < DROPOUT_TOL):
        return None
    if np.any(window < SIM_RANGE_MIN * 0.5):  # 센서 자기 몸체 근접 아티팩트 배제
        return None
    if (window.max() - window.min()) > max_spread:
        return None
    x = np.arange(window.shape[0], dtype=np.float64)
    coeffs = np.polyfit(x, window, deg=2)
    fit = np.polyval(coeffs, x)
    residual = window - fit
    return float(np.sqrt(np.mean(residual ** 2)))


def main():
    csv_files = sorted(glob.glob(os.path.join(DATA_DIR, "*.csv")))
    print(f"[info] {len(csv_files)}개 test 시퀀스 파일 처리 시작")

    total_beams = 0
    total_dropouts = 0
    total_beams_center_fov = 0  # +-45deg (이 프로젝트 LIDAR_FOV_DEG=45와 동일 창)
    total_dropouts_center_fov = 0

    wall_residuals = []
    person_residuals = []

    n_scans = 0
    n_annotated_frames_used = 0
    n_person_hits_found = 0

    half_win_wall = 5   # 11-beam window (~5.5deg)
    half_win_person = 3  # 7-beam window (~3.5deg) - 다리 지름(~0.1-0.2m) 감안, 좁게
    wall_max_spread = 0.4     # m, 이 범위 안이면 "평면(벽)"으로 간주
    person_max_spread = 0.35  # m, 다리 표면 곡률 감안

    center_lo = int((FOV_DEG / 2 - 45.0) / ANGLE_STEP_DEG)  # +45deg 쪽 인덱스
    center_hi = N_BEAMS - center_lo

    for csv_path in csv_files:
        wp_path = csv_path[: -len(".csv")] + ".wp"
        scans = load_scans(csv_path)
        anns = load_person_annotations(wp_path)
        n_scans += len(scans)

        for seq, ranges in scans.items():
            is_dropout = np.abs(ranges - DROPOUT_VALUE) < DROPOUT_TOL
            total_beams += ranges.shape[0]
            total_dropouts += int(is_dropout.sum())
            total_beams_center_fov += (center_hi - center_lo)
            total_dropouts_center_fov += int(is_dropout[center_lo:center_hi].sum())

            # --- wall/background noise: 스캔 하나당 겹치지 않는 창 몇 개만 샘플 ---
            for start in range(20, N_BEAMS - 20, half_win_wall * 2 + 1):
                r = local_quadratic_residual_rms(ranges, start, half_win_wall, wall_max_spread)
                if r is not None:
                    wall_residuals.append(r)

            # --- person-hit noise: annotation이 있는 프레임만 ---
            if seq in anns:
                n_annotated_frames_used += 1
                for (r_ann, phi_rad) in anns[seq]:
                    phi_deg = math.degrees(phi_rad)
                    idx_guess = int(round((112.5 - phi_deg) / ANGLE_STEP_DEG))
                    idx_guess = max(0, min(N_BEAMS - 1, idx_guess))
                    # +-8빔 근방에서 annotation 거리(r_ann)와 가장 가까운 유효 빔 탐색
                    search_lo = max(0, idx_guess - 8)
                    search_hi = min(N_BEAMS, idx_guess + 9)
                    cand = ranges[search_lo:search_hi]
                    valid_mask = np.abs(cand - DROPOUT_VALUE) >= DROPOUT_TOL
                    if not valid_mask.any():
                        continue
                    diffs = np.where(valid_mask, np.abs(cand - r_ann), np.inf)
                    best_local = int(np.argmin(diffs))
                    if diffs[best_local] > 0.5:  # annotation과 너무 동떨어지면 매칭 실패로 간주
                        continue
                    hit_idx = search_lo + best_local
                    n_person_hits_found += 1
                    r = local_quadratic_residual_rms(
                        ranges, hit_idx, half_win_person, person_max_spread
                    )
                    if r is not None:
                        person_residuals.append(r)

    dropout_rate = total_dropouts / total_beams
    dropout_rate_center_fov = total_dropouts_center_fov / total_beams_center_fov

    wall_arr = np.array(wall_residuals)
    person_arr = np.array(person_residuals)

    summary = {
        "source": "DROW v2 test split (SICK S300, 37cm height, elderly-care facility corridors)",
        "n_scans": n_scans,
        "n_annotated_frames_with_person": n_annotated_frames_used,
        "n_person_hits_matched": n_person_hits_found,
        "dropout_rate_all_beams": dropout_rate,
        "dropout_rate_center_90deg_fov": dropout_rate_center_fov,
        "wall_noise_rms": {
            "n_windows": int(wall_arr.shape[0]),
            "mean_m": float(wall_arr.mean()),
            "median_m": float(np.median(wall_arr)),
            "p25_m": float(np.percentile(wall_arr, 25)),
            "p75_m": float(np.percentile(wall_arr, 75)),
        },
        "person_noise_rms": {
            "n_windows": int(person_arr.shape[0]),
            "mean_m": float(person_arr.mean()) if person_arr.size else None,
            "median_m": float(np.median(person_arr)) if person_arr.size else None,
            "p25_m": float(np.percentile(person_arr, 25)) if person_arr.size else None,
            "p75_m": float(np.percentile(person_arr, 75)) if person_arr.size else None,
        },
        "this_project_sim_assumption": {
            "range_noise_stddev_m": SIM_RANGE_NOISE_STDDEV,
            "range_min_m": SIM_RANGE_MIN,
            "angle_step_deg": SIM_ANGLE_STEP_DEG,
            "dropout_modeled": False,
        },
    }

    os.makedirs(OUT_DIR, exist_ok=True)
    with open(os.path.join(OUT_DIR, "summary.json"), "w") as f:
        json.dump(summary, f, indent=2, ensure_ascii=False)

    np.save(os.path.join(OUT_DIR, "wall_residuals.npy"), wall_arr)
    np.save(os.path.join(OUT_DIR, "person_residuals.npy"), person_arr)

    print(json.dumps(summary, indent=2, ensure_ascii=False))
    print(f"\n[saved] {OUT_DIR}/summary.json, wall_residuals.npy, person_residuals.npy")

    chart_path = os.path.join(OUT_DIR, "wall_vs_person_noise.png")
    make_comparison_chart(wall_arr, person_arr, SIM_RANGE_NOISE_STDDEV, chart_path)
    print(f"[saved] {chart_path}")


def make_comparison_chart(wall_arr, person_arr, sim_stddev, out_path):
    """벽(배경 평면) vs 사람 히트의 국소 잔차 RMS 분포를 겹쳐서 비교.
    팔레트: dataviz 스킬 reference/palette.md 카테고리 슬롯1(blue)/슬롯2(orange)."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import matplotlib.font_manager as fm

    COL_SURFACE = "#fcfcfb"
    COL_INK = "#0b0b0b"
    COL_INK_SECONDARY = "#52514e"
    COL_MUTED = "#898781"
    COL_GRID = "#e1e0d9"
    COL_BASELINE = "#c3c2b7"
    COL_WALL = "#2a78d6"    # slot 1 (blue)
    COL_PERSON = "#eb6834"  # slot 2 (orange)

    plt.rcParams["font.family"] = "sans-serif"
    fig, ax = plt.subplots(figsize=(7.2, 4.4), dpi=150)
    fig.patch.set_facecolor(COL_SURFACE)
    ax.set_facecolor(COL_SURFACE)

    bins = np.linspace(0, 0.05, 51)
    ax.hist(wall_arr, bins=bins, density=True, color=COL_WALL, alpha=0.55,
            label=f"Wall / background (n={wall_arr.shape[0]:,})", edgecolor="none")
    ax.hist(person_arr, bins=bins, density=True, color=COL_PERSON, alpha=0.65,
            label=f"Person hit (n={person_arr.shape[0]:,})", edgecolor="none")

    ax.axvline(sim_stddev, color=COL_INK, linewidth=1.5, linestyle=(0, (4, 3)))
    ax.text(sim_stddev + 0.0008, ax.get_ylim()[1] * 0.92,
            f"Sim. assumption σ={sim_stddev:.2f}m",
            color=COL_INK, fontsize=9, va="top")

    ax.set_xlabel("Local quadratic-fit residual RMS (m)", color=COL_INK_SECONDARY, fontsize=10)
    ax.set_ylabel("Probability density", color=COL_INK_SECONDARY, fontsize=10)
    ax.set_title("Real 2D LiDAR noise scale: wall vs. person (DROW, SICK S300 @ 37cm)",
                 color=COL_INK, fontsize=11, loc="left", pad=12)

    ax.grid(axis="y", color=COL_GRID, linewidth=0.8, zorder=0)
    ax.set_axisbelow(True)
    for spine in ["top", "right", "left"]:
        ax.spines[spine].set_visible(False)
    ax.spines["bottom"].set_color(COL_BASELINE)
    ax.tick_params(colors=COL_MUTED, labelsize=9)

    legend = ax.legend(frameon=False, loc="upper right", fontsize=9, labelcolor=COL_INK_SECONDARY)

    fig.tight_layout()
    fig.savefig(out_path, facecolor=COL_SURFACE)
    plt.close(fig)


if __name__ == "__main__":
    main()

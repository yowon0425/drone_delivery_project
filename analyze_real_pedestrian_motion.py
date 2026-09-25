#!/usr/bin/env python3
"""
analyze_real_pedestrian_motion.py

목적: dynamic_obstacles.py의 장애물 이동 모델(구간마다 dt~U(0.5,2.5s), 속도
vy~U(-vmax,vmax)=U(-1,1) m/s로 좌우 튕김)이 실제 사람 보행 동역학과 자릿수가
맞는지, ETH/UCY 실측 보행자 궤적(BIWI obsmat 포맷, 2.5fps)으로 대조한다.
SIM_TO_REAL_GAP_CALIBRATION.md 보완용 (H6 실험에서 "장애물 이동 모델 자체가
검증 안 됐다"는 지적을 받아 착수).

주의: ETH/UCY는 실외 광장(기차역 앞, 호텔 앞, 대학 캠퍼스)을 걷는 사람들이라
"좁은 실내 복도 옆의 사람"과 맥락이 다르다. 여기서 뽑는 통계는 "사람이 물리적으로
낼 수 있는 속도/방향전환 주기의 자릿수" 참고값이지, 복도 특정 행동의 재현이 아니다.

데이터: external_data/eth_ucy_trajectories/*.txt (OpenTraj 미러, BIWI obsmat 포맷:
frame, ped_id, pos_x, pos_z(미사용), pos_y, v_x, v_z(미사용), v_y). ETH는 2.5fps(dt=0.4s).
"""
import json
import math
import os
from collections import defaultdict

import numpy as np

FILES = {
    "eth": ("external_data/eth_ucy_trajectories/eth_obsmat.txt", 0.4),
    "hotel": ("external_data/eth_ucy_trajectories/hotel_obsmat.txt", 0.4),
    "students03": ("external_data/eth_ucy_trajectories/students03_obsmat.txt", 0.4),
}

OUT_DIR = "results/real_pedestrian_motion"

# 이 프로젝트(dynamic_obstacles.py)의 현재 가정값
SIM_VMAX = 1.0          # --vmax 기본값 (m/s, Y축 편도 최대)
SIM_SEG_MIN = 0.5       # --seg-min (s)
SIM_SEG_MAX = 2.5       # --seg-max (s)


def load_tracks(path, dt):
    """반환: {ped_id: [(t, x, y, vx, vy), ...]} (프레임 순 정렬, t는 초)."""
    tracks = defaultdict(list)
    with open(path) as f:
        for line in f:
            parts = line.split()
            if len(parts) < 8:
                continue
            frame, pid, x, _z, y, vx, _vz, vy = (float(v) for v in parts[:8])
            tracks[int(pid)].append((frame, x, y, vx, vy))
    # frame 값 자체를 시간축으로 쓰되 dt를 곱해 초 단위로 변환
    out = {}
    for pid, rows in tracks.items():
        rows.sort(key=lambda r: r[0])
        out[pid] = [(fr * dt, x, y, vx, vy) for (fr, x, y, vx, vy) in rows]
    return out


def speed_stats(all_tracks):
    speeds = []
    for tracks in all_tracks.values():
        for pid, rows in tracks.items():
            for (_t, _x, _y, vx, vy) in rows:
                speeds.append(math.hypot(vx, vy))
    arr = np.array(speeds)
    return arr


def velocity_autocorrelation(all_tracks, dt_nominal, max_lag_s=6.0):
    """트랙별 정규화 속도벡터의 시간지연 자기상관 <v(t).v(t+tau)>/<v(t).v(t)> 를
    여러 트랙에 걸쳐 평균. lag 0.4s 그리드에 맞춰 집계 (frame-skip은 무시하고
    연속 샘플 간격을 그대로 lag로 씀 - 대부분 프레임이 연속이라 근사로 충분)."""
    max_lag_steps = int(round(max_lag_s / dt_nominal))
    num = np.zeros(max_lag_steps + 1)
    den = np.zeros(max_lag_steps + 1)
    for tracks in all_tracks.values():
        for pid, rows in tracks.items():
            vs = np.array([(vx, vy) for (_t, _x, _y, vx, vy) in rows])
            n = vs.shape[0]
            if n < 3:
                continue
            v0 = vs[0]
            for lag in range(0, min(max_lag_steps, n - 1) + 1):
                a = vs[: n - lag]
                b = vs[lag:]
                num[lag] += np.sum(a[:, 0] * b[:, 0] + a[:, 1] * b[:, 1])
                den[lag] += a.shape[0]
    mean_dot = num / np.maximum(den, 1)
    ac = mean_dot / mean_dot[0]
    return ac, max_lag_steps


def main():
    os.makedirs(OUT_DIR, exist_ok=True)
    all_tracks = {}
    for name, (path, dt) in FILES.items():
        all_tracks[name] = load_tracks(path, dt)
        n_ped = len(all_tracks[name])
        n_rows = sum(len(v) for v in all_tracks[name].values())
        print(f"[{name}] {n_ped}명, {n_rows} 샘플, dt={dt}s")

    speeds = speed_stats(all_tracks)
    print("\n=== 실측 순간 보행속도 |v| 분포 (전체, m/s) ===")
    print(f"n={speeds.shape[0]}  mean={speeds.mean():.3f}  median={np.median(speeds):.3f}  "
          f"p10={np.percentile(speeds,10):.3f}  p25={np.percentile(speeds,25):.3f}  "
          f"p75={np.percentile(speeds,75):.3f}  p90={np.percentile(speeds,90):.3f}  "
          f"p95={np.percentile(speeds,95):.3f}  max={speeds.max():.3f}")

    moving = speeds[speeds > 0.2]
    print(f"\n=== 실측 순간 보행속도 |v| 분포 (정지 제외, >0.2m/s, m/s) ===")
    print(f"n={moving.shape[0]}  mean={moving.mean():.3f}  median={np.median(moving):.3f}  "
          f"p25={np.percentile(moving,25):.3f}  p75={np.percentile(moving,75):.3f}")

    ac, max_lag_steps = velocity_autocorrelation(all_tracks, dt_nominal=0.4, max_lag_s=20.0)
    lags = np.arange(max_lag_steps + 1) * 0.4
    below_e = np.where(ac < (1.0 / math.e))[0]
    tau = lags[below_e[0]] if below_e.size else float("nan")
    print(f"\n=== 속도벡터 자기상관 (지속시간 tau, 1/e 기준) ===")
    print(f"tau ≈ {tau:.2f} s  (lag-0=1.0, 감쇠곡선 앞부분: " +
          ", ".join(f"{l:.1f}s={a:.2f}" for l, a in list(zip(lags, ac))[:8]) + ")")

    print(f"\n=== 이 프로젝트(dynamic_obstacles.py) 현재 가정값 대비 ===")
    print(f"SIM vmax={SIM_VMAX} m/s (Y축 편도 최대, 평균 |vy|~{SIM_VMAX/2:.2f} m/s로 환산됨)")
    print(f"SIM 구간지속시간 U({SIM_SEG_MIN},{SIM_SEG_MAX})s, 평균 {(SIM_SEG_MIN+SIM_SEG_MAX)/2:.2f}s")
    print(f"실측 median|v|={np.median(speeds):.2f} m/s, p75={np.percentile(speeds,75):.2f} m/s")
    print(f"실측 자기상관 지속시간 tau={tau:.2f}s")

    summary = {
        "source": "ETH(seq_eth,seq_hotel) + UCY(students03), BIWI obsmat format, OpenTraj mirror",
        "context_caveat": "실외 광장 보행 데이터 - 실내 좁은 복도 특정 행동과는 맥락이 다름. "
                           "자릿수(속도/지속시간 스케일) 참고용.",
        "n_speed_samples": int(speeds.shape[0]),
        "speed_mps": {
            "mean": float(speeds.mean()), "median": float(np.median(speeds)),
            "p10": float(np.percentile(speeds, 10)), "p25": float(np.percentile(speeds, 25)),
            "p75": float(np.percentile(speeds, 75)), "p90": float(np.percentile(speeds, 90)),
            "p95": float(np.percentile(speeds, 95)), "max": float(speeds.max()),
        },
        "velocity_autocorr_tau_s": float(tau),
        "velocity_autocorr_curve": [{"lag_s": float(l), "ac": float(a)} for l, a in zip(lags, ac)],
        "this_project_sim_assumption": {
            "vmax_mps": SIM_VMAX, "seg_min_s": SIM_SEG_MIN, "seg_max_s": SIM_SEG_MAX,
        },
    }
    with open(os.path.join(OUT_DIR, "summary.json"), "w") as f:
        json.dump(summary, f, indent=2, ensure_ascii=False)
    np.save(os.path.join(OUT_DIR, "speeds.npy"), speeds)
    print(f"\n[saved] {OUT_DIR}/summary.json, speeds.npy")


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""
analyze_results_h5.py
-----------------------
H5: P-제어기 비례이득(LINE_KP) 민감도 분석.

run_corridor_width_experiment.py --line-kps ... --line-kp-recovery 로 만든 CSV를 읽어서
  - line_kp(x 폭)별 회피 성공률 (장애물/천장 오버슈트로 인한 실패 포함)
  - line_kp별 라인 추종 오차: FORWARD 상태에서 GZ(실측) y가 그 폭의 순항선(LINE_TARGET_Y)에서
    얼마나 벗어났는지 RMS/최대값. DESCEND_BACK->FORWARD 복귀 직후(재동기화 직후) 구간이
    핵심 - 거기서 P-제어기가 실제로 복귀시키는 궤적을 만든다(--line-kp-recovery).
  - line_kp별 통과 소요시간

사용법:
    python3 analyze_results_h5.py --csv results/h5_line_kp.csv
"""
import argparse
import csv
import re
import statistics
from collections import defaultdict
from pathlib import Path

import run_corridor_width_experiment as h2

PROJECT_DIR = Path(__file__).resolve().parent.parent
OK = {"success", "avoidance_success"}

TRAJ_RE = re.compile(
    r"Drone:\s*\(\s*(-?\d+\.\d+),\s*(-?\d+\.\d+),\s*(-?\d+\.\d+)\)\s*\|\s*LiDAR:\s*([\d.]+|inf)m\s*\|\s*(\w+)")
GZ_RE = re.compile(r"GZ:\s*\(\s*(-?\d+\.\d+),\s*(-?\d+\.\d+),\s*(-?\d+\.\d+)\)")


def load(csv_path):
    with open(csv_path, newline="") as f:
        rows = list(csv.DictReader(f))
    for r in rows:
        r["corridor_width"] = float(r["corridor_width"])
        r["line_kp"] = float(r["line_kp"]) if r.get("line_kp") not in ("", None) else 0.05
    return rows


def forward_y_deviations(pulse_log_path: Path, line_target_y: float):
    """FORWARD 상태 샘플들의 GZ y - line_target_y 리스트."""
    if not pulse_log_path.exists():
        return []
    devs = []
    with open(pulse_log_path, errors="replace") as f:
        for line in f:
            m = TRAJ_RE.search(line)
            if not m or m.group(5) != "FORWARD":
                continue
            gz = GZ_RE.search(line)
            if not gz:
                continue
            y = float(gz.group(2))
            devs.append(y - line_target_y)
    return devs


def log_path_for(logs_dir: Path, row: dict) -> Path:
    kp_tag = f"_kp{row['line_kp']}" if row.get("line_kp") not in (None, "") else ""
    # CSV의 line_kp가 기본값(0.05, sweep 안 한 경우 "")일 수도 있어 두 후보 다 시도
    for tag in (kp_tag, ""):
        d = logs_dir / f"width_{row['corridor_width']:.1f}{tag}"
        p = d / f"trial{int(row['trial_id']):03d}_{row['method']}_pulse.log"
        if p.exists():
            return p
    return logs_dir / f"width_{row['corridor_width']:.1f}{kp_tag}" / f"trial{int(row['trial_id']):03d}_{row['method']}_pulse.log"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", default="results/h5_line_kp.csv")
    ap.add_argument("--logs", default=None)
    args = ap.parse_args()

    csv_path = PROJECT_DIR / args.csv
    logs_dir = Path(args.logs) if args.logs else csv_path.parent / "logs" / csv_path.stem
    rows = load(csv_path)

    widths = sorted({r["corridor_width"] for r in rows})
    kps = sorted({r["line_kp"] for r in rows})
    methods = sorted({r["method"] for r in rows})

    print("=" * 78)
    print(f"{csv_path.name} - 총 {len(rows)} trial | widths={widths} | line_kp={kps} | 방법={methods}")
    print("=" * 78)

    for w in widths:
        print(f"\n### 폭 {w}m ###")
        header = f"{'line_kp':>8} | {'성공률':>10} | {'y RMSE':>8} | {'y max|dev|':>10} | {'소요시간':>10}"
        print(header)
        print("-" * len(header))
        for kp in kps:
            tr = [r for r in rows if r["corridor_width"] == w and r["line_kp"] == kp
                  and r["result"] != "setup_failed"]
            if not tr:
                continue
            ok = sum(1 for r in tr if r["result"] in OK)
            rate = f"{ok}/{len(tr)} ({100*ok//len(tr)}%)"

            line_target_y = h2.compute_line_target_y(w / 2.0)
            all_devs = []
            for r in tr:
                p = log_path_for(logs_dir, r)
                all_devs += forward_y_deviations(p, line_target_y)
            if all_devs:
                rmse = (sum(d * d for d in all_devs) / len(all_devs)) ** 0.5
                maxdev = max(abs(d) for d in all_devs)
                rmse_s, max_s = f"{rmse:.3f}m", f"{maxdev:.3f}m"
            else:
                rmse_s, max_s = "-", "-"

            el = [float(r["elapsed_sec"]) for r in tr if r["result"] in OK and r["elapsed_sec"]]
            el_s = f"{statistics.mean(el):.1f}s" if el else "-"

            print(f"{kp:>8} | {rate:>10} | {rmse_s:>8} | {max_s:>10} | {el_s:>10}")
        print("-" * len(header))

    print("\n해석: line_kp가 작으면 회피 후 순항선 복귀가 느려 y RMSE/최대편차가 큼(느린 수렴).")
    print("      line_kp가 크면 복귀는 빠르지만 실제 위치제어가 빠른 setpoint 변화를 못 따라가")
    print("      오버슈트 -> 좁은 폭에서 벽 접근/충돌로 이어질 수 있음(회피 성공률로 확인).")
    print("      넓은 폭에서는 오버슈트해도 벽까지 여유가 있어 성공률 차이가 안 보일 수 있음")
    print("      (H2에서 확인된 패턴과 동일한 논리 - 그래서 이 실험을 여러 폭에서 같이 봄).")

    coll = defaultdict(int)
    for r in rows:
        if r["result"] == "collision":
            n = r["note"]
            k = "wall" if "wall" in n else "ceiling" if "ceiling" in n else "obstacle" if "pedestrian" in n else "other"
            coll[(r["line_kp"], k)] += 1
    if coll:
        print("\n### 충돌 원인 (line_kp별) ###")
        for kp in kps:
            kinds = {k: v for (lk, k), v in coll.items() if lk == kp}
            if kinds:
                print(f"  line_kp={kp}: " + ", ".join(f"{k} {v}" for k, v in kinds.items()))


if __name__ == "__main__":
    main()

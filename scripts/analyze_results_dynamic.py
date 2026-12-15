#!/usr/bin/env python3
"""
analyze_results_dynamic.py
---------------------------
run_dynamic_obstacle_experiment.py 결과 분석. CSV에 들어있는 sweep 종류를
자동 감지해서 알맞은 표를 낸다:
  - margins/n_clears/dropout_probs 없음 -> 방법 비교 (seed x vertical/apf 성공률)
  - safety_margin 있음     -> H3 (margin x seed 성공률 + 소요시간)
  - n_clear 있음           -> H4 (N_clear x seed 성공률 + 재상승 빈도)
  - dropout_prob 있음      -> H6 (LiDAR 드롭아웃확률 x seed 성공률 + 재상승 빈도,
                               SIM_TO_REAL_GAP_CALIBRATION.md E항목 실측 대조 후속실험)

회피 성공 = result in {success, avoidance_success}, 실패 = collision.

사용법:
    python3 analyze_results_dynamic.py --csv results/dynamic_obstacle.csv
    python3 analyze_results_dynamic.py --csv results/h3_dynamic.csv
    python3 analyze_results_dynamic.py --csv results/h4_dynamic.csv
"""
import argparse
import csv
import re
import statistics
from collections import defaultdict
from pathlib import Path

PROJECT_DIR = Path(__file__).resolve().parent.parent
OK = {"success", "avoidance_success"}
RECLIMB_RE = re.compile(r"다시 CLIMB")


def load(csv_path):
    with open(csv_path, newline="") as f:
        rows = list(csv.DictReader(f))
    for r in rows:
        r["obstacle_seed"] = int(r["obstacle_seed"])
        r["obstacle_vmax"] = float(r["obstacle_vmax"])
        r["safety_margin"] = float(r["safety_margin"]) if r.get("safety_margin") not in ("", None) else None
        r["n_clear"] = int(r["n_clear"]) if r.get("n_clear") not in ("", None) else None
        r["dropout_prob"] = float(r["dropout_prob"]) if r.get("dropout_prob") not in ("", None) else None
    return rows


def rate_table(rows, row_key, row_vals, col_key, col_vals, label):
    print(f"\n### {label} ###")
    hdr = f"{row_key:>10} | " + " | ".join(f"{str(c):>12}" for c in col_vals) + " |   행평균"
    print(hdr); print("-" * len(hdr))
    col_tot = {c: [0, 0] for c in col_vals}
    for rv in row_vals:
        cells, r_ok, r_n = [], 0, 0
        for c in col_vals:
            tr = [x for x in rows if x[row_key] == rv and x[col_key] == c]
            if not tr:
                cells.append(f"{'-':>12}"); continue
            ok = sum(1 for x in tr if x["result"] in OK)
            cells.append(f"{ok}/{len(tr)} ({100*ok//len(tr):>3}%)".rjust(12))
            r_ok += ok; r_n += len(tr)
            col_tot[c][0] += ok; col_tot[c][1] += len(tr)
        ravg = f"{100*r_ok/r_n:.0f}%" if r_n else "-"
        print(f"{str(rv):>10} | " + " | ".join(cells) + f" | {ravg:>7}")
    print("-" * len(hdr))
    tavg = f"{'열평균':>10} | " + " | ".join(
        (f"{100*col_tot[c][0]/col_tot[c][1]:.0f}%".rjust(12) if col_tot[c][1] else f"{'-':>12}")
        for c in col_vals) + " |"
    print(tavg)


def elapsed_by(rows, key, vals, label):
    print(f"\n{label} (회피 성공 trial 소요시간, 평균±표준편차):")
    for v in vals:
        el = [float(x["elapsed_sec"]) for x in rows
              if x[key] == v and x["result"] in OK and x["elapsed_sec"]]
        if el:
            print(f"  {key}={v}: {statistics.mean(el):.1f} ± {statistics.pstdev(el):.1f} s  (n={len(el)})")
        else:
            print(f"  {key}={v}: (회피 성공 0)")


def reclimb_by(rows, key, vals, logs_dir, label):
    print(f"\n{label} (하강 중 재상승 '다시 CLIMB' 빈도):")
    for v in vals:
        tr = [x for x in rows if x[key] == v]
        if not tr:
            continue
        total = 0
        for x in tr:
            # 로그 경로: logs_dir/seed{S}_v{V}[_...]/trial{ID}_{method}_pulse.log
            for p in logs_dir.glob(f"*/trial{int(x['trial_id']):03d}_{x['method']}_pulse.log"):
                with open(p, errors="replace") as fp:
                    total += sum(1 for ln in fp if RECLIMB_RE.search(ln))
                break
        print(f"  {key}={v}: 총 {total}회  (trial당 {total/len(tr):.2f})")


def _collision_cause(note):
    return ("wall" if "wall" in note else "ceiling" if "ceiling" in note
            else "obstacle" if "pedestrian" in note else "other")


def collision_kinds_by(rows, key, vals, label):
    """조건값(key)별로 성공률과 함께 '벽 충돌'과 '움직이는 장애물 충돌'을 분리해서 낸다.
    H6처럼 두 원인이 서로 무관할 수 있는 실험에서 뭉뚱그린 성공률만 보면
    dropout_prob 효과가 안 보일 수 있어서 추가."""
    print(f"\n### {label} - 원인별 분리 (벽 vs 움직이는 장애물) ###")
    hdr = f"{key:>14} | {'n':>4} | {'성공':>6} | {'벽충돌':>8} | {'장애물충돌':>10} | {'기타':>5}"
    print(hdr); print("-" * len(hdr))
    for v in vals:
        tr = [r for r in rows if r[key] == v]
        n = len(tr)
        if n == 0:
            continue
        ok = sum(1 for r in tr if r["result"] in OK)
        causes = defaultdict(int)
        for r in tr:
            if r["result"] == "collision":
                causes[_collision_cause(r["note"])] += 1
        print(f"{str(v):>14} | {n:>4} | {ok:>3}/{n:<2}({100*ok/n:>3.0f}%) | "
              f"{causes['wall']:>3}/{n:<2}({100*causes['wall']/n:>3.0f}%) | "
              f"{causes['obstacle']:>4}/{n:<2}({100*causes['obstacle']/n:>3.0f}%) | "
              f"{causes['ceiling']+causes['other']:>5}")


def collision_kinds(rows, methods):
    print("\n### 충돌 원인 ###")
    for m in methods:
        coll = [r for r in rows if r["method"] == m and r["result"] == "collision"]
        if not coll:
            print(f"  [{m}] 충돌 없음"); continue
        k = defaultdict(int)
        for r in coll:
            n = r["note"]
            k["벽" if "wall" in n else "천장" if "ceiling" in n
              else "움직이는 장애물" if "pedestrian" in n else (n or "미상")] += 1
        print(f"  [{m}] 충돌 {len(coll)}건: " + ", ".join(f"{a} {b}" for a, b in k.items()))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", default="results/dynamic_obstacle.csv")
    ap.add_argument("--logs", default=None)
    args = ap.parse_args()

    csv_path = PROJECT_DIR / args.csv
    rows = load(csv_path)
    logs_dir = Path(args.logs) if args.logs else (csv_path.parent / "logs" / csv_path.stem)

    seeds = sorted({r["obstacle_seed"] for r in rows})
    methods = sorted({r["method"] for r in rows})
    has_margin = any(r["safety_margin"] is not None for r in rows)
    has_nclear = any(r["n_clear"] is not None for r in rows)
    has_dropout = any(r["dropout_prob"] is not None for r in rows)

    print("=" * 74)
    print(f"{csv_path.name} - 총 {len(rows)} trial | seeds={seeds} | 방법={methods}")
    mode = ("H3 (안전여유 margin)" if has_margin else "H4 (N_clear)" if has_nclear
            else "H6 (LiDAR 드롭아웃확률)" if has_dropout else "방법 비교")
    print(f"모드: {mode}")
    print("=" * 74)

    if has_margin:
        rows = [r for r in rows if r["safety_margin"] is not None]
        margins = sorted({r["safety_margin"] for r in rows})
        rate_table(rows, "safety_margin", margins, "obstacle_seed", seeds,
                   "margin x seed 회피 성공률")
        elapsed_by(rows, "safety_margin", margins, "margin별 소요시간")
        collision_kinds_by(rows, "safety_margin", margins, "margin별")
        print("\n해석: margin 작음 -> 충돌↑ / margin 큼 -> 소요시간↑ 를 기대. 이론값 1.1 부근이 최적이면 OK.")
    elif has_nclear:
        rows = [r for r in rows if r["n_clear"] is not None]
        ncs = sorted({r["n_clear"] for r in rows})
        rate_table(rows, "n_clear", ncs, "obstacle_seed", seeds, "N_clear x seed 회피 성공률")
        elapsed_by(rows, "n_clear", ncs, "N_clear별 소요시간")
        reclimb_by(rows, "n_clear", ncs, logs_dir, "N_clear별")
        collision_kinds_by(rows, "n_clear", ncs, "N_clear별")
        print("\n해석: N_clear 작음 -> 재상승·충돌↑ / N_clear 큼 -> 소요시간↑ (U자). 설계값 40 부근이 최적이면 OK.")
    elif has_dropout:
        rows = [r for r in rows if r["dropout_prob"] is not None]
        dps = sorted({r["dropout_prob"] for r in rows})
        rate_table(rows, "dropout_prob", dps, "obstacle_seed", seeds,
                   "dropout_prob x seed 회피 성공률")
        elapsed_by(rows, "dropout_prob", dps, "dropout_prob별 소요시간")
        reclimb_by(rows, "dropout_prob", dps, logs_dir, "dropout_prob별")
        collision_kinds_by(rows, "dropout_prob", dps, "dropout_prob별")
        print("\n해석: DROW 실측 드롭아웃율은 전체FOV 2.5%/전방45도 4.9% (SIM_TO_REAL_GAP_CALIBRATION.md E항목).")
        print("      이 구간(0~0.049)에서 성공률이 dropout_prob=0 대비 유의하게 떨어지지 않으면,")
        print("      '실측 규모의 드롭아웃에는 알고리즘이 강건하다'는 근거로 논문에 쓸 수 있음.")
        print("      더 높은 조건(0.1, 0.2)까지 떨어뜨려봐서 어디서부터 깨지는지 임계점도 같이 확인.")
    else:
        vmaxes = sorted({float(r["obstacle_vmax"]) for r in rows})
        for vm in vmaxes:
            sub = [r for r in rows if float(r["obstacle_vmax"]) == vm]
            rate_table(sub, "obstacle_seed", seeds, "method", methods,
                       f"seed x 방법 회피 성공률 (vmax={vm})")
        elapsed_by(rows, "method", methods, "방법별 소요시간")

    collision_kinds(rows, methods)

    other = defaultdict(int)
    for r in rows:
        if r["result"] not in OK and r["result"] != "collision":
            other[r["result"]] += 1
    if other:
        print("\n기타 결과:", dict(other))


if __name__ == "__main__":
    main()

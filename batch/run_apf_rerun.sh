#!/bin/bash
# APF에 벽 척력 추가 + Y clamp를 드론 반경 반영하도록 수정한 뒤,
# APF가 관여하는 실험(동적 방법비교, H2 정적)만 재실행.
# v1(기존 apf, 벽척력 없음) 결과는 그대로 두고 v2로 따로 저장해 비교.
#   nohup bash run_apf_rerun.sh > results/apf_rerun.out 2>&1 &

set +e
cd "$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
STAMP=$(date +%Y%m%d_%H%M)
LOG="results/apf_rerun_${STAMP}.log"
say() { echo "[$(date +%H:%M:%S)] $*" | tee -a "$LOG"; }
cleanup() { pkill -9 -f "px4_sitl_default/bin/px4" 2>/dev/null; pkill -9 gzserver 2>/dev/null
            pkill -9 -f mavros_node 2>/dev/null; pkill -9 -f dynamic_obstacles.py 2>/dev/null; sleep 4; }

say "H4 후속(.h4_followup_done) 완료 대기..."
while [ ! -f results/.h4_followup_done ]; do
    pgrep -f "bash run_h4_followup.sh" >/dev/null 2>&1 || { say "run_h4_followup.sh 종료됨"; break; }
    sleep 60
done
cleanup

# ── 1. 동적 방법비교 재실행 (v2 apf: 벽 척력 포함) ──────────────
say ">>> [1/2] 동적 방법비교 v2 시작 (4 seed x 2 방법 x 8 = 64)"
timeout 180m python3 scripts/run_dynamic_obstacle_experiment.py \
    --seeds 2 6 7 8 --methods vertical apf --trials 8 \
    --quiet-pulse --out results/dynamic_obstacle_v2.csv >> "$LOG" 2>&1
say ">>> [1/2] 종료 (exit $?)"; cleanup

# ── 2. H2 정적 재실행 (v2) ────────────────────────────────────
say ">>> [2/2] H2 정적 v2 시작 (3 폭 x 2 방법 x 6 = 36)"
timeout 120m python3 scripts/run_corridor_width_experiment.py \
    --widths 4.0 3.5 3.0 --trials 6 \
    --quiet-pulse --out results/corridor_width_v2.csv >> "$LOG" 2>&1
say ">>> [2/2] 종료 (exit $?)"; cleanup

# ── 리포트 (v1 vs v2) ────────────────────────────────────────
REPORT="results/RESULTS_REPORT_v2_${STAMP}.md"
{
  echo "# 실험 결과 v2 ($(date '+%Y-%m-%d %H:%M')) - APF 벽척력 + Y clamp 수정판"
  echo
  echo "v1(RESULTS_REPORT_FINAL*)의 APF는 전방 장애물 척력만 있어서 좁은 복도에서 반대쪽 벽으로"
  echo "밀려 100% 벽 충돌했음. v2 APF는 벽 척력 추가(K_WALL=0.06) + Y clamp를 드론 반경까지 반영."
  echo "vertical/H3/H4는 APF와 무관하므로 v1 결과 그대로 유효 (RESULTS_REPORT_FINAL* 참조)."
  echo
  for pair in "동적 방법비교 v2|results/dynamic_obstacle_v2.csv" \
              "H2 정적 v2|results/corridor_width_v2.csv"; do
    name="${pair%%|*}"; f="${pair##*|}"
    echo "## ${name}  (\`${f}\`)"
    if [ -f "$f" ]; then
      echo '```'
      python3 - "$f" <<'PY'
import csv, sys, collections
rows = list(csv.DictReader(open(sys.argv[1])))
c = collections.Counter(r["result"] for r in rows)
print(f"총 {len(rows)} trial | " + "  ".join(f"{k}={v}" for k, v in c.most_common()))
PY
      echo '```'
      if [[ "$f" == *dynamic* ]]; then
        echo '```'; python3 scripts/analyze_results_dynamic.py --csv "$f" 2>&1; echo '```'
      else
        echo '```'; python3 scripts/analyze_results_h2.py --csv "$f" --skip-trajectories 2>&1 | grep -v "^저장됨"; echo '```'
      fi
    else
      echo "_(CSV 없음)_"
    fi
    echo
  done
} > "$REPORT" 2>&1
say "v2 리포트: $REPORT"
echo "apf rerun done $(date)" > results/.apf_rerun_done

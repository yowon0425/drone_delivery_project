#!/bin/bash
# 세션 중단으로 apf_rerun이 H2 v2 시작 전에 죽음. H2 v2(핵심: 폭 4.0에서 APF 통과 여부) 마저 돌리고
# 방법비교 v2 seed8 apf도 채운 뒤 종합 리포트.
#   setsid nohup bash run_h2v2_finish.sh > results/h2v2_finish.out 2>&1 &

set +e
cd "$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
STAMP=$(date +%Y%m%d_%H%M)
LOG="results/h2v2_finish_${STAMP}.log"
say() { echo "[$(date +%H:%M:%S)] $*" | tee -a "$LOG"; }
cleanup() { pkill -9 -f "px4_sitl_default/bin/px4" 2>/dev/null; pkill -9 gzserver 2>/dev/null
            pkill -9 -f mavros_node 2>/dev/null; pkill -9 -f dynamic_obstacles.py 2>/dev/null; sleep 4; }
cleanup

say ">>> [1/2] H2 정적 v2 (수정 APF): 폭 4.0 3.5 3.0 x 2방법 x 6 = 36"
timeout 120m python3 scripts/run_corridor_width_experiment.py \
    --widths 4.0 3.5 3.0 --trials 6 \
    --quiet-pulse --out results/corridor_width_v2.csv >> "$LOG" 2>&1
say ">>> [1/2] 종료 (exit $?)"; cleanup

# 방법비교 v2 seed 8 apf가 5개만 됨 -> 3개 더 (append). 다른 조합은 이미 8개라 놔둠.
say ">>> [2/2] 방법비교 v2 seed8 보충 (apf 3 trial)"
timeout 30m python3 scripts/run_dynamic_obstacle_experiment.py \
    --seeds 8 --methods apf --trials 3 \
    --quiet-pulse --out results/dynamic_obstacle_v2.csv >> "$LOG" 2>&1
say ">>> [2/2] 종료 (exit $?)"; cleanup

say "리포트 생성..."
REPORT="results/RESULTS_REPORT_v2_${STAMP}.md"
{
  echo "# 실험 결과 v2 ($(date '+%Y-%m-%d %H:%M')) - APF 벽척력 + Y clamp 수정"
  echo
  echo "v1 APF는 전방 장애물 척력만 있어 좁은 복도에서 반대쪽 벽으로 밀려 벽 충돌.￼"
  echo "v2 APF: 양쪽 벽 척력 추가(K_WALL=0.06) + Y clamp를 드론 반경까지 반영."
  echo "vertical / H3 / H4 는 APF 무관 -> RESULTS_REPORT_FINAL_20260904_0510.md 결과 그대로 유효."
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
    else echo "_(CSV 없음)_"; fi
    echo
  done
} > "$REPORT" 2>&1
say "v2 리포트: $REPORT"
echo "h2v2 finish done $(date)" > results/.h2v2_finish_done

#!/bin/bash
# 야간 일괄 실행 + 자동 리포트 생성.
# px4/mavros 로그는 버림 -> trial당 ~30KB (pulse+obstacles 로그만).
# 한 실험이 멈춰도 다음으로 넘어가도록 timeout으로 하드캡.
#
# 실행:  nohup bash run_overnight.sh > results/overnight.out 2>&1 &
# 진행:  tail -f results/overnight_*.log
# 완료 신호:  results/.overnight_done 파일 생성됨

set +e
cd "$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

STAMP=$(date +%Y%m%d_%H%M)
LOG="results/overnight_${STAMP}.log"
rm -f results/.overnight_done
say() { echo "[$(date +%H:%M:%S)] $*" | tee -a "$LOG"; }
cleanup_sim() {
    pkill -9 -f "px4_sitl_default/bin/px4" 2>/dev/null
    pkill -9 gzserver 2>/dev/null; pkill -9 -f mavros_node 2>/dev/null
    pkill -9 -f dynamic_obstacles.py 2>/dev/null
    sleep 3
}

say "=============================================="
say "OVERNIGHT BATCH START  (disk: $(df -h . | awk 'NR==2{print $4}') free)"
say "=============================================="

# ── 1. 동적 장애물: 방법 비교 (vertical vs apf), 폭 3.0 ────────────
#    4 seed x 2 방법 x 8 = 64 (~1.8h). 정적 H2와 달리 방법 차이가 남.
say ">>> [1/4] 동적 장애물 방법비교 시작"
timeout 3h python3 scripts/run_dynamic_obstacle_experiment.py \
    --seeds 2 6 7 8 --methods vertical apf --trials 8 \
    --quiet-pulse --out results/dynamic_obstacle.csv >> "$LOG" 2>&1
say ">>> [1/4] 종료 (exit $?)"; cleanup_sim

# ── 2. H3: 안전여유(margin) 민감도 — 동적 조건, vertical 단독 ──────
#    3 seed x 5 margin x 4 = 60 (~1.7h).  같은 seed를 모든 margin에 동일 적용(공정비교).
say ">>> [2/4] H3 안전여유(동적) 시작"
timeout 3h python3 scripts/run_dynamic_obstacle_experiment.py \
    --methods vertical --seeds 2 6 7 \
    --margins 0.7 0.9 1.1 1.3 1.5 --trials 4 \
    --quiet-pulse --out results/h3_dynamic.csv >> "$LOG" 2>&1
say ">>> [2/4] 종료 (exit $?)"; cleanup_sim

# ── 3. H4: 통과 판정 주기(N_clear) 민감도 — 동적 조건, vertical 단독 ─
#    3 seed x 6 값 x 4 = 72 (~2h)
say ">>> [3/4] H4 N_clear(동적) 시작"
timeout 210m python3 scripts/run_dynamic_obstacle_experiment.py \
    --methods vertical --seeds 2 6 7 \
    --n-clears 10 20 30 40 50 60 --trials 4 \
    --quiet-pulse --out results/h4_dynamic.csv >> "$LOG" 2>&1
say ">>> [3/4] 종료 (exit $?)"; cleanup_sim

# ── 4. H2 정적 baseline (문서화용): 폭 x 방법 ─────────────────────
#    폭 2.0/2.5는 드론 0.48m + 위치오차로 물리적 불가 -> 3.0 이상만.
#    3 폭 x 2 방법 x 6 = 36 (~1h)
say ">>> [4/4] H2 정적 baseline 시작"
timeout 2h python3 scripts/run_corridor_width_experiment.py \
    --widths 4.0 3.5 3.0 --trials 6 \
    --quiet-pulse --out results/corridor_width.csv >> "$LOG" 2>&1
say ">>> [4/4] 종료 (exit $?)"; cleanup_sim

# ── 리포트 ─────────────────────────────────────────────────────
say "=============================================="
say "BATCH DONE  (disk: $(df -h . | awk 'NR==2{print $4}') free) - 리포트 생성 중"
REPORT="results/RESULTS_REPORT_${STAMP}.md"
{
  echo "# 실험 결과 리포트 ($(date '+%Y-%m-%d %H:%M'))"
  echo
  echo "야간 일괄 실행. PX4 SITL + Gazebo. 프레임오프셋/실측충돌/라이다 클램핑 수정 반영."
  echo "회피 성공 = result ∈ {success, avoidance_success} (장애물 구간 무충돌 통과), 실패 = collision."
  echo

  for pair in "동적장애물 방법비교|results/dynamic_obstacle.csv" \
              "H3 안전여유(동적)|results/h3_dynamic.csv" \
              "H4 N_clear(동적)|results/h4_dynamic.csv" \
              "H2 복도폭(정적)|results/corridor_width.csv"; do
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
      elif [[ "$f" == *corridor_width* ]]; then
        echo '```'; python3 scripts/analyze_results_h2.py --csv "$f" --skip-trajectories 2>&1 | grep -v "^저장됨"; echo '```'
      fi
    else
      echo "_(CSV 없음 - 실험 실패)_"
    fi
    echo
  done
  echo "---"
  echo "그래프: \`results/plots*/\` | pulse 로그: \`results/logs/*/\`"
} > "$REPORT" 2>&1

say "리포트: $REPORT"
say "=============================================="
echo "done $(date)" > results/.overnight_done

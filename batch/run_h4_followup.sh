#!/bin/bash
# H4가 야간 배치에서 timeout 문법 버그(3h30m)로 스킵됨. 배치 끝나면 H4만 따로 돌리고
# 전체 리포트 다시 생성.
#   nohup bash run_h4_followup.sh > results/h4_followup.out 2>&1 &

set +e
cd "$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
STAMP=$(date +%Y%m%d_%H%M)
LOG="results/h4_followup_${STAMP}.log"
say() { echo "[$(date +%H:%M:%S)] $*" | tee -a "$LOG"; }

say "H4 후속: 야간 배치(.overnight_done) 완료 대기..."
while [ ! -f results/.overnight_done ]; do
    if ! pgrep -f "bash run_overnight.sh" >/dev/null 2>&1; then
        say "run_overnight.sh 종료됨 (.overnight_done 유무: $([ -f results/.overnight_done ] && echo 있음 || echo 없음))"
        break
    fi
    sleep 60
done
pkill -9 -f "px4_sitl_default/bin/px4" 2>/dev/null; pkill -9 gzserver 2>/dev/null
pkill -9 -f mavros_node 2>/dev/null; pkill -9 -f dynamic_obstacles.py 2>/dev/null
sleep 5

say ">>> H4 N_clear(동적) 시작  (3 seed x 6 값 x 4 = 72 trial, ~1.5h)"
timeout 200m python3 scripts/run_dynamic_obstacle_experiment.py \
    --methods vertical --seeds 2 6 7 \
    --n-clears 10 20 30 40 50 60 --trials 4 \
    --quiet-pulse --out results/h4_dynamic.csv >> "$LOG" 2>&1
say ">>> H4 종료 (exit $?)"
pkill -9 -f "px4_sitl_default/bin/px4" 2>/dev/null; pkill -9 gzserver 2>/dev/null
pkill -9 -f mavros_node 2>/dev/null; pkill -9 -f dynamic_obstacles.py 2>/dev/null
sleep 3

# ── 전체 리포트 재생성 (H4 포함) ──────────────────────────────
say "전체 리포트 재생성..."
REPORT="results/RESULTS_REPORT_FINAL_${STAMP}.md"
{
  echo "# 실험 결과 최종 리포트 ($(date '+%Y-%m-%d %H:%M'))"
  echo
  echo "PX4 SITL + Gazebo. 프레임오프셋/실측충돌/라이다 클램핑/스폰위치 수정 반영."
  echo "**회피 성공 = result ∈ {success, avoidance_success}** (장애물 구간 무충돌 통과), 실패 = collision."
  echo "avoidance_success = 장애물 3개 무충돌 통과했으나 바구니 착륙 단계에서 종료(카메라 인식 불안정)."
  echo
  for pair in "동적 장애물 - 방법 비교 (vertical vs apf)|results/dynamic_obstacle.csv" \
              "H3 - 안전여유 margin 민감도 (동적)|results/h3_dynamic.csv" \
              "H4 - 통과판정주기 N_clear 민감도 (동적)|results/h4_dynamic.csv" \
              "H2 - 복도 폭 (정적 baseline)|results/corridor_width.csv"; do
    name="${pair%%|*}"; f="${pair##*|}"
    echo "## ${name}"
    echo "\`${f}\`"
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
      echo "_(CSV 없음)_"
    fi
    echo
  done
  echo "---"
  echo "그래프: \`results/plots*/\` | pulse 로그: \`results/logs/*/\`"
} > "$REPORT" 2>&1
say "최종 리포트: $REPORT"
echo "h4 followup done $(date)" > results/.h4_followup_done

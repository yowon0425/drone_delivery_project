#!/bin/bash
# H6: 실측 LiDAR 드롭아웃율(DROW 데이터셋 실측, SIM_TO_REAL_GAP_CALIBRATION.md E항목) 주입 후
# FSM(vertical) 파라미터가 여전히 견고한지 재검증. H3/H4와 동일하게 "정적에서는 100% 포화라
# 민감도가 안 보인다"는 교훈에 따라 동적 장애물(폭 3.0) 조건에서 돌린다.
#
# dropout_probs: 0.0(기존 기본값=대조군), 0.025(DROW 전체FOV 실측), 0.049(DROW 전방45도 실측,
# 이 프로젝트가 실제 쓰는 창), 0.1/0.2(더 나쁜 조건까지 브래킷 - 어디서 깨지는지 확인).
# seeds/trials는 H3/H4와 동일 관례(4 seed x 3 trial = 조건당 12).
#
#   nohup bash run_h6_dropout_experiment.sh > results/h6_dropout_run.out 2>&1 &

set +e
cd "$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
STAMP=$(date +%Y%m%d_%H%M)
LOG="results/h6_dropout_${STAMP}.log"
say() { echo "[$(date +%H:%M:%S)] $*" | tee -a "$LOG"; }

pkill -9 -f "px4_sitl_default/bin/px4" 2>/dev/null; pkill -9 gzserver 2>/dev/null
pkill -9 -f mavros_node 2>/dev/null; pkill -9 -f dynamic_obstacles.py 2>/dev/null
sleep 3

say ">>> H6 LiDAR 드롭아웃 민감도 시작 (동적, 폭3.0, 4 seed x 5 dropout_prob x 3 trial = 60 trial, ~2h 예상)"
timeout 150m python3 scripts/run_dynamic_obstacle_experiment.py \
    --methods vertical --seeds 2 6 7 8 \
    --dropout-probs 0.0 0.025 0.049 0.1 0.2 --trials 3 \
    --width 3.0 --quiet-pulse --out results/h6_dropout.csv >> "$LOG" 2>&1
say ">>> H6 종료 (exit $?)"
pkill -9 -f "px4_sitl_default/bin/px4" 2>/dev/null; pkill -9 gzserver 2>/dev/null
pkill -9 -f mavros_node 2>/dev/null; pkill -9 -f dynamic_obstacles.py 2>/dev/null
sleep 3

say "분석 실행..."
REPORT="results/H6_REPORT_${STAMP}.md"
{
  echo "# H6 - LiDAR 드롭아웃 민감도 실험 결과 ($(date '+%Y-%m-%d %H:%M'))"
  echo
  echo "실측 근거: DROW 데이터셋 분석(SIM_TO_REAL_GAP_CALIBRATION.md E항목, results/real_lidar_reference/)."
  echo "전방 45도 FOV 기준 실측 드롭아웃율 4.9%를 이 프로젝트는 기존에 0%(미모델링)로 가정하고 있었음."
  echo "이 실험은 그 드롭아웃을 pulse_experiment.py --lidar-dropout-prob로 주입해 vertical FSM이"
  echo "실측 규모(및 그 이상)에서도 견고한지 확인."
  echo
  echo '```'
  python3 - "results/h6_dropout.csv" <<'PY'
import csv, sys, collections
rows = list(csv.DictReader(open(sys.argv[1])))
c = collections.Counter(r["result"] for r in rows)
print(f"총 {len(rows)} trial | " + "  ".join(f"{k}={v}" for k, v in c.most_common()))
PY
  echo '```'
  echo '```'
  python3 scripts/analyze_results_dynamic.py --csv results/h6_dropout.csv 2>&1
  echo '```'
} > "$REPORT" 2>&1
say "리포트: $REPORT"
echo "h6 done $(date)" > results/.h6_done

#!/bin/bash
# H6 확증실험 + 장애물 이동모델 현실성 비교 (2026-09-20 2차)
#
# 1차 H6(seed4개 x dropout5개 x 3trial=60)은 방향성(장애물충돌 8%->25%)은 보였지만
# 시드편차가 더 커서 통계적으로 결론 불가였음. 그래서:
#   (A) 시드를 8개로 늘리고, 실제 논문에 쓸 구간(0/2.5%/4.9%)에 표본을 집중해서
#       조건당 12 -> 64 trial로 재검증 (검정력 계산상 8%->25% 차이를 잡으려면
#       조건당 ~74trial 필요 - 64는 근접치).
#   (B) results/real_pedestrian_motion/ 실측(ETH/UCY, 속도자기상관 tau~8s)과 대조해보니
#       장애물 방향전환 주기(현재 0.5~2.5s, 평균1.5s)가 실제 사람(tau~8s)보다
#       훨씬 twitchy함. seg_min/seg_max를 4.0/12.0(평균8s, 실측 tau 그대로)으로 바꾼
#       "현실적 이동" 조건을 dropout=0 기준선과 비교해서 이동모델 자체가
#       결과를 얼마나 흔드는지 확인.
#
#   nohup bash run_h6_confirmatory_experiment.sh > results/h6_confirm_run.out 2>&1 &

set +e
cd "$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
STAMP=$(date +%Y%m%d_%H%M)
LOG="results/h6_confirm_${STAMP}.log"
say() { echo "[$(date +%H:%M:%S)] $*" | tee -a "$LOG"; }

pkill -9 -f "px4_sitl_default/bin/px4" 2>/dev/null; pkill -9 gzserver 2>/dev/null
pkill -9 -f mavros_node 2>/dev/null; pkill -9 -f dynamic_obstacles.py 2>/dev/null
sleep 3

say ">>> (A) H6 확증실험 시작 - 8seed x dropout{0,0.025,0.049} x 8trial = 192trial (~4h 예상)"
timeout 280m python3 scripts/run_dynamic_obstacle_experiment.py \
    --methods vertical --seeds 2 3 4 5 6 7 8 9 \
    --dropout-probs 0.0 0.025 0.049 --trials 8 \
    --width 3.0 --quiet-pulse --out results/h6_dropout_confirmatory.csv >> "$LOG" 2>&1
say ">>> (A) 종료 (exit $?)"
pkill -9 -f "px4_sitl_default/bin/px4" 2>/dev/null; pkill -9 gzserver 2>/dev/null
pkill -9 -f mavros_node 2>/dev/null; pkill -9 -f dynamic_obstacles.py 2>/dev/null
sleep 3

say ">>> (B) 장애물 이동모델 현실성 비교 시작 - 같은 8seed, dropout=0, "
say "    seg_min/max=4.0/12.0(ETH/UCY 실측 tau~8s 근거) x 8trial = 64trial (~1.3h 예상)"
timeout 100m python3 scripts/run_dynamic_obstacle_experiment.py \
    --methods vertical --seeds 2 3 4 5 6 7 8 9 \
    --obstacle-seg-min 4.0 --obstacle-seg-max 12.0 --trials 8 \
    --width 3.0 --quiet-pulse --out results/h6_realistic_motion.csv >> "$LOG" 2>&1
say ">>> (B) 종료 (exit $?)"
pkill -9 -f "px4_sitl_default/bin/px4" 2>/dev/null; pkill -9 gzserver 2>/dev/null
pkill -9 -f mavros_node 2>/dev/null; pkill -9 -f dynamic_obstacles.py 2>/dev/null
sleep 3

say "분석 실행..."
REPORT="results/H6_CONFIRMATORY_REPORT_${STAMP}.md"
{
  echo "# H6 확증실험 + 장애물 이동모델 현실성 비교 ($(date '+%Y-%m-%d %H:%M'))"
  echo
  echo "## (A) LiDAR 드롭아웃 확증 (8seed x {0,0.025,0.049} x 8trial = 192)"
  echo '```'
  python3 - "results/h6_dropout_confirmatory.csv" <<'PY'
import csv, sys, collections
rows = list(csv.DictReader(open(sys.argv[1])))
c = collections.Counter(r["result"] for r in rows)
print(f"총 {len(rows)} trial | " + "  ".join(f"{k}={v}" for k, v in c.most_common()))
PY
  echo '```'
  echo '```'
  python3 scripts/analyze_results_dynamic.py --csv results/h6_dropout_confirmatory.csv 2>&1
  echo '```'
  echo
  echo "## (B) 장애물 이동모델: twitchy(기존, seg0.5-2.5) vs 실측기반(seg4-12, dropout=0 기준선)"
  echo
  echo "twitchy(기존) 기준선은 (A) 결과의 dropout_prob=0.0 행을 그대로 참고."
  echo '```'
  python3 - "results/h6_realistic_motion.csv" <<'PY'
import csv, sys, collections
rows = list(csv.DictReader(open(sys.argv[1])))
c = collections.Counter(r["result"] for r in rows)
print(f"[실측기반 이동모델] 총 {len(rows)} trial | " + "  ".join(f"{k}={v}" for k, v in c.most_common()))
PY
  echo '```'
  echo '```'
  python3 scripts/analyze_results_dynamic.py --csv results/h6_realistic_motion.csv 2>&1
  echo '```'
} > "$REPORT" 2>&1
say "리포트: $REPORT"
echo "h6 confirmatory done $(date)" > results/.h6_confirmatory_done

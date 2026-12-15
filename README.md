# 실내 자율주행 드론 장애물 회피 — PX4 SITL 시뮬레이션 연구

> 숙명여자대학교 공과대학 ICT융합공학부 IT공학전공
> 오유진(2216362), 채요원(2216441) | 지도교수: 이종우 교수님

GPS 신호가 들어오지 않는 실내 복도 환경에서, 2D LiDAR 기반 **수직 회피(제안 기법)** 가
널리 쓰이는 **수평 인공 퍼텐셜장(APF, baseline)** 대비 얼마나 안전하고 효율적인지를
PX4 SITL + Gazebo Classic 시뮬레이션으로 반복 검증한 연구 코드입니다. 두 방법의 비교,
핵심 파라미터(안전여유·통과판정주기·LiDAR 신호 누락 등)의 민감도 분석, 그리고 일부
파라미터를 공개 데이터셋과 대조한 sim-to-real 캘리브레이션까지 포함합니다.

**이 레포의 범위**: 시뮬레이션·분석 소프트웨어만 다룹니다. 실하드웨어(Pixhawk/Raspberry Pi)
이식이나 모바일 앱 연동은 별도 프로토타입으로 존재하며 이 레포에는 포함하지 않았습니다.

---

## 실험 환경

| 항목 | 값 |
|---|---|
| 플랫폼 | ROS2(Humble) + MAVROS + PX4 SITL + Gazebo Classic |
| 복도 | 길이 45m × 폭 4.0m(기본값, 3.0~4.0m로 변화시키며 검증) × 높이 5.0m |
| 장애물 | 원기둥 3개(반지름 0.3m, 높이 3.0m), 정적 또는 Y축 방향 무작위 이동(동적) |
| 센서 | 전방 2D LiDAR(0.5~12.0m, 전방 180° FOV, 0.5°/빔, 10Hz) + 하단 카메라 |
| 인지 | LiDAR 최소거리로 장애물 감지, 카메라는 HSV 색상 필터로 유도선·배송 바구니 인식(딥러닝 미사용) |
| 위치 제어 | 오도메트리/영상 실시간 피드백이 아닌 **오픈루프 참조 궤적** 방식(사전 설정된 목표값에 수렴) |
| 비교 방법 | `vertical`(제안, 장애물 위로 상승 통과) vs `apf`(baseline, 장애물을 옆으로 피해가는 반발력 기반) |

FSM: `FORWARD → CLIMB → PASSING_OVER → DESCEND_BACK`(회피) → `BASKET_SEARCH → BASKET_DESCEND → LAND`(배송)

## 수행한 실험

| 실험 | 내용 | 비고 |
|---|---|---|
| 방법 비교(정적/동적) | vertical vs APF 회피 성공률·소요시간 | 동적·좁은 복도일수록 vertical 우위가 커짐 |
| 복도 폭 민감도 | 폭 3.0~4.0m 구간에서 두 방법 성능 변화 | |
| 안전여유(margin) 민감도 | 장애물 감지 임계거리 설계값 검증 | |
| 통과판정주기(N_clear) 민감도 | 회피 종료 판단 주기 설계값 검증 | |
| LiDAR 신호 누락(드롭아웃) 민감도 | 실측 LiDAR 데이터셋(DROW) 기반 신호 누락률을 주입해 재검증 | 조건당 64회, 유의한 성능저하 없음 확인 |
| sim-to-real 파라미터 대조 | LiDAR 노이즈/드롭아웃, 장애물 이동 패턴을 공개 데이터셋과 자릿수 비교 | 코드 미반영, 분석만(아래 참고자료) |

정확한 재현 명령어, 각 실험의 독립변인·시드·반복횟수는 **[EXPERIMENT_GUIDE.md](EXPERIMENT_GUIDE.md)**에
정리되어 있습니다(사전 준비 단계 포함).

## 레포 구조

```
scripts/   비행 제어·FSM(pulse_experiment.py), 배치 실행기(run_*.py), 결과 분석기(analyze_*.py), 궤적 시각화
sim/       Gazebo 월드(main.world)와 드론 모델(iris.sdf) — PX4-Autopilot 쪽에 복사해 넣어야 함
batch/     여러 조건을 한 번에 돌리는 쉘 스크립트 모음
requirements.txt
```
`results/`(실험 산출물)와 `external_data/`(공개 데이터셋)는 재현 가능/용량 문제로 버전관리에서 제외했습니다.
`EXPERIMENT_GUIDE.md`의 명령어를 그대로 실행하면 다시 생성됩니다.

## 빠른 시작

```bash
# 사전 준비(최초 1회) — EXPERIMENT_GUIDE.md 참고
pip install -r requirements.txt

# 예: 정적 복도 폭 민감도 실험
python3 scripts/run_corridor_width_experiment.py --widths 4.0 3.5 3.0 --trials 6 \
    --quiet-pulse --out results/corridor_width.csv
python3 scripts/analyze_results_h2.py --csv results/corridor_width.csv --skip-trajectories
```

## 알려진 한계

- 위치 제어·상태 전환(회피 고도 도달, 목적지 도착 판정 포함)이 전부 오픈루프 기준이며, 비행 중
  실측 위치 피드백을 사용하지 않습니다(회피 고도에는 설계상 0.8m의 여유를 두어 영향을 완충).
- 드론 충돌 판정 반지름(0.24m)은 기체 몸통 기준이며 프로펠러를 포함하지 않습니다.
- 동적 장애물의 방향전환 주기는 실측 보행자 데이터보다 약 5배 빈번합니다(실측 수준으로 완화해도
  결과의 시드 간 편차는 줄지 않음을 확인).
- LiDAR 노이즈/신호 누락, 장애물 이동 속도 등은 공개 데이터셋과 자릿수 수준으로만 대조했습니다.

## 참고 데이터셋

- Beyer, L., Hermans, A., Linder, T., Arras, K.O., Leibe, B. (2018). *Deep Person Detection in 2D Range Data.* IEEE RA-L. — LiDAR 노이즈/신호 누락 대조(DROW)
- Pellegrini, S., Ess, A., Schindler, K., van Gool, L. (2009). *You'll Never Walk Alone.* ICCV. — 보행자 이동 패턴 대조(ETH)
- Lerner, A., Chrysanthou, Y., Lischinski, D. (2007). *Crowds by Example.* Computer Graphics Forum. — 보행자 이동 패턴 대조(UCY)

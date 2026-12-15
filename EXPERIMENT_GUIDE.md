# 실행 명령어 + h2_v3.zip 대비 변경사항 종합

## 사전 준비 (최초 1회, 이게 없으면 아무 명령도 안 됨)

이 레포는 PX4 SITL + Gazebo Classic 위에서 돌아간다. 레포 코드만으로는 안 되고,
**PX4-Autopilot 소스트리 쪽에 아래 세 가지를 직접 넣어줘야 한다.**

1. **PX4-Autopilot을 홈 디렉토리 바로 밑에 clone** — `~/PX4-Autopilot` (경로가 고정값으로
   코드에 박혀 있음: `scripts/run_method_comparison.py`의 `PX4_DIR = Path.home() / "PX4-Autopilot"`).
   Gazebo Classic 빌드(`make px4_sitl gazebo`)까지 한 번 통과시켜 둘 것.
2. **드론 모델·월드 파일을 PX4 쪽 검색 경로에 복사**(PX4의 `make px4_sitl gazebo`가
   이름으로 찾기 때문에, 이 레포 안에 있는 것만으로는 안 보인다):
   ```
   cp sim/iris.sdf   ~/PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/iris/iris.sdf
   cp sim/main.world ~/PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/worlds/main.world
   ```
   (PX4가 원래 갖고 있던 같은 이름의 파일을 덮어쓰는 것임 — 백업해두고 싶으면 미리 복사해둘 것.)
3. **`sitl_run.sh`에 스폰 위치 환경변수 패치** — 매 시행마다 시작 위치로 9m를 다시 날아가지
   않도록, 드론을 처음부터 원하는 좌표에 스폰시키는 패치가 들어가 있어야 한다.
   `~/PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_run.sh`에서 `gz model --spawn-file=...`
   줄을 찾아 `-x`/`-y`/`-z` 값을 아래처럼 환경변수 폴백 형태로 바꾼다(값을 안 주면 PX4 기본
   스폰 위치 그대로 동작하므로 안전한 변경임):
   ```
   # 원래(대략): ... -x 1.01 -y 0.98 -z 0.83 ...
   # 패치 후:
   ... -x ${PX4_SPAWN_X:-1.01} -y ${PX4_SPAWN_Y:-0.98} -z ${PX4_SPAWN_Z:-0.83} ...
   ```
   이 패치 없이 돌려도 실험 자체는 되지만, 매 시행 시작부에 드론이 START_POSE까지 날아가는
   시간이 추가로 붙는다(재현 결과는 같고, 시행당 소요시간만 더 걸림).

그 외 소프트웨어 버전: ROS2 Humble, MAVROS(`ros-humble-mavros`), Python 3.10, `requirements.txt`.

---

## 0. 실험 인벤토리 (출력파일 / 실행스크립트 / 명령어 / 세팅 기준, 2026-09-23 정리)

논문 4장에 "우리가 실제로 한 가치있는 실험"이 다 들어가 있는지 확인하려고 `results/`를
전수조사해서 정렬한 표. **RESULTS_REPORT_MASTER.md(H1~H5)가 만들어진 뒤(9/20 이후)** 이 세션에서
H6과 sim-to-real 실측 대조 작업이 추가로 나왔는데 아직 마스터 리포트에 안 들어가 있음.

### ⚠ 가장 먼저 볼 것 — 4.2(방법비교·정적)의 근거 데이터가 없음

`results/pre_fix_archive/method_comparison.csv`(apf 30, vertical 30)가 메모리에 남아있는
"H1 정적 방법비교"의 원본인데, **프레임오프셋(~1m 오차)·유령장애물 충돌판정·LiDAR range_min
클램핑 버그를 고치기 전 데이터**라 논문 수치로 못 씀(이미 이 문서 2절에서
"논문 수치로 쓰면 안 됨"이라고 못박은 것과 같은 부류 — 이 파일도 거기 포함됨, 지금까지는
개별적으로 이름이 안 불려서 누락되기 쉬웠음).

수정된 현재 코드로 낸 정적 비교 데이터는 **H2의 폭=4.0m 서브셋(`corridor_width_v2.csv`)뿐이고
방법당 6trial**이다(vertical 6/6=100%, apf 3/4=75%, setup_failed 2건 제외). "정적 환경에서의
방법비교"를 4.2에서 독립된 결과로 내세우기엔 표본이 작다.

**권장 조치 (택1)**:
- (A) `scripts/run_method_comparison.py --trials 30 --quiet-pulse --out results/method_comparison_v2.csv`
  로 현재 코드 기준 재실행 (아래 1절 "H1" 명령 그대로, ~30분 내외 예상). 이러면 4.2가 독립된
  절로 설 수 있음.
- (B) 재실행 안 하면, 4.2를 따로 두지 말고 4.3(H2)의 폭=4.0m 지점을 "정적 기준선"으로 같이
  서술 — 표본 작다는 한계를 명시.
- 결정 전까지는 pre_fix_archive의 수치를 절대 인용하지 말 것.

### 표 1 — 지금 유효한(현재 코드로 낸) 실험 전체

| 실험 | 출력 CSV/데이터 | 실행 스크립트 | 실행 명령어(재현용) | 핵심 세팅 | 4장 매핑 |
|---|---|---|---|---|---|
| H1 방법비교(정적) | `results/pre_fix_archive/method_comparison.csv` ⚠무효 | `scripts/run_method_comparison.py` | `python3 scripts/run_method_comparison.py --trials 30 --quiet-pulse --out results/method_comparison_v2.csv` (재실행 필요) | trials=30, widths=4.0(기본) | 4.2 — **재실행 전까진 근거 없음** |
| 방법비교(동적, v2) | `results/dynamic_obstacle_v2.csv` (64) | `scripts/run_dynamic_obstacle_experiment.py` | `python3 scripts/run_dynamic_obstacle_experiment.py --seeds 2 6 7 8 --methods vertical apf --trials 8 --quiet-pulse --out results/dynamic_obstacle_v2.csv` | seeds={2,6,7,8}, width=3.0, vmax=1.0 | 4.4 헤드라인 |
| APF 척력/게인 검증 | `results/apf_damped_test.csv` (8) | `scripts/run_dynamic_obstacle_experiment.py` | `python3 scripts/run_dynamic_obstacle_experiment.py --methods apf --seeds 2 6 --apf-max-step 0.08 --trials 4 --quiet-pulse --out results/apf_damped_test.csv` | seeds={2,6}, apf-max-step=0.08(0.8m/s 상한) | 4.4 안 "APF 척력 검증 문단"(이미 RESULTS_REPORT_MASTER.md §1.1에 서술 완료) |
| H2 복도폭(정적) | `results/corridor_width_v2.csv` (36) | `scripts/run_corridor_width_experiment.py` | `python3 scripts/run_corridor_width_experiment.py --widths 4.0 3.5 3.0 --trials 6 --quiet-pulse --out results/corridor_width_v2.csv` | widths={4.0,3.5,3.0}, methods={vertical,apf}, trials=6 | 4.3 |
| H3 안전여유 margin(동적) | `results/h3_dynamic.csv` (60) | `scripts/run_dynamic_obstacle_experiment.py` | `python3 scripts/run_dynamic_obstacle_experiment.py --methods vertical --seeds 2 6 7 --margins 0.7 0.9 1.1 1.3 1.5 --trials 4 --quiet-pulse --out results/h3_dynamic.csv` | seeds={2,6,7}, margins={0.7..1.5}, width=3.0 | 4.5 |
| H4 통과판정주기 N_clear(동적) | `results/h4_dynamic.csv` (72) | `scripts/run_dynamic_obstacle_experiment.py` | `python3 scripts/run_dynamic_obstacle_experiment.py --methods vertical --seeds 2 6 7 --n-clears 10 20 30 40 50 60 --trials 4 --quiet-pulse --out results/h4_dynamic.csv` | seeds={2,6,7}, n_clears={10..60}, width=3.0 | 4.5 |
| H5 P제어 LINE_KP(정적) | `results/h5_line_kp.csv` (144) | `scripts/run_corridor_width_experiment.py` | `python3 scripts/run_corridor_width_experiment.py --widths 3.0 3.5 4.0 --methods vertical --line-kps 0.03 0.05 0.07 0.1 --line-kp-recovery --trials 12 --quiet-pulse --out results/h5_line_kp.csv` (실제론 4개 로그파일로 나눠 topup — h5_run*.log 참고) | widths={3.0,3.5,4.0}, KP={0.03,0.05,0.07,0.1}, `--line-kp-recovery` 필수(기본 꺼짐) | 4.6(번호 정정 필요, 기존안 "4.5"와 중복) |
| **H6 드롭아웃 1차(파일럿)** | `results/h6_dropout.csv` (60) | `batch/run_h6_dropout_experiment.sh` → `scripts/run_dynamic_obstacle_experiment.py` | `python3 scripts/run_dynamic_obstacle_experiment.py --methods vertical --seeds 2 6 7 8 --dropout-probs 0.0 0.025 0.049 0.1 0.2 --trials 3 --width 3.0 --quiet-pulse --out results/h6_dropout.csv` | 조건당 n=12 — **표본부족으로 결론 못 냄, 확증실험으로 대체됨** | 인용 안 함(과정 기록용) |
| **H6 드롭아웃 확증(최종)** | `results/h6_dropout_confirmatory.csv` (192) | `batch/run_h6_confirmatory_experiment.sh` (A) → `scripts/run_dynamic_obstacle_experiment.py` | `python3 scripts/run_dynamic_obstacle_experiment.py --methods vertical --seeds 2 3 4 5 6 7 8 9 --dropout-probs 0.0 0.025 0.049 --trials 8 --width 3.0 --quiet-pulse --out results/h6_dropout_confirmatory.csv` | seeds 8개, dropout={0,0.025,0.049}(DROW 실측 대응), 조건당 n=64 | **4.5에 추가 권장** — "실측 규모 드롭아웃에 통계적으로 유의한 저하 없음" 확정 결과 |
| **H6-보조: 장애물 이동모델 현실성** | `results/h6_realistic_motion.csv` (64) | `batch/run_h6_confirmatory_experiment.sh` (B) → `scripts/run_dynamic_obstacle_experiment.py` | `python3 scripts/run_dynamic_obstacle_experiment.py --methods vertical --seeds 2 3 4 5 6 7 8 9 --obstacle-seg-min 4.0 --obstacle-seg-max 12.0 --trials 8 --width 3.0 --quiet-pulse --out results/h6_realistic_motion.csv` | seg_min/max=4.0/12.0(ETH/UCY 실측 tau≈8s 근거), dropout=0 고정, twitchy 기준선은 h6_dropout_confirmatory.csv의 dropout=0 행 | 4장엔 안 어울림(알고리즘 성능이 아니라 테스트베드 타당성 얘기) → **5장(한계/논의) 권장** |
| **sim-to-real: LiDAR 노이즈/드롭아웃 실측** | `results/real_lidar_reference/summary.json`, `wall_vs_person_noise.png` | `scripts/analyze_real_lidar_reference.py` | `python3 scripts/analyze_real_lidar_reference.py` (인자 없음, `external_data/DROWv2-data/test/` 고정 참조) | DROW v2 test 스플릿 전체(48,131 스캔) | 4장 아님 → 5장 또는 3장(실험설계) 파라미터 근거 |
| **sim-to-real: 장애물 이동 실측(ETH/UCY)** | `results/real_pedestrian_motion/summary.json` (그래프 없음) | `scripts/analyze_real_pedestrian_motion.py` | `python3 scripts/analyze_real_pedestrian_motion.py` (인자 없음, `external_data/eth_ucy_trajectories/*.txt` 고정 참조) | ETH(seq_eth,seq_hotel)+UCY(students03), 총 37,298 속도샘플 | 4장 아님 → 5장 또는 3장 |

### 표 2 — 과거/무효 데이터 (인용 금지, 참고만)

| 파일 | 왜 무효 |
|---|---|
| `results/pre_fix_archive/method_comparison.csv`, `corridor_width.csv` | 버그 수정 전 (위 경고 참고) |
| `results/h2_v3_archive/*` | 사용자가 준 zip 원본, 같은 버그들 있음 |
| `results/dynamic_obstacle.csv`, `results/corridor_width.csv`(v2 아닌 것) | APF 벽척력 수정 **전** — `apf_collision_cause.png`의 "수정 전후 비교"용으로만 남겨둠 |
| `results/h6_dropout.csv` | H6 1차 파일럿, n=12/조건이라 노이즈로 판명 — 확증실험(n=64)이 대체 |
| `results/report_history/` | 이번 세션 이전 중간 리포트들 |

### 그래프 현황

- H1~H5: `results/plots_final/`에 `summary_4panel.png`, `h2_v2.png`, `apf_collision_cause.png`,
  `traj3d_*/` 다 있음 (RESULTS_REPORT_MASTER.md §9 참고).
- **H6은 그래프 없음** — 지금은 콘솔 표(`H6_CONFIRMATORY_REPORT_*.md`)뿐. 4.5에 넣을 거면
  H3/H4처럼 성공률 꺾은선 하나 추가하는 걸 권장(플러그인 하듯 `scripts/plot_final_results.py` 패턴
  재사용 가능할 듯 - 확인 필요).
- `real_lidar_reference/wall_vs_person_noise.png`는 있는데 `real_pedestrian_motion/`은 그래프 없음.

## 1. 실행 명령어 (지금 코드 기준)

모든 명령은 프로젝트 루트에서 실행한다(레포를 clone한 디렉토리 기준).
공통: `--quiet-pulse`(카메라 로그 끔, 권장), `--collision-source auto`(기본값, Gazebo 실측 우선)

### H1 — 방법 비교 (정적, main.world 4m 고정)
```
python3 scripts/run_method_comparison.py --trials 30 --quiet-pulse --out results/method_comparison.csv
python3 scripts/analyze_results.py --csv results/method_comparison.csv
```

### H2 — 복도 폭 민감도 (정적)
```
python3 scripts/run_corridor_width_experiment.py --widths 4.0 3.5 3.0 --trials 6 \
    --quiet-pulse --out results/corridor_width.csv
python3 scripts/analyze_results_h2.py --csv results/corridor_width.csv --skip-trajectories
```
- `--widths 2.0 2.5`는 넣지 마 — 드론 폭(0.48m)+위치오차 기준 물리적으로 통과 불가 확인됨(전부 벽 충돌).

### 동적 장애물 — 방법 비교 / H3 / H4 (통합 스크립트 하나)
```
# 방법 비교 (동적, 폭 3.0)
python3 scripts/run_dynamic_obstacle_experiment.py --seeds 2 6 7 8 --methods vertical apf \
    --trials 8 --quiet-pulse --out results/dynamic_obstacle.csv

# H3: 안전여유 margin sweep (동적, vertical 단독)
python3 scripts/run_dynamic_obstacle_experiment.py --methods vertical --seeds 2 6 7 \
    --margins 0.7 0.9 1.1 1.3 1.5 --trials 4 \
    --quiet-pulse --out results/h3_dynamic.csv

# H4: N_clear sweep (동적, vertical 단독)
python3 scripts/run_dynamic_obstacle_experiment.py --methods vertical --seeds 2 6 7 \
    --n-clears 10 20 30 40 50 60 --trials 4 \
    --quiet-pulse --out results/h4_dynamic.csv

# 분석 (세 경우 다 같은 스크립트, CSV에 뭐가 들었는지 보고 자동으로 모드 판단)
python3 scripts/analyze_results_dynamic.py --csv results/dynamic_obstacle.csv
python3 scripts/analyze_results_dynamic.py --csv results/h3_dynamic.csv
python3 scripts/analyze_results_dynamic.py --csv results/h4_dynamic.csv
```
- `--margins`와 `--n-clears`를 둘 다 안 주면 순수 방법비교. 하나라도 주면 그게 sweep 축이 됨(H3 or H4).
- `--trials`는 "seed x margin(or n_clear) x method 조합당" 반복 수.
- 시드는 원하는 만큼 늘려도 됨 (`--seeds 2 6 7 8 9 10 11 12`). 표본 늘리려면 `--trials`나 시드 수를 늘리기.

### 3D 궤적 그림 (이번에 새로 만든 것)
```
# H2류(정적 장애물, 폭별로 따로): --group-by corridor_width
python3 scripts/plot_trajectories_3d.py --csv results/corridor_width_v2.csv --group-by corridor_width

# H3/H4/동적방법비교(동적 장애물, 장애물이 Y로 움직이므로 --dynamic + --y-limit)
python3 scripts/plot_trajectories_3d.py --csv results/dynamic_obstacle_v2.csv --dynamic --y-limit 1.0 --half-width 1.5
python3 scripts/plot_trajectories_3d.py --csv results/h3_dynamic.csv --dynamic --y-limit 1.0 --half-width 1.5 --group-by safety_margin
python3 scripts/plot_trajectories_3d.py --csv results/h4_dynamic.csv --dynamic --y-limit 1.0 --half-width 1.5 --group-by n_clear
```
결과는 `results/plots_final/traj3d_<csv이름>/`에 저장됨. vertical/apf(또는 방법이 하나면 그 하나)를 나란히 그림.

### 야간 일괄 실행 (밤새 다 돌리고 싶을 때)
```
nohup bash batch/run_overnight.sh > results/overnight.out 2>&1 &
tail -f results/overnight_*.log          # 진행 확인
```
H2(정적)→H3(동적)→H4(동적) 순으로 돌고 끝나면 `results/RESULTS_REPORT_*.md` 자동 생성.
(주의: 이 스크립트의 1단계는 "동적 방법비교"이지 H1이 아님. H1은 별도로 `scripts/run_method_comparison.py`.)

### 진단/검증 도구
```
python3 scripts/test_collision_detection.py       # 충돌판정 로직 오프라인 유닛테스트 (SITL 불필요)
python3 scripts/diag_lidar_startup.py             # SITL만 띄운 상태에서 라이다 원시값 진단
```

---

## 2. h2_v3.zip 대비 뭐가 어떻게 바뀌었나

`h2_v3.zip`은 `scripts/pulse_experiment.py` / `scripts/run_method_comparison.py` / `scripts/run_corridor_width_experiment.py` 세 개 + 그걸로 돈 정적 H2 데이터(폭 2.0/2.5/3.0, 180 trial, 전부 avoidance_success)를 담고 있었음. 병합 과정과 그 이후 세션에서 생긴 변화를 합치면 이렇게 정리돼.

### (A) zip에서 가져와서 병합한 것
zip이 더 나은 아이디어 5개를 갖고 있었고, 지금 코드에 다 들어감:
1. `self.y` 초기값을 `-1.1` 하드코딩 대신 `args.line_target_y`로
2. `BASKET_APPROACH_X` 11.5 → 13.0 (장애물3을 완전히 지난 뒤 바구니 탐색)
3. `"회피 통과"` 마커 — 장애물 구간 무충돌 통과를 바구니 인식과 분리해서 판정
4. 바구니 소실 시 `self.z = NORMAL_Z` 고도 복구
5. BASKET_SEARCH 중 y를 바구니 쪽으로 서보

### (B) zip에 없던, 이번 세션에 새로 발견·수정한 버그들 (핵심)

**B1. 충돌 판정이 물리엔진과 무관했음**
- zip의 `check_collision()`은 스크립트가 자체 적분하는 open-loop 좌표(self.x/y/z) 기준. 실제 드론 위치·Gazebo 충돌과 무관.
- vertical은 z=4.3(장애물 위)로 올라가서 매번 조기 반환 False, 순항 중엔 y가 고정값이라 여유거리가 **항상 정확히 같은 상수**(0.56m 등) — "충돌 0건"이 알고리즘이 안전해서가 아니라 측정 도구가 구조적으로 못 잡는 것이었음.
- **수정**: `/model_states`(Gazebo 실측)로 드론·장애물 실제 pose를 읽어 판정하는 `check_collision_gazebo()` 추가. 벽·천장 충돌도 판정(zip은 벽/천장에 `<collision>` 자체가 없어서 유령이었음 → main.world에 추가).

**B2. 좌표 프레임 오프셋 (이게 제일 컸음)**
- mavros `setpoint_position/local`은 PX4 로컬 프레임(원점=드론 스폰 위치, main.world 기준 약 (1.0, 1.0))인데, zip의 스크립트는 `self.x/y`를 world 좌표(장애물 x=2,7,12와 같은 프레임)로 취급함. "x=-8로 가라"가 실제로는 world (-7, ...)에 드론을 놓는 식으로 **항상 ~1m씩 어긋나 있었음**.
- **수정**: `run_method_comparison.TrialController.capture_frame_offset()`이 ARM 전에 스폰 위치를 측정해서 mavros setpoint를 보정, `scripts/pulse_experiment.py`엔 `--origin-offset-x/y`로 전달. 검증 결과 오차 1.2m → 0.1~0.3m.

**B3. 드론이 시작 위치에 도달하기 전에 회피 알고리즘이 시작됨 ("설계 결함 2")**
- zip은 리포지션 완료를 확인 안 하고 바로 pulse_experiment.py를 띄움. 실제로는 드론이 스폰 위치(장애물1 바로 옆, ~1.4m)에 몇 초간 머물러 있는 채로 FSM이 시작됨.
- 라이다 `range_min=1.5m` 클램핑(장애물이 그보다 가까우면 Gazebo가 1.5로 잘라 보고)까지 겹쳐서, 시작하자마자 vertical/apf **둘 다 유령 장애물에 회피 반응**하는 게 매 trial 재현됐음.
- **수정**: `wait_reached_start()`로 실제 도달 확인 후 FSM 시작. 나중에는 드론을 아예 START_POSE에 바로 스폰하도록 PX4 `sitl_run.sh` 패치(속도도 개선, trial당 ~40초 단축).
- 라이다: `range_min` 1.5→0.5(0.3은 드론 프롭 자기감지 걸림), 전방 시야 ±60°→±45°+벽반사 필터(빔 끝점이 복도 벽 안쪽인지 실측좌표로 확인).

**B4. APF가 사실상 반쪽짜리 구현이었음**
- 전방 장애물 척력만 있고 **벽 척력이 없어서**, 장애물을 피하려는 힘이 그대로 반대쪽 벽으로 드론을 밀어붙임. 게다가 Y 이동제한(clamp)이 드론 반경(0.24m)을 안 빼고 계산돼 있어서 clamp 끝까지 가면 몸통이 벽을 파고듦.
- 이 둘 때문에 처음 방법비교 결과가 apf 0%로 나왔는데, 원인이 "APF가 원래 나쁜 알고리즘"이 아니라 "구현이 안 끝난 baseline"이었던 것.
- **수정**: `compute_apf_y_command()`에 양쪽 벽 척력 추가(K_WALL=0.06), `compute_y_clamp()`가 드론 반경+여유를 반영하도록 재계산. 수정 후 APF 충돌 원인이 벽(24건)→장애물(26건)로 역전 — 이제 진짜 회피를 시도하다 실패하는 것으로 바뀜(공정한 비교).

**B5. 바구니 무한 전진**
- zip의 BASKET_SEARCH/BASKET_DESCEND는 바구니를 놓치면 계속 전진만 함 → 바구니를 지나쳐도 못 알아채고 복도 끝까지 감(timeout 다발, corridor_width.csv의 timeout 28건이 이걸로 추정).
- **수정**: 한 번이라도 본 뒤 놓치면 전진을 멈추고 제자리에서 재획득 시도(실패 시 제자리 착륙), 한 번도 못 봤으면 `--basket-search-giveup-x` 넘으면 착륙. 결과를 `avoidance_success`(장애물은 통과, 바구니만 실패)로 구분.

**B6. 상승 목표 고도가 천장에 너무 가까움**
- `AVOID_TARGET_Z=4.3`, 천장 5.0m. 상승 관성 오버슈트로 실제 고도가 4.5~4.7m까지 튀어 천장 충돌 발생(H2 3.0m에서 vertical 실패 3건 중 2건).
- 부분 수정: 3.8로 낮춤(`--avoid-target-z`). **완전 해결은 아직 안 함** — `CLIMB_SPEED`(1.5 m/s)를 낮추는 재작업이 남아있음.

### (C) zip에 아예 없던 새 기능
- **동적 장애물**: `scripts/dynamic_obstacles.py`(시드 고정 재현 가능한 무작위 Y 이동, `/set_entity_state`로 kinematic 배치) + `scripts/run_dynamic_obstacle_experiment.py`(방법비교/H3/H4 통합 러너)
- **H3/H4 파라미터 민감도**: margin↔d_safe 환산, N_clear sweep, 동적 조건에서 실행
- **결과 분류 세분화**: `success`/`avoidance_success`/`collision`/`timeout`/`setup_failed`/`basket_not_found`
- **로그 용량 관리**: px4/mavros 로그가 trial당 165~885MB까지 커지던 것 발견 → 기본 버림(`KEEP_PX4_LOG=1`/`KEEP_MAVROS_LOG=1`로 필요시 유지)
- **3D 궤적 재구성**: `scripts/plot_trajectories_3d.py` — GZ(실측) 좌표 사용, 정적/동적 장애물 표시, 방법별 나란히 비교

### (D) zip 데이터는 어떻게 됐나
`h2_v3.zip`의 원본 코드·로그·CSV는 `results/h2_v3_archive/`에 그대로 보존. **단, 그 데이터 자체는 위 B1~B3 버그가 다 있는 상태로 만들어진 거라 논문 수치로 쓰면 안 됨** (로그를 보면 매 trial 시작하자마자 유령 장애물에 반응하는 패턴이 찍혀 있음). 지금 코드로 다시 돌린 게 `results/corridor_width_v2.csv` 등.

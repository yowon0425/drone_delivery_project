#!/usr/bin/env python3
"""
run_nclear_experiment.py
-------------------------
H4: 통과 판정 주기(N_clear) 민감도.

독립변인: N_clear (기본 sweep: 10 / 20 / 30 / 40 / 50 / 60 주기)
  - PASSING_OVER 상태에서 front_dist > d_safe가 N_clear 연속으로 유지되면
    "장애물 통과"로 판정하고 DESCEND_BACK으로 전환.
  - DESCEND_BACK 중 장애물이 다시 잡히면(<descend-redetect-dist) CLIMB로 재상승.
  - 설계값: 현재 코드 CLEAR_THRESHOLD = 40 (= 4.0s). 논문 원안의 유도
    (장애물 종방향 폭 1.0~1.5m -> 3.0s -> 30주기)는 본 시뮬레이션 장애물
    (지름 0.6m)과 전제가 달라, 논문 서술을 40 기준(장애물 통과 최소시간 +
    관성/좌표오차/동적 재접근 안전계수)으로 재작성하기로 함. H4는 그 40이
    타당한 구간에 있는지를 sweep으로 보인다.
종속변인: 충돌률(하강 중 재상승 빈도 포함), 통과 소요시간
통제변인: 나머지 FSM 파라미터(d_safe 등), 복도 폭(main.world 4m 그대로),
          장애물 위치/크기(x=2,7,12, r=0.3)

N_clear만 바꿔서 pulse_experiment.py에 --clear-threshold로 넘긴다. world
파일도, 시작 좌표도, 그 외 파라미터도 건드리지 않는다. 제안 기법(vertical)의
파라미터 민감도 분석이므로 기본 방법은 vertical 하나다.

run_method_comparison.py의 PX4/mavros/모니터링 로직을 그대로 재사용한다.
(run_corridor_width_experiment.py / run_safety_margin_experiment.py와 같은 구조)

사용법:
    python3 run_nclear_experiment.py --trials 30
    python3 run_nclear_experiment.py --n-clears 10 20 30 40 50 --trials 30
"""

import argparse
import csv
from dataclasses import dataclass
from pathlib import Path

import run_method_comparison as rmc

PROJECT_DIR = Path(__file__).resolve().parent

CONTROL_PERIOD_SEC = 0.1  # pulse_experiment.py control_loop 타이머 주기 (논문 환산 기준)


@dataclass
class NClearTrialConfig:
    trial_id: int
    method: str
    n_clear: int
    clear_time_sec: float


def build_configs(n_clears, n_per_method, methods=("vertical",)) -> list[NClearTrialConfig]:
    configs = []
    tid = 0
    for n_clear in n_clears:
        for method in methods:
            for _ in range(n_per_method):
                tid += 1
                configs.append(NClearTrialConfig(
                    trial_id=tid, method=method,
                    n_clear=n_clear,
                    clear_time_sec=round(n_clear * CONTROL_PERIOD_SEC, 3),
                ))
    return configs


def run_batch(configs: list[NClearTrialConfig], out_csv: Path, log_root: Path,
              extra_pulse_flags: list[str] = ()):
    fieldnames = ["trial_id", "method", "n_clear", "clear_time_sec",
                  "result", "elapsed_sec", "note"]
    write_header = not out_csv.exists()

    with open(out_csv, "a", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        if write_header:
            writer.writeheader()

        for cfg in configs:
            pulse_extra_args = [
                "--clear-threshold", f"{cfg.n_clear}",
            ] + list(extra_pulse_flags)

            # N_clear별 서브폴더 - trial_id가 조합마다 겹칠 수 있으므로
            log_dir = log_root / f"nclear_{cfg.n_clear:03d}"
            log_dir.mkdir(parents=True, exist_ok=True)

            print(f"[trial {cfg.trial_id}] N_clear={cfg.n_clear} "
                  f"(~{cfg.clear_time_sec:.1f}s) method={cfg.method} 시작...")
            row = rmc.run_single_trial(cfg, log_dir, pulse_extra_args, world="main")
            writer.writerow(row)
            f.flush()
            elapsed_str = f"{row['elapsed_sec']:.1f}s" if row["elapsed_sec"] is not None else "N/A"
            print(f"[trial {cfg.trial_id}] -> {row['result']} ({elapsed_str}) {row['note']}")


def main():
    parser = argparse.ArgumentParser(description="통과 판정 주기(N_clear) 민감도 실험 (H4)")
    parser.add_argument("--n-clears", type=int, nargs="+", default=[10, 20, 30, 40, 50, 60])
    parser.add_argument("--trials", type=int, default=30, help="N_clear x 방법 조합당 반복 횟수")
    parser.add_argument("--methods", nargs="+", default=["vertical"],
                         help="기본은 vertical만 (제안 기법 파라미터 민감도 분석)")
    parser.add_argument("--out", type=str, default="results/nclear.csv")
    parser.add_argument("--log-mavros", action="store_true",
                         help="pulse_experiment.py에 --log-mavros 전달")
    parser.add_argument("--log-raw-lidar", action="store_true",
                         help="pulse_experiment.py에 --log-raw-lidar 전달")
    parser.add_argument("--quiet-pulse", action="store_true",
                         help="pulse_experiment.py에 --quiet 전달")
    parser.add_argument("--collision-source", choices=["auto", "gazebo", "openloop"], default="auto",
                         help="pulse_experiment.py에 --collision-source 전달 (기본 auto=Gazebo 물리엔진 우선)")
    args = parser.parse_args()

    extra_pulse_flags = ["--collision-source", args.collision_source]
    if args.log_mavros:
        extra_pulse_flags.append("--log-mavros")
    if args.log_raw_lidar:
        extra_pulse_flags.append("--log-raw-lidar")
    if args.quiet_pulse:
        extra_pulse_flags.append("--quiet")

    out_csv = PROJECT_DIR / args.out
    out_csv.parent.mkdir(parents=True, exist_ok=True)
    log_root = out_csv.parent / "logs" / out_csv.stem
    log_root.mkdir(parents=True, exist_ok=True)

    configs = build_configs(args.n_clears, args.trials, tuple(args.methods))

    print(f"총 {len(configs)}개 trial 실행 예정 "
          f"(N_clear {args.n_clears} x 방법 {args.methods} x {args.trials}회) -> {out_csv}")
    print("  N_clear -> 통과 판정 시간: "
          + ", ".join(f"{n}:{n * CONTROL_PERIOD_SEC:.1f}s" for n in args.n_clears)
          + "  (논문 이론값 3.0s = 30주기)")
    print("주의: 실험 진행 중에는 다른 무거운 프로그램을 동시에 켜두지 마세요 (real-time factor 흔들림 방지).")

    try:
        run_batch(configs, out_csv, log_root, extra_pulse_flags)
    except KeyboardInterrupt:
        print("\n사용자 중단 - 지금까지 결과는 CSV에 저장돼 있습니다.")
    finally:
        rmc.kill_sim_processes()


if __name__ == "__main__":
    main()

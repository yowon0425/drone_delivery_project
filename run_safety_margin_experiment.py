#!/usr/bin/env python3
"""
run_safety_margin_experiment.py
--------------------------------
H3: 안전 여유(safety_margin) / 감지 임계거리(d_safe) 민감도.

독립변인: safety_margin (이론값 1.1m 주변, 예: 0.7 / 0.9 / 1.1 / 1.3 / 1.5m)
  - margin과 d_safe는 별개 변수가 아님:
        d_safe = d_travel(0.77, 물리량으로 고정) + 지연항(0.1, 고정) + margin
  - 논문 3.3.2절 수식 3.6(p.3)
종속변인: 충돌률, 통과 소요시간(비행효율)
통제변인: 나머지 FSM 파라미터(N_clear 등), 복도 폭(main.world 4m 그대로),
          장애물 위치/크기(x=2,7,12, r=0.3)

margin만 바꿔서 d_safe를 계산하고 pulse_experiment.py에 --lidar-avoid-dist로
넘긴다. world 파일도, 시작 좌표도, 그 외 파라미터도 건드리지 않는다.
이 실험은 제안 기법(vertical)의 파라미터 민감도 분석이므로 기본 방법은
vertical 하나다 (--methods로 바꿀 수는 있음).

run_method_comparison.py의 PX4/mavros/모니터링 로직을 그대로 재사용한다.
(run_corridor_width_experiment.py와 같은 구조)

사용법:
    python3 run_safety_margin_experiment.py --trials 30
    python3 run_safety_margin_experiment.py --margins 0.7 0.9 1.1 1.3 1.5 --trials 30
"""

import argparse
import csv
from dataclasses import dataclass
from pathlib import Path

import run_method_comparison as rmc

PROJECT_DIR = Path(__file__).resolve().parent

D_TRAVEL = 0.77   # 논문 수식 3.6: 제동/회피 개시까지 이동거리 (물리량, 고정)
DELAY_TERM = 0.1  # 센서~제어 지연항 (고정)


def d_safe_from_margin(margin: float) -> float:
    return D_TRAVEL + DELAY_TERM + margin


@dataclass
class MarginTrialConfig:
    trial_id: int
    method: str
    safety_margin: float
    d_safe: float


def build_configs(margins, n_per_method, methods=("vertical",)) -> list[MarginTrialConfig]:
    configs = []
    tid = 0
    for margin in margins:
        for method in methods:
            for _ in range(n_per_method):
                tid += 1
                configs.append(MarginTrialConfig(
                    trial_id=tid, method=method,
                    safety_margin=margin, d_safe=round(d_safe_from_margin(margin), 4),
                ))
    return configs


def run_batch(configs: list[MarginTrialConfig], out_csv: Path, log_root: Path,
              extra_pulse_flags: list[str] = ()):
    fieldnames = ["trial_id", "method", "safety_margin", "d_safe",
                  "result", "elapsed_sec", "note"]
    write_header = not out_csv.exists()

    with open(out_csv, "a", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        if write_header:
            writer.writeheader()

        for cfg in configs:
            pulse_extra_args = [
                "--lidar-avoid-dist", f"{cfg.d_safe}",
            ] + list(extra_pulse_flags)

            # margin별 서브폴더 - trial_id가 margin마다 겹칠 수 있으므로
            log_dir = log_root / f"margin_{cfg.safety_margin:.2f}"
            log_dir.mkdir(parents=True, exist_ok=True)

            print(f"[trial {cfg.trial_id}] margin={cfg.safety_margin}m "
                  f"d_safe={cfg.d_safe:.2f}m method={cfg.method} 시작...")
            row = rmc.run_single_trial(cfg, log_dir, pulse_extra_args, world="main")
            writer.writerow(row)
            f.flush()
            elapsed_str = f"{row['elapsed_sec']:.1f}s" if row["elapsed_sec"] is not None else "N/A"
            print(f"[trial {cfg.trial_id}] -> {row['result']} ({elapsed_str}) {row['note']}")


def main():
    parser = argparse.ArgumentParser(description="안전 여유(margin)/d_safe 민감도 실험 (H3)")
    parser.add_argument("--margins", type=float, nargs="+", default=[0.7, 0.9, 1.1, 1.3, 1.5])
    parser.add_argument("--trials", type=int, default=30, help="margin x 방법 조합당 반복 횟수")
    parser.add_argument("--methods", nargs="+", default=["vertical"],
                         help="기본은 vertical만 (제안 기법 파라미터 민감도 분석)")
    parser.add_argument("--out", type=str, default="results/safety_margin.csv")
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

    configs = build_configs(args.margins, args.trials, tuple(args.methods))

    print(f"총 {len(configs)}개 trial 실행 예정 "
          f"(margin {args.margins} x 방법 {args.methods} x {args.trials}회) -> {out_csv}")
    print(f"  d_safe = {D_TRAVEL} + {DELAY_TERM} + margin  ->  "
          + ", ".join(f"{m}:{d_safe_from_margin(m):.2f}" for m in args.margins))
    print("주의: 실험 진행 중에는 다른 무거운 프로그램을 동시에 켜두지 마세요 (real-time factor 흔들림 방지).")

    try:
        run_batch(configs, out_csv, log_root, extra_pulse_flags)
    except KeyboardInterrupt:
        print("\n사용자 중단 - 지금까지 결과는 CSV에 저장돼 있습니다.")
    finally:
        rmc.kill_sim_processes()


if __name__ == "__main__":
    main()

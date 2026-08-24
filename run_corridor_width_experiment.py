#!/usr/bin/env python3
"""
run_corridor_width_experiment.py
----------------------------------
H2: 복도 폭 x 회피 방법(vertical/apf) 반복 실험.

폭마다 main.world의 벽 위치(wall_left/wall_right)와 천장 폭을 치환한 world
파일을 새로 만들어서 쓴다. 장애물 위치/크기(x=2,7,12, radius=0.3)는 절대
바꾸지 않는다 - control variable.

복도가 좁아지면 기존 LINE_TARGET_Y(-1.1), Y clamp([-1.8,1.8]), 초기 setpoint
y(-1.1)가 벽 또는 장애물과 겹칠 수 있다. 이 값들을 폭에 맞춰 다시 계산해서
pulse_experiment.py에 --line-target-y/--y-min/--y-max로 넘기고, 초기
setpoint도 같은 y로 맞춘다.

계산 방법: 벽 쪽 여유(WALL_CRUISE_BUFFER)와 장애물 쪽 여유
(OBSTACLE_RADIUS + DRONE_RADIUS, check_collision()과 동일 기준) 사이의
중간값을 순항 Y로 잡는다. 이 상수들은 기존 폭(4m)에서 기존 값(-1.1, ±1.8)과
정확히 일치하도록 역산한 값이다.

run_method_comparison.py의 PX4/mavros/모니터링 로직을 그대로 재사용한다.
"""

import argparse
import csv
from dataclasses import dataclass
from pathlib import Path

import run_method_comparison as rmc

PROJECT_DIR = Path(__file__).resolve().parent
BASE_WORLD = PROJECT_DIR / "main.world"

OBSTACLE_RADIUS = 0.3    # main.world 기준 (control variable, 안 건드림)
DRONE_RADIUS = 0.24      # pulse_experiment.py의 DRONE_RADIUS와 동일
WALL_CLAMP_BUFFER = 0.2  # 기존 Y clamp(폭4m -> ±1.8)를 역산해서 얻은 값
WALL_CRUISE_BUFFER = 0.34  # 기존 LINE_TARGET_Y(폭4m -> -1.1)를 역산해서 얻은 값


@dataclass
class WidthTrialConfig:
    trial_id: int
    method: str
    corridor_width: float


def build_configs(widths, n_per_method, methods=("vertical", "apf")) -> list[WidthTrialConfig]:
    configs = []
    tid = 0
    for width in widths:
        for method in methods:
            for _ in range(n_per_method):
                tid += 1
                configs.append(WidthTrialConfig(trial_id=tid, method=method, corridor_width=width))
    return configs


def compute_line_target_y(half_width: float) -> float:
    wall_boundary = -(half_width - WALL_CRUISE_BUFFER)
    obstacle_boundary = -(OBSTACLE_RADIUS + DRONE_RADIUS)
    if wall_boundary >= obstacle_boundary:
        raise ValueError(
            f"half_width={half_width}m에서는 벽과 장애물 사이에 순항선을 잡을 수 없음 "
            f"(wall_boundary={wall_boundary:.2f}, obstacle_boundary={obstacle_boundary:.2f})"
        )
    return (wall_boundary + obstacle_boundary) / 2


def compute_y_clamp(half_width: float):
    limit = half_width - WALL_CLAMP_BUFFER
    if limit <= 0:
        raise ValueError(f"half_width={half_width}m가 WALL_CLAMP_BUFFER({WALL_CLAMP_BUFFER}m)보다 작음")
    return -limit, limit


def generate_world_file(width: float, out_path: Path) -> Path:
    half_width = width / 2.0
    text = BASE_WORLD.read_text()
    replacements = [
        ("<size>45 4 0.05</size>", f"<size>45 {width} 0.05</size>"),
        ("<pose>0 2 2.5 0 0 0</pose>", f"<pose>0 {half_width} 2.5 0 0 0</pose>"),
        ("<pose>0 -2 2.5 0 0 0</pose>", f"<pose>0 -{half_width} 2.5 0 0 0</pose>"),
    ]
    for old, new in replacements:
        if text.count(old) != 1:
            raise ValueError(f"main.world에서 치환 대상을 정확히 1번 못 찾음: {old!r}")
        text = text.replace(old, new)
    out_path.write_text(text)
    return out_path


def run_batch(configs: list[WidthTrialConfig], out_csv: Path, log_root: Path, world_dir: Path,
              extra_pulse_flags: list[str] = ()):
    fieldnames = ["trial_id", "method", "corridor_width", "result", "elapsed_sec", "note"]
    write_header = not out_csv.exists()

    world_cache = {}

    with open(out_csv, "a", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        if write_header:
            writer.writeheader()

        for cfg in configs:
            half_width = cfg.corridor_width / 2.0

            if cfg.corridor_width not in world_cache:
                world_path = world_dir / f"corridor_{cfg.corridor_width:.1f}.world"
                generate_world_file(cfg.corridor_width, world_path)
                world_cache[cfg.corridor_width] = world_path
            world_path = world_cache[cfg.corridor_width]

            line_target_y = compute_line_target_y(half_width)
            y_min, y_max = compute_y_clamp(half_width)
            start_pose = (-8.0, line_target_y, 1.5)
            pulse_extra_args = [
                "--line-target-y", f"{line_target_y}",
                "--y-min", f"{y_min}",
                "--y-max", f"{y_max}",
            ] + list(extra_pulse_flags)

            # 폭별 서브폴더 - trial_id가 폭마다 겹치므로 (H2는 폭x방법x trial 조합이 많아 파일 수가 큼)
            log_dir = log_root / f"width_{cfg.corridor_width:.1f}"
            log_dir.mkdir(parents=True, exist_ok=True)

            print(f"[trial {cfg.trial_id}] width={cfg.corridor_width}m method={cfg.method} "
                  f"line_target_y={line_target_y:.2f} y_clamp=[{y_min:.2f},{y_max:.2f}] 시작...")
            row = rmc.run_single_trial(cfg, log_dir, pulse_extra_args,
                                        world=str(world_path), start_pose=start_pose)
            writer.writerow(row)
            f.flush()
            elapsed_str = f"{row['elapsed_sec']:.1f}s" if row["elapsed_sec"] is not None else "N/A"
            print(f"[trial {cfg.trial_id}] -> {row['result']} ({elapsed_str}) {row['note']}")


def main():
    parser = argparse.ArgumentParser(description="복도 폭 x 회피 방법 반복 실험 (H2)")
    parser.add_argument("--widths", type=float, nargs="+", default=[4.0, 3.0, 2.5, 2.0])
    parser.add_argument("--trials", type=int, default=30, help="폭x방법 조합당 반복 횟수")
    parser.add_argument("--methods", nargs="+", default=["vertical", "apf"])
    parser.add_argument("--out", type=str, default="results/corridor_width.csv")
    parser.add_argument("--log-mavros", action="store_true",
                         help="pulse_experiment.py에 --log-mavros 전달 (open-loop vs 실제 mavros 위치 오차 로그)")
    parser.add_argument("--log-raw-lidar", action="store_true",
                         help="pulse_experiment.py에 --log-raw-lidar 전달 (1.5m 필터 이전 raw LiDAR 값도 로그)")
    parser.add_argument("--quiet-pulse", action="store_true",
                         help="pulse_experiment.py에 --quiet 전달 (CAMERA 디버그 로그 끔, 로그 용량 절감)")
    args = parser.parse_args()

    extra_pulse_flags = []
    if args.log_mavros:
        extra_pulse_flags.append("--log-mavros")
    if args.log_raw_lidar:
        extra_pulse_flags.append("--log-raw-lidar")
    if args.quiet_pulse:
        extra_pulse_flags.append("--quiet")

    out_csv = PROJECT_DIR / args.out
    out_csv.parent.mkdir(parents=True, exist_ok=True)
    # out 파일 이름별 서브폴더 - run_method_comparison.py 등 다른 실험과 로그 파일이 겹치지 않게.
    # 실제 폭별 서브폴더는 run_batch() 안에서 이 밑에 하나 더 만듦 (width_4.0/ 등)
    log_root = out_csv.parent / "logs" / out_csv.stem
    log_root.mkdir(parents=True, exist_ok=True)
    world_dir = out_csv.parent / "worlds"
    world_dir.mkdir(parents=True, exist_ok=True)

    configs = build_configs(args.widths, args.trials, tuple(args.methods))

    print(f"총 {len(configs)}개 trial 실행 예정 (폭 {args.widths} x 방법 {args.methods} x {args.trials}회) -> {out_csv}")
    print("주의: 실험 진행 중에는 다른 무거운 프로그램을 동시에 켜두지 마세요 (real-time factor 흔들림 방지).")

    try:
        run_batch(configs, out_csv, log_root, world_dir, extra_pulse_flags)
    except KeyboardInterrupt:
        print("\n사용자 중단 - 지금까지 결과는 CSV에 저장돼 있습니다.")
    finally:
        rmc.kill_sim_processes()


if __name__ == "__main__":
    main()

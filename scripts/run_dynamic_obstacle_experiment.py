#!/usr/bin/env python3
"""
run_dynamic_obstacle_experiment.py
-----------------------------------
동적 장애물(시드별 재현 가능한 무작위 Y 이동) 조건에서의 회피 실험.
이 스크립트 하나로 네 가지를 다 돌린다:

  (A) 방법 비교      : --methods vertical apf   (margins/n-clears/dropout-probs 안 줌)
  (B) H3 안전여유    : --methods vertical --margins 0.7 0.9 1.1 1.3 1.5
  (C) H4 통과판정주기 : --methods vertical --n-clears 10 20 30 40 50 60
  (D) H6 LiDAR 드롭아웃 : --methods vertical --dropout-probs 0.0 0.025 0.049 0.1 0.2
      (SIM_TO_REAL_GAP_CALIBRATION.md E항목 - DROW 실측 드롭아웃율 2.5~4.9%를
      pulse_experiment.py --lidar-dropout-prob로 주입해 알고리즘 강건성 재검증)

**왜 정적(H2)이 아니라 동적 조건에서 H3/H4를 돌리나:**
정적·넓은 복도에서는 margin/N_clear를 바꿔도 두 방법 다 100% 성공이라 파라미터
민감도가 안 드러난다(= H2와 구분 안 됨). 장애물이 예측 불가능하게 움직이면
  - margin(=d_safe)이 작으면: 다가오는 장애물에 늦게 반응 -> 충돌
  - margin이 크면: 멀리 있는 장애물에도 상승 -> 통과 소요시간↑
  - N_clear가 작으면: 아직 장애물 근처인데 하강 -> 재상승/충돌
  - N_clear가 크면: 다 지났는데 고도 유지 -> 소요시간↑
로 파라미터가 살아있는 제약이 된다. 같은 seed를 모든 파라미터값에 똑같이 줘서
"동일한 장애물 choreography에 대해 파라미터만 바꿨을 때"를 공정 비교한다.

CSV 컬럼: trial_id, method, corridor_width, obstacle_seed, obstacle_vmax,
          safety_margin, d_safe, n_clear, result, elapsed_sec, note

사용:
  python3 run_dynamic_obstacle_experiment.py --seeds 2 6 7 8 --trials 8
  python3 run_dynamic_obstacle_experiment.py --methods vertical --margins 0.7 0.9 1.1 1.3 1.5 \
      --seeds 2 6 7 --trials 5 --out results/h3_dynamic.csv
"""

import argparse
import csv
import os
import re
import subprocess
import sys
from dataclasses import asdict, dataclass
from pathlib import Path

import run_method_comparison as rmc
import run_corridor_width_experiment as h2

PROJECT_DIR = Path(__file__).resolve().parent.parent
BASE_WORLD = PROJECT_DIR / "sim" / "main.world"

OBSTACLE_RADIUS = 0.3
DYN_Y_MARGIN = 0.2
D_TRAVEL = 0.77   # 수식 3.6 (물리량 고정)
DELAY_TERM = 0.1

PLUGIN_RE = re.compile(r"\s*<plugin name=\"pedestrian\d*_move\".*?</plugin>", re.DOTALL)


def d_safe_from_margin(margin):
    return round(D_TRAVEL + DELAY_TERM + margin, 4)


@dataclass
class DynTrialConfig:
    trial_id: int
    method: str
    corridor_width: float
    obstacle_seed: int
    obstacle_vmax: float
    safety_margin: object   # float or "" (안 씀)
    d_safe: object          # float or ""
    n_clear: object         # int or ""
    dropout_prob: object    # float or "" (H6, 안 씀)


def build_configs(seeds, vmaxes, margins, n_clears, dropout_probs, n_per, methods, width):
    configs = []
    tid = 0
    for seed in seeds:
        for vmax in vmaxes:
            for margin in margins:
                for n_clear in n_clears:
                    for dropout_prob in dropout_probs:
                        for method in methods:
                            for _ in range(n_per):
                                tid += 1
                                configs.append(DynTrialConfig(
                                    trial_id=tid, method=method, corridor_width=width,
                                    obstacle_seed=seed, obstacle_vmax=vmax,
                                    safety_margin=("" if margin is None else margin),
                                    d_safe=("" if margin is None else d_safe_from_margin(margin)),
                                    n_clear=("" if n_clear is None else n_clear),
                                    dropout_prob=("" if dropout_prob is None else dropout_prob),
                                ))
    return configs


def generate_dynamic_world(width: float, out_path: Path) -> Path:
    half_width = width / 2.0
    text = BASE_WORLD.read_text()
    for old, new, expected in [
        ("<size>45 4 0.05</size>", f"<size>45 {width} 0.05</size>", 2),
        ("<pose>0 2 2.5 0 0 0</pose>", f"<pose>0 {half_width} 2.5 0 0 0</pose>", 1),
        ("<pose>0 -2 2.5 0 0 0</pose>", f"<pose>0 -{half_width} 2.5 0 0 0</pose>", 1),
    ]:
        if text.count(old) != expected:
            raise ValueError(f"main.world 치환 {expected}회 예상, {text.count(old)}회: {old!r}")
        text = text.replace(old, new)
    text, n = PLUGIN_RE.subn("", text)
    if n != 3:
        raise ValueError(f"planar_move plugin 3개를 제거해야 하는데 {n}개 제거됨")
    out_path.write_text(text)
    return out_path


def make_aux_launcher(seed: int, vmax: float, y_limit: float, seg_min: float = 0.5, seg_max: float = 2.5):
    def launch(log_dir: Path, tag: str):
        log_f = open(log_dir / f"{tag}_obstacles.log", "w")
        proc = subprocess.Popen(
            [sys.executable, "-u", str(PROJECT_DIR / "dynamic_obstacles.py"),
             "--seed", str(seed), "--vmax", f"{vmax}", "--y-limit", f"{y_limit}",
             "--seg-min", f"{seg_min}", "--seg-max", f"{seg_max}",
             "--duration", "180"],
            cwd=PROJECT_DIR, stdin=subprocess.DEVNULL,
            stdout=log_f, stderr=subprocess.STDOUT, preexec_fn=os.setsid,
        )
        return [(proc, log_f)]
    return launch


FIELDNAMES = ["trial_id", "method", "corridor_width", "obstacle_seed", "obstacle_vmax",
              "safety_margin", "d_safe", "n_clear", "dropout_prob",
              "result", "elapsed_sec", "note"]


def run_batch(configs, out_csv: Path, log_root: Path, world_dir: Path, extra_pulse_flags,
              obstacle_seg_min=0.5, obstacle_seg_max=2.5):
    write_header = not out_csv.exists()
    world_cache = {}

    with open(out_csv, "a", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=FIELDNAMES)
        if write_header:
            writer.writeheader()

        for cfg in configs:
            w = cfg.corridor_width
            half_width = w / 2.0
            if w not in world_cache:
                wp = world_dir / f"dynamic_{w:.1f}.world"
                generate_dynamic_world(w, wp)
                world_cache[w] = wp
            world_path = world_cache[w]

            line_target_y = h2.compute_line_target_y(half_width)
            y_min, y_max = h2.compute_y_clamp(half_width)
            start_pose = (-8.0, line_target_y, 2.0)
            y_limit = max(0.1, half_width - OBSTACLE_RADIUS - DYN_Y_MARGIN)

            pulse_extra_args = [
                "--line-target-y", f"{line_target_y}",
                "--y-min", f"{y_min}", "--y-max", f"{y_max}",
                "--corridor-half-width", f"{half_width}",
            ]
            if cfg.d_safe != "":
                pulse_extra_args += ["--lidar-avoid-dist", f"{cfg.d_safe}"]
            if cfg.n_clear != "":
                pulse_extra_args += ["--clear-threshold", f"{int(cfg.n_clear)}"]
            if cfg.dropout_prob != "":
                pulse_extra_args += ["--lidar-dropout-prob", f"{cfg.dropout_prob}",
                                      "--lidar-dropout-seed", f"{1000 + cfg.trial_id}"]
            pulse_extra_args += list(extra_pulse_flags)

            sweeptag = ""
            if cfg.safety_margin != "":
                sweeptag = f"_m{cfg.safety_margin}"
            elif cfg.n_clear != "":
                sweeptag = f"_nc{cfg.n_clear}"
            elif cfg.dropout_prob != "":
                sweeptag = f"_dp{cfg.dropout_prob}"
            log_dir = log_root / f"seed{cfg.obstacle_seed}_v{cfg.obstacle_vmax:.1f}{sweeptag}"
            log_dir.mkdir(parents=True, exist_ok=True)

            aux = make_aux_launcher(cfg.obstacle_seed, cfg.obstacle_vmax, y_limit,
                                    seg_min=obstacle_seg_min, seg_max=obstacle_seg_max)
            print(f"[trial {cfg.trial_id}] seed={cfg.obstacle_seed} m={cfg.safety_margin} "
                  f"nc={cfg.n_clear} method={cfg.method} 시작...")
            row = rmc.run_single_trial(cfg, log_dir, pulse_extra_args,
                                       world=str(world_path), start_pose=start_pose,
                                       aux_launcher=aux)
            writer.writerow(row)
            f.flush()
            es = f"{row['elapsed_sec']:.1f}s" if row["elapsed_sec"] is not None else "N/A"
            print(f"[trial {cfg.trial_id}] -> {row['result']} ({es}) {row['note']}")


def main():
    p = argparse.ArgumentParser(description="동적 장애물 회피 실험 (방법비교 / H3 / H4 겸용)")
    p.add_argument("--seeds", type=int, nargs="+", default=[2, 6, 7, 8])
    p.add_argument("--vmaxes", type=float, nargs="+", default=[1.0])
    p.add_argument("--margins", type=float, nargs="+", default=None,
                   help="H3: 안전여유 sweep. d_safe = 0.77 + 0.1 + margin. 안 주면 코드 기본(2.0).")
    p.add_argument("--n-clears", type=int, nargs="+", default=None,
                   help="H4: 통과 판정 주기 sweep. 안 주면 코드 기본(40).")
    p.add_argument("--dropout-probs", type=float, nargs="+", default=None,
                   help="H6: LiDAR 드롭아웃 확률 sweep (실측 DROW 2.5~4.9%% 기준). 안 주면 코드 기본(0.0=미적용).")
    p.add_argument("--obstacle-seg-min", type=float, default=0.5,
                   help="dynamic_obstacles.py --seg-min passthrough (장애물 방향전환 주기 하한, 기본 0.5=기존 동작). "
                        "ETH/UCY 실측 보행속도 자기상관 지속시간(tau~8s)과 비교시 '더 현실적인' 값(예 4.0)으로 "
                        "올려서 비교실험 가능 - results/real_pedestrian_motion/ 참고")
    p.add_argument("--obstacle-seg-max", type=float, default=2.5,
                   help="dynamic_obstacles.py --seg-max passthrough (기본 2.5=기존 동작, 실측 근거 비교시 예 12.0)")
    p.add_argument("--trials", type=int, default=8, help="조합당 반복")
    p.add_argument("--methods", nargs="+", default=["vertical", "apf"])
    p.add_argument("--width", type=float, default=3.0)
    p.add_argument("--out", type=str, default="results/dynamic_obstacle.csv")
    p.add_argument("--quiet-pulse", action="store_true")
    p.add_argument("--collision-source", choices=["auto", "gazebo", "openloop"], default="auto")
    p.add_argument("--apf-max-step", type=float, default=None,
                   help="pulse_experiment.py --apf-max-step 로 전달 (APF 틱당 y이동 상한, 진동 억제 테스트용)")
    args = p.parse_args()

    margins = args.margins if args.margins is not None else [None]
    n_clears = args.n_clears if args.n_clears is not None else [None]
    dropout_probs = args.dropout_probs if args.dropout_probs is not None else [None]

    extra_pulse_flags = ["--collision-source", args.collision_source]
    if args.apf_max_step is not None:
        extra_pulse_flags += ["--apf-max-step", f"{args.apf_max_step}"]
    if args.quiet_pulse:
        extra_pulse_flags.append("--quiet")

    out_csv = PROJECT_DIR / args.out
    out_csv.parent.mkdir(parents=True, exist_ok=True)
    log_root = out_csv.parent / "logs" / out_csv.stem
    log_root.mkdir(parents=True, exist_ok=True)
    world_dir = out_csv.parent / "worlds"
    world_dir.mkdir(parents=True, exist_ok=True)

    configs = build_configs(args.seeds, args.vmaxes, margins, n_clears, dropout_probs,
                            args.trials, tuple(args.methods), args.width)
    print(f"총 {len(configs)} trial  (seed {args.seeds} x margins {margins} x "
          f"n_clears {n_clears} x dropout_probs {dropout_probs} x "
          f"방법 {args.methods} x {args.trials}) -> {out_csv}")
    print(f"장애물 이동 seg_min/seg_max = {args.obstacle_seg_min}/{args.obstacle_seg_max}s "
          f"(기본 0.5/2.5=기존 동작. 실측 근거는 results/real_pedestrian_motion/summary.json)")

    try:
        run_batch(configs, out_csv, log_root, world_dir, extra_pulse_flags,
                 obstacle_seg_min=args.obstacle_seg_min, obstacle_seg_max=args.obstacle_seg_max)
    except KeyboardInterrupt:
        print("\n중단 - 지금까지 결과는 CSV에 저장됨")
    finally:
        rmc.kill_sim_processes()


if __name__ == "__main__":
    main()

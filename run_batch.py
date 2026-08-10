"""
run_batch.py
------------
Baseline(APF) vs 제안 방법(수직회피) 비교 실험 + 파라미터 민감도 분석을 위한
배치 자동화 스크립트 스켈레톤.

TODO 표시된 부분은 실제 launch 파일/토픽 구조에 맞춰 채워야 함.
"""

import csv
import itertools
import json
import subprocess
import time
import signal
import os
from pathlib import Path
from dataclasses import dataclass, asdict
from typing import Optional

# ─────────────────────────────────────────────
# 1. 실험 조건 정의
# ─────────────────────────────────────────────

@dataclass
class TrialConfig:
    trial_id: int
    method: str          # "vertical" (제안) or "apf" (baseline)
    corridor_width: float
    safety_margin: float = 1.1     # nominal, Track2에서만 변경
    detect_threshold: Optional[float] = None  # None이면 안전마진 기반 계산값 사용
    seed: int = 0         # 장애물 위치 jitter용 random seed


def build_track1_configs() -> list[TrialConfig]:
    """Track 1: baseline vs 제안, 복도 폭 4단계 × 2방법 × 30trial = 240"""
    widths = [4.0, 3.0, 2.5, 2.0]
    methods = ["vertical", "apf"]
    n_trials = 30
    configs = []
    tid = 0
    for w, m in itertools.product(widths, methods):
        for i in range(n_trials):
            tid += 1
            configs.append(TrialConfig(
                trial_id=tid, method=m, corridor_width=w, seed=i
            ))
    return configs


def build_track2_configs() -> list[TrialConfig]:
    """Track 2 (1차): 안전마진 5단계 × 20trial = 100
    감지임계거리는 별도 파라미터로 분리해서 같은 방식으로 100개 추가 가능"""
    margins = [0.7, 0.9, 1.1, 1.3, 1.5]
    n_trials = 20
    configs = []
    tid = 10000  # track1과 id 겹치지 않게 offset
    for margin in margins:
        for i in range(n_trials):
            tid += 1
            configs.append(TrialConfig(
                trial_id=tid, method="vertical", corridor_width=4.0,
                safety_margin=margin, seed=i
            ))
    return configs


# ─────────────────────────────────────────────
# 2. Gazebo world 파라미터 주입
# ─────────────────────────────────────────────

def generate_world_file(corridor_width: float, out_path: Path) -> Path:
    """
    TODO: 기존 45x4x5 world SDF를 템플릿으로 만들어서
    벽 Y좌표만 corridor_width에 맞춰 치환 후 out_path에 저장.
    예: base_world.sdf.template 안의 {{WALL_Y}} 를 corridor_width/2 값으로 replace
    """
    template_path = Path("worlds/base_world.sdf.template")
    text = template_path.read_text()
    wall_y = corridor_width / 2.0
    text = text.replace("{{WALL_Y}}", str(wall_y))
    out_path.write_text(text)
    return out_path


# ─────────────────────────────────────────────
# 3. 단일 trial 실행
# ─────────────────────────────────────────────

TRIAL_TIMEOUT_SEC = 120  # trial당 최대 대기시간 - hang 방지

def run_single_trial(cfg: TrialConfig) -> dict:
    """
    1) world 파일 생성
    2) ros2 launch 실행 (subprocess)
    3) 결과 판별 (성공/충돌/timeout)
    4) 프로세스 정리
    """
    world_path = generate_world_file(cfg.corridor_width, Path(f"/tmp/world_{cfg.trial_id}.sdf"))

    # TODO: 실제 launch 커맨드로 교체.
    # method, safety_margin 등은 ROS2 launch argument 또는 param 파일로 전달
    launch_cmd = [
        "ros2", "launch", "drone_delivery", "sim_trial.launch.py",
        f"world:={world_path}",
        f"avoidance_method:={cfg.method}",
        f"safety_margin:={cfg.safety_margin}",
        f"seed:={cfg.seed}",
    ]

    start_time = time.time()
    proc = subprocess.Popen(launch_cmd, preexec_fn=os.setsid,
                             stdout=subprocess.PIPE, stderr=subprocess.STDOUT)

    result = "timeout"
    elapsed = None
    try:
        # TODO: 실제로는 poll하면서 특정 토픽(/mission_status 등) 구독해서
        # SUCCESS / COLLISION 신호 오면 즉시 종료하는 방식이 더 정확함.
        # 지금은 프로세스 종료 코드나 timeout으로만 단순 판별하는 뼈대.
        proc.wait(timeout=TRIAL_TIMEOUT_SEC)
        elapsed = time.time() - start_time
        result = "success"  # TODO: 실제 판별 로직으로 교체 (충돌 여부 등)
    except subprocess.TimeoutExpired:
        result = "timeout"
        elapsed = TRIAL_TIMEOUT_SEC
    finally:
        # 프로세스 그룹째 kill (Gazebo/ros2 자식 프로세스까지 정리)
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
        except ProcessLookupError:
            pass
        time.sleep(2)  # 다음 trial 전 정리 시간

    return {
        **asdict(cfg),
        "result": result,          # success / collision / timeout
        "elapsed_sec": elapsed,
        # TODO: 이동거리, 우회 경로 손실 등 추가 지표는
        # 노드가 rosbag 또는 별도 로그 파일로 남긴 걸 여기서 파싱해서 채우기
    }


# ─────────────────────────────────────────────
# 4. 배치 실행 + CSV 로깅
# ─────────────────────────────────────────────

def run_batch(configs: list[TrialConfig], out_csv: Path):
    fieldnames = list(asdict(configs[0]).keys()) + ["result", "elapsed_sec"]
    write_header = not out_csv.exists()

    with open(out_csv, "a", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        if write_header:
            writer.writeheader()

        for cfg in configs:
            print(f"[{cfg.trial_id}] method={cfg.method} width={cfg.corridor_width} "
                  f"margin={cfg.safety_margin} running...")
            row = run_single_trial(cfg)
            writer.writerow(row)
            f.flush()  # 중간에 죽어도 지금까지 결과는 남게


if __name__ == "__main__":
    Path("results").mkdir(exist_ok=True)

    # 먼저 Track 1 (headline 결과)부터 실행
    track1 = build_track1_configs()
    run_batch(track1, Path("results/track1_baseline_comparison.csv"))

    # Track 2 (파라미터 민감도, 1차: 안전마진만)
    track2 = build_track2_configs()
    run_batch(track2, Path("results/track2_param_sensitivity.csv"))
#!/usr/bin/env python3
"""
run_method_comparison.py
-------------------------
vertical(제안) vs apf(baseline) 반복 실험 자동화.

매 trial마다:
  1) PX4 SITL + Gazebo(headless) 새로 기동
  2) mavros_node 기동, FCU 연결 대기
  3) (-8.0, -1.1, 1.5)로 setpoint 스트림 시작
  4) OFFBOARD 전환 + ARM (mavros 서비스, QGroundControl 불필요)
  5) pulse_experiment.py --method {vertical|apf} 실행, stdout에서
     "실험 성공" / "충돌 발생" 마커로 결과 판별
  6) 모든 프로세스 종료 후 다음 trial

장애물 위치/크기(main.world), 시작 좌표, 코드 내 속도·게인 파라미터는
control variable이므로 이 스크립트가 절대 건드리지 않는다 — trial마다
바뀌는 것은 --method 뿐이다.

run_batch.py(Track1/2 - 복도 폭/안전마진 민감도 분석용 스켈레톤)와는 별개 파일이다.
"""

import argparse
import csv
import os
import re
import signal
import subprocess
import sys
import threading
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Optional

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode

PX4_DIR = Path.home() / "PX4-Autopilot"
PROJECT_DIR = Path(__file__).resolve().parent

START_POSE = (-8.0, -1.1, 1.5)   # 원본 워크플로우와 동일 (control variable)
OBSTACLES_X = [2.0, 7.0, 12.0]    # main.world 기준 (control variable)

PX4_READY_TIMEOUT = 90     # gz model spawn 등 SITL 기동 최대 대기(초).
                           # 이 환경에서 spawn이 몇 분씩 걸린 적이 있었다면 늘릴 것.
MAVROS_CONNECT_TIMEOUT = 30
OFFBOARD_ARM_TIMEOUT = 15
HANDOFF_OVERLAP_SEC = 2.0  # 워밍업 퍼블리셔 -> pulse_experiment.py 전환 시 setpoint 공백 방지
TRIAL_TIMEOUT_SEC = 120    # trial당 최대 대기시간 - hang 방지

POS_RE = re.compile(r"Drone:\s*\(\s*(-?\d+\.\d+),\s*(-?\d+\.\d+),\s*(-?\d+\.\d+)\)")


# ─────────────────────────────────────────────
# 1. 실험 조건 정의
# ─────────────────────────────────────────────

@dataclass
class TrialConfig:
    trial_id: int
    method: str  # "vertical"(제안) or "apf"(baseline)


def build_method_comparison_configs(n_per_method: int, methods=("vertical", "apf"),
                                     order: str = "blocked") -> list[TrialConfig]:
    configs = []
    tid = 0
    if order == "blocked":
        for method in methods:
            for _ in range(n_per_method):
                tid += 1
                configs.append(TrialConfig(trial_id=tid, method=method))
    else:  # interleaved: 시간에 따른 drift(발열, real-time factor 변화 등) 영향을 덜 받음
        for _ in range(n_per_method):
            for method in methods:
                tid += 1
                configs.append(TrialConfig(trial_id=tid, method=method))
    return configs


# ─────────────────────────────────────────────
# 2. 프로세스 관리 (PX4 SITL / mavros / pulse_experiment)
# ─────────────────────────────────────────────

class TrialSetupError(Exception):
    """trial 준비 단계(SITL 기동/연결/arm) 실패 - 실험 자체는 아직 시작 못 한 상태."""


def kill_sim_processes():
    patterns = [
        "px4_sitl_default/bin/px4",
        "gzserver",
        "gzclient",
        "sitl_run.sh",
        "make px4_sitl gazebo",
        "mavros_node",
    ]
    for p in patterns:
        subprocess.run(["pkill", "-9", "-f", p],
                        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(2)


def terminate_process(proc: Optional[subprocess.Popen], log_f=None):
    if proc is not None and proc.poll() is None:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
            proc.wait(timeout=5)
        except (ProcessLookupError, subprocess.TimeoutExpired):
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except ProcessLookupError:
                pass
    if log_f is not None:
        log_f.close()


def start_px4_sitl(log_path: Path, world: str = "main"):
    env = os.environ.copy()
    env["HEADLESS"] = "1"
    env["PX4_SITL_WORLD"] = world  # "main"이면 이름으로, 절대경로면 그 world 파일을 직접 사용
    log_f = open(log_path, "w")
    proc = subprocess.Popen(
        ["make", "px4_sitl", "gazebo"],
        cwd=PX4_DIR, env=env, stdin=subprocess.DEVNULL,
        stdout=log_f, stderr=subprocess.STDOUT, preexec_fn=os.setsid,
    )
    return proc, log_f


def wait_for_px4_ready(timeout=PX4_READY_TIMEOUT) -> bool:
    """sitl_run.sh가 gz model spawn을 통과하고 px4 바이너리가 실제로 뜨는지 폴링."""
    deadline = time.time() + timeout
    while time.time() < deadline:
        r = subprocess.run(["pgrep", "-f", "build/px4_sitl_default/bin/px4"],
                            stdout=subprocess.DEVNULL)
        if r.returncode == 0:
            time.sleep(5)  # EKF/센서 초기화 여유
            return True
        time.sleep(1)
    return False


def start_mavros(log_path: Path):
    log_f = open(log_path, "w")
    proc = subprocess.Popen(
        ["ros2", "run", "mavros", "mavros_node", "--ros-args",
         "-p", "fcu_url:=udp://:14540@127.0.0.1:14557"],
        stdin=subprocess.DEVNULL, stdout=log_f, stderr=subprocess.STDOUT,
        preexec_fn=os.setsid,
    )
    return proc, log_f


def run_pulse_experiment(method: str, log_path: Path, pulse_extra_args: list[str]):
    log_f = open(log_path, "w")
    proc = subprocess.Popen(
        # -u: 자식 프로세스 stdout을 unbuffered로 -> 파이프로 읽을 때 라인이 즉시 도착
        [sys.executable, "-u", str(PROJECT_DIR / "pulse_experiment.py"), "--method", method]
        + pulse_extra_args,
        cwd=PROJECT_DIR, stdin=subprocess.DEVNULL,
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        text=True, bufsize=1, preexec_fn=os.setsid,
    )
    return proc, log_f


# ─────────────────────────────────────────────
# 3. mavros 제어 (QGroundControl 없이 서비스로 offboard/arm)
# ─────────────────────────────────────────────

class TrialController(Node):
    def __init__(self, start_pose=START_POSE):
        super().__init__('run_method_comparison_controller')
        self.connected = False
        self.armed = False
        self.mode = ""
        self.start_pose = start_pose  # 폭에 따라 y가 벽 밖으로 나가지 않도록 trial마다 다르게 줄 수 있음
        self.create_subscription(State, '/mavros/state', self._state_cb, 10)
        self.setpoint_pub = self.create_publisher(PoseStamped, '/mavros/setpoint_position/local', 10)
        self.set_mode_cli = self.create_client(SetMode, '/mavros/set_mode')
        self.arm_cli = self.create_client(CommandBool, '/mavros/cmd/arming')
        self._stream_stop = None
        self._stream_thread = None

    def _state_cb(self, msg: State):
        self.connected = msg.connected
        self.armed = msg.armed
        self.mode = msg.mode

    def _publish_setpoint(self):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = self.start_pose
        self.setpoint_pub.publish(msg)

    def wait_connected(self, timeout: float) -> bool:
        deadline = time.time() + timeout
        while time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.2)
            if self.connected:
                return True
        return False

    def stream_setpoints(self, duration: float):
        """OFFBOARD 진입 전 PX4가 요구하는 setpoint 스트림을 미리 확립."""
        deadline = time.time() + duration
        while time.time() < deadline:
            self._publish_setpoint()
            rclpy.spin_once(self, timeout_sec=0.05)
            time.sleep(0.05)

    def set_offboard_and_arm(self, timeout=OFFBOARD_ARM_TIMEOUT) -> bool:
        deadline = time.time() + timeout
        while time.time() < deadline:
            self._publish_setpoint()  # 서비스 호출 중에도 스트림이 끊기면 안 됨
            rclpy.spin_once(self, timeout_sec=0.05)

            if self.mode != "OFFBOARD":
                if self.set_mode_cli.wait_for_service(timeout_sec=1.0):
                    req = SetMode.Request()
                    req.custom_mode = "OFFBOARD"
                    fut = self.set_mode_cli.call_async(req)
                    rclpy.spin_until_future_complete(self, fut, timeout_sec=2.0)
            elif not self.armed:
                if self.arm_cli.wait_for_service(timeout_sec=1.0):
                    req = CommandBool.Request()
                    req.value = True
                    fut = self.arm_cli.call_async(req)
                    rclpy.spin_until_future_complete(self, fut, timeout_sec=2.0)
            else:
                return True
            time.sleep(0.1)
        return self.mode == "OFFBOARD" and self.armed

    def start_setpoint_stream_thread(self):
        self._stream_stop = threading.Event()

        def _loop():
            while not self._stream_stop.is_set():
                self._publish_setpoint()
                time.sleep(0.1)

        self._stream_thread = threading.Thread(target=_loop, daemon=True)
        self._stream_thread.start()

    def stop_setpoint_stream_thread(self):
        if self._stream_stop is not None:
            self._stream_stop.set()
            self._stream_thread.join(timeout=1)


# ─────────────────────────────────────────────
# 4. pulse_experiment.py 출력 파싱 (성공/충돌/timeout 판별)
# ─────────────────────────────────────────────

def monitor_trial(proc: subprocess.Popen, log_f, timeout=TRIAL_TIMEOUT_SEC):
    start = time.time()
    result = "timeout"
    last_pos = None
    while True:
        if time.time() - start > timeout:
            result = "timeout"
            break
        line = proc.stdout.readline()
        if line == "" and proc.poll() is not None:
            result = "unknown_exit" if proc.returncode == 0 else "error"
            break
        if not line:
            continue
        log_f.write(line)
        log_f.flush()
        m = POS_RE.search(line)
        if m:
            last_pos = (float(m.group(1)), float(m.group(2)), float(m.group(3)))
        if "실험 성공" in line:
            result = "success"
            break
        if "충돌 발생" in line:
            result = "collision"
            break
    elapsed = time.time() - start
    return result, elapsed, last_pos


def nearest_obstacle_note(result: str, last_pos) -> str:
    if result != "collision" or last_pos is None:
        return ""
    x = last_pos[0]
    idx = min(range(len(OBSTACLES_X)), key=lambda i: abs(OBSTACLES_X[i] - x))
    return f"{idx + 1}번 장애물 부근(x={x:.1f})"


# ─────────────────────────────────────────────
# 5. 단일 trial 실행
# ─────────────────────────────────────────────

def run_single_trial(cfg: TrialConfig, log_dir: Path, pulse_extra_args: list[str],
                      world: str = "main", start_pose=START_POSE) -> dict:
    kill_sim_processes()

    tag = f"trial{cfg.trial_id:03d}_{cfg.method}"
    px4_log_path = log_dir / f"{tag}_px4.log"
    mavros_log_path = log_dir / f"{tag}_mavros.log"
    pulse_log_path = log_dir / f"{tag}_pulse.log"

    px4_proc, px4_log_f = start_px4_sitl(px4_log_path, world=world)
    mavros_proc, mavros_log_f = None, None
    ctrl = None
    pulse_proc, pulse_log_f = None, None
    result, elapsed, note = "error", None, ""
    t0 = time.time()

    try:
        if not wait_for_px4_ready():
            raise TrialSetupError("PX4 SITL이 제한시간 내 기동하지 않음 (gz model spawn hang 의심)")

        mavros_proc, mavros_log_f = start_mavros(mavros_log_path)

        rclpy.init()
        ctrl = TrialController(start_pose=start_pose)
        if not ctrl.wait_connected(MAVROS_CONNECT_TIMEOUT):
            raise TrialSetupError("mavros가 FCU에 연결되지 않음 (connected=false)")

        ctrl.stream_setpoints(3.0)
        if not ctrl.set_offboard_and_arm():
            raise TrialSetupError(f"OFFBOARD/ARM 실패 (mode={ctrl.mode}, armed={ctrl.armed})")

        # 워밍업 퍼블리셔는 계속 돌려둔 채로 pulse_experiment.py를 띄운다.
        # rclpy 노드 초기화에 시간이 걸리므로, 이 프로세스가 자기 setpoint를
        # 실제로 발행하기 시작할 때까지 스트림 공백이 생기면 PX4가 OFFBOARD를
        # 이탈할 수 있음 (COM_OF_LOSS_T 기본 0.5s) -> 겹치는 구간을 둔다.
        ctrl.start_setpoint_stream_thread()
        pulse_proc, pulse_log_f = run_pulse_experiment(cfg.method, pulse_log_path, pulse_extra_args)
        time.sleep(HANDOFF_OVERLAP_SEC)
        ctrl.stop_setpoint_stream_thread()

        result, elapsed, last_pos = monitor_trial(pulse_proc, pulse_log_f)
        note = nearest_obstacle_note(result, last_pos)

    except TrialSetupError as e:
        result = "setup_failed"
        elapsed = time.time() - t0
        note = str(e)
    finally:
        terminate_process(pulse_proc, pulse_log_f)
        if ctrl is not None:
            ctrl.destroy_node()
            rclpy.shutdown()
        terminate_process(mavros_proc, mavros_log_f)
        terminate_process(px4_proc, px4_log_f)
        kill_sim_processes()
        time.sleep(2)

    return {**asdict(cfg), "result": result, "elapsed_sec": elapsed, "note": note}


# ─────────────────────────────────────────────
# 6. 배치 실행 + CSV 로깅
# ─────────────────────────────────────────────

def run_batch(configs: list[TrialConfig], out_csv: Path, log_dir: Path, pulse_extra_args: list[str]):
    fieldnames = ["trial_id", "method", "result", "elapsed_sec", "note"]
    write_header = not out_csv.exists()

    with open(out_csv, "a", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        if write_header:
            writer.writeheader()

        for cfg in configs:
            print(f"[trial {cfg.trial_id}] method={cfg.method} 시작...")
            row = run_single_trial(cfg, log_dir, pulse_extra_args)
            writer.writerow(row)
            f.flush()
            elapsed_str = f"{row['elapsed_sec']:.1f}s" if row["elapsed_sec"] is not None else "N/A"
            print(f"[trial {cfg.trial_id}] -> {row['result']} ({elapsed_str}) {row['note']}")


def main():
    parser = argparse.ArgumentParser(description="vertical vs apf 반복 실험 자동화")
    parser.add_argument("--trials", type=int, default=30, help="방법당 반복 횟수 (기본 30)")
    parser.add_argument("--methods", nargs="+", default=["vertical", "apf"])
    parser.add_argument("--order", choices=["blocked", "interleaved"], default="blocked")
    parser.add_argument("--out", type=str, default="results/method_comparison.csv")
    parser.add_argument("--log-mavros", action="store_true",
                         help="pulse_experiment.py에 --log-mavros 전달 (open-loop vs 실제 mavros 위치 오차 로그)")
    parser.add_argument("--log-raw-lidar", action="store_true",
                         help="pulse_experiment.py에 --log-raw-lidar 전달 (1.5m 필터 이전 raw LiDAR 값도 로그)")
    parser.add_argument("--quiet-pulse", action="store_true",
                         help="pulse_experiment.py에 --quiet 전달 (CAMERA 디버그 로그 끔, 로그 용량 절감)")
    args = parser.parse_args()

    pulse_extra_args = []
    if args.log_mavros:
        pulse_extra_args.append("--log-mavros")
    if args.log_raw_lidar:
        pulse_extra_args.append("--log-raw-lidar")
    if args.quiet_pulse:
        pulse_extra_args.append("--quiet")

    out_csv = PROJECT_DIR / args.out
    out_csv.parent.mkdir(parents=True, exist_ok=True)
    # out 파일 이름별로 로그 서브폴더를 나눔 - 다른 실험 스크립트(run_corridor_width_experiment.py 등)와
    # trial_id가 겹쳐서 로그 파일을 서로 덮어쓰는 걸 방지
    log_dir = out_csv.parent / "logs" / out_csv.stem
    log_dir.mkdir(parents=True, exist_ok=True)

    if out_csv.exists():
        print(f"경고: {out_csv}가 이미 존재합니다 - 기존 행에 이어서 추가(append)됩니다. "
              f"trial_id는 이번 실행에서 다시 1부터 매겨지므로 이전 실행분과 겹칠 수 있습니다.")

    configs = build_method_comparison_configs(args.trials, tuple(args.methods), args.order)

    print(f"총 {len(configs)}개 trial 실행 예정 (방법당 {args.trials}회) -> {out_csv}")
    print("주의: 실험 진행 중에는 다른 무거운 프로그램을 동시에 켜두지 마세요 (real-time factor 흔들림 방지).")

    try:
        run_batch(configs, out_csv, log_dir, pulse_extra_args)
    except KeyboardInterrupt:
        print("\n사용자 중단 - 지금까지 결과는 CSV에 저장돼 있습니다.")
    finally:
        kill_sim_processes()


if __name__ == "__main__":
    main()

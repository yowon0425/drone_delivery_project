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

try:
    from gazebo_msgs.msg import ModelStates
    HAVE_GAZEBO_STATE = True
except ImportError:
    HAVE_GAZEBO_STATE = False

PX4_DIR = Path.home() / "PX4-Autopilot"
PROJECT_DIR = Path(__file__).resolve().parent.parent

START_POSE = (-8.0, -1.1, 2.0)   # pulse_experiment.py의 self.x/y/z 초기값과 일치시킴
OBSTACLES_X = [2.0, 7.0, 12.0]    # main.world 기준 (control variable)
DRONE_MODEL_NAME = "iris"        # Gazebo /model_states 상의 드론 모델 이름

PX4_READY_TIMEOUT = 90     # gz model spawn 등 SITL 기동 최대 대기(초).
                           # 이 환경에서 spawn이 몇 분씩 걸린 적이 있었다면 늘릴 것.
MAVROS_CONNECT_TIMEOUT = 30
OFFBOARD_ARM_TIMEOUT = 15
REACH_START_TIMEOUT = 90   # OFFBOARD 후 드론이 START_POSE에 실제 도달할 때까지 최대 대기(초).
REACH_START_TOL = 1.0      # START_POSE 도달 판정 반경(m). 스폰이 START_POSE라 보통 이륙만 하면 됨.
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
        "dynamic_obstacles.py",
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


def start_px4_sitl(log_path: Path, world: str = "main", spawn_xy=None):
    env = os.environ.copy()
    env["HEADLESS"] = "1"
    env["PX4_SITL_WORLD"] = world  # "main"이면 이름으로, 절대경로면 그 world 파일을 직접 사용
    if spawn_xy is not None:
        # 드론을 START_POSE 바로 근처에 스폰 -> 9m 리포지션 비행이 필요 없어짐
        # (trial당 ~40s 단축). sitl_run.sh를 PX4_SPAWN_X/Y/Z 를 읽도록 패치해 둠.
        env["PX4_SPAWN_X"] = f"{spawn_xy[0]}"
        env["PX4_SPAWN_Y"] = f"{spawn_xy[1]}"
        env["PX4_SPAWN_Z"] = "0.3"
    # PX4/gzserver stdout은 trial당 수백 MB까지 커지는데 분석에 안 쓰므로 버린다.
    # SITL 기동 확인은 wait_for_px4_ready()가 pgrep으로 하므로 로그 불필요.
    # 디버깅이 필요하면 KEEP_PX4_LOG=1 로 파일 유지.
    if os.environ.get("KEEP_PX4_LOG"):
        log_f = open(log_path, "w")
        out = log_f
    else:
        log_f = None
        out = subprocess.DEVNULL
    proc = subprocess.Popen(
        ["make", "px4_sitl", "gazebo"],
        cwd=PX4_DIR, env=env, stdin=subprocess.DEVNULL,
        stdout=out, stderr=subprocess.STDOUT, preexec_fn=os.setsid,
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
    # mavros stdout도 분석에 안 쓰므로 기본은 버림 (가끔 수십 MB까지 커짐).
    if os.environ.get("KEEP_MAVROS_LOG"):
        log_f = open(log_path, "w")
        out = log_f
    else:
        log_f = None
        out = subprocess.DEVNULL
    proc = subprocess.Popen(
        ["ros2", "run", "mavros", "mavros_node", "--ros-args",
         "-p", "fcu_url:=udp://:14540@127.0.0.1:14557"],
        stdin=subprocess.DEVNULL, stdout=out, stderr=subprocess.STDOUT,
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
        # start_pose는 Gazebo world 좌표 기준 목표(장애물 x=2,7,12과 같은 프레임).
        # 그런데 mavros setpoint_position/local은 PX4 로컬 프레임(원점 = 스폰 위치)
        # 이라, 스폰이 (1,1) 근처면 두 프레임이 ~(1,1)만큼 어긋난다. capture_frame_offset()
        # 으로 이 오프셋을 측정해서 setpoint_pose를 보정한다.
        self.world_start = start_pose
        self.setpoint_pose = start_pose      # mavros 프레임에서 실제로 publish할 값
        self.frame_offset = (0.0, 0.0)       # gazebo = mavros + offset
        self.create_subscription(State, '/mavros/state', self._state_cb, 10)
        self.setpoint_pub = self.create_publisher(PoseStamped, '/mavros/setpoint_position/local', 10)
        self.set_mode_cli = self.create_client(SetMode, '/mavros/set_mode')
        self.arm_cli = self.create_client(CommandBool, '/mavros/cmd/arming')
        self._stream_stop = None
        self._stream_thread = None
        self.drone_pos = None  # Gazebo /model_states 상의 드론 실제 위치
        if HAVE_GAZEBO_STATE:
            self.create_subscription(ModelStates, '/model_states', self._models_cb, 10)

    def _state_cb(self, msg: State):
        self.connected = msg.connected
        self.armed = msg.armed
        self.mode = msg.mode

    def _models_cb(self, msg: ModelStates):
        for name, pose in zip(msg.name, msg.pose):
            if name == DRONE_MODEL_NAME:
                self.drone_pos = (pose.position.x, pose.position.y, pose.position.z)
                return

    def capture_frame_offset(self, timeout: float = 10.0):
        """ARM 전, 스폰 위치에 있는 드론의 Gazebo 좌표를 읽어서 mavros<->world 프레임
        오프셋을 확정한다. mavros 로컬 원점 ≈ 스폰 위치이므로 offset ≈ 스폰 Gazebo 좌표.
        반환: (offset_x, offset_y). /model_states가 없으면 (0,0) (오프셋 보정 없음)."""
        if not HAVE_GAZEBO_STATE:
            return (0.0, 0.0)
        deadline = time.time() + timeout
        while time.time() < deadline and self.drone_pos is None:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.drone_pos is None:
            self.get_logger().warn("/model_states 미수신 - 프레임 오프셋 보정 생략")
            return (0.0, 0.0)
        self.frame_offset = (self.drone_pos[0], self.drone_pos[1])
        self.setpoint_pose = (self.world_start[0] - self.frame_offset[0],
                              self.world_start[1] - self.frame_offset[1],
                              self.world_start[2])
        self.get_logger().info(
            f"프레임 오프셋 {self.frame_offset[0]:.2f},{self.frame_offset[1]:.2f} "
            f"-> world {self.world_start} 도달용 mavros setpoint "
            f"({self.setpoint_pose[0]:.2f}, {self.setpoint_pose[1]:.2f}, {self.setpoint_pose[2]:.2f})")
        return self.frame_offset

    def _publish_setpoint(self):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = self.setpoint_pose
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

    def wait_reached_start(self, timeout=REACH_START_TIMEOUT, tol=REACH_START_TOL) -> bool:
        """OFFBOARD/ARM 후 드론이 START_POSE에 실제로 도달할 때까지 setpoint를 계속
        쏘면서 대기. 도달 전에 pulse_experiment.py를 띄우면 드론이 스폰 위치(장애물
        바로 옆)에서 FSM을 돌게 돼서 시작부터 엉뚱한 회피를 함.

        /model_states가 없으면(gazebo_msgs 미설치 등) 검증을 건너뛰고 True."""
        if not HAVE_GAZEBO_STATE:
            self.get_logger().warn("gazebo_msgs 없음 - START_POSE 도달 검증 생략")
            return True
        tx, ty, tz = self.world_start
        deadline = time.time() + timeout
        while time.time() < deadline:
            self._publish_setpoint()
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.drone_pos is not None:
                dx = self.drone_pos[0] - tx
                dy = self.drone_pos[1] - ty
                dz = self.drone_pos[2] - tz
                if (dx * dx + dy * dy + dz * dz) ** 0.5 <= tol:
                    return True
            time.sleep(0.05)
        if self.drone_pos is not None:
            d = ((self.drone_pos[0] - tx) ** 2 + (self.drone_pos[1] - ty) ** 2
                 + (self.drone_pos[2] - tz) ** 2) ** 0.5
            self.get_logger().warn(
                f"START_POSE 도달 실패: 현재 {self.drone_pos} 목표 {self.world_start} (거리 {d:.2f}m)")
        return False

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

COLLISION_SRC_RE = re.compile(r"충돌 발생 \(source=([^)]+)\)")


def monitor_trial(proc: subprocess.Popen, log_f, timeout=TRIAL_TIMEOUT_SEC):
    """결과 값:
      collision        - 무언가에 충돌 (회피 실패)
      success          - 바구니 착륙까지 완주 (전체 미션 성공)
      avoidance_success- 장애물 구간은 무충돌 통과("회피 통과")했으나 바구니 단계에서
                         끝남 (카메라 인식이 불안정하므로 H2/H3/H4/동적 실험의 "회피 성공"
                         지표는 이걸로 봄; h2_v3 병합)
      timeout          - 장애물 구간도 통과 못 하고 시간 초과
      basket_not_found - "회피 통과" 없이 바구니 미탐지로 끝남 (드물게)
    "회피 성공률" = result in (success, avoidance_success), "회피 실패" = collision.
    """
    start = time.time()
    result = "timeout"
    last_pos = None
    collision_src = ""
    passed_obstacles = False
    while True:
        if time.time() - start > timeout:
            result = "avoidance_success" if passed_obstacles else "timeout"
            break
        line = proc.stdout.readline()
        if line == "" and proc.poll() is not None:
            if passed_obstacles:
                result = "avoidance_success"
            else:
                result = "unknown_exit" if proc.returncode == 0 else "error"
            break
        if not line:
            continue
        log_f.write(line)
        log_f.flush()
        m = POS_RE.search(line)
        if m:
            last_pos = (float(m.group(1)), float(m.group(2)), float(m.group(3)))
        if "회피 통과" in line:
            passed_obstacles = True
            continue  # 마커만 기록하고 계속 (바구니 단계까지 지켜봄)
        if "실험 성공" in line:
            result = "success"
            break
        if "충돌 발생" in line:
            result = "collision"
            msrc = COLLISION_SRC_RE.search(line)
            if msrc:
                collision_src = msrc.group(1)
            break
        if "바구니 미탐지" in line:
            result = "avoidance_success" if passed_obstacles else "basket_not_found"
            break
    elapsed = time.time() - start
    return result, elapsed, last_pos, collision_src


def nearest_obstacle_note(result: str, last_pos, collision_src: str = "") -> str:
    if result != "collision" or last_pos is None:
        return ""
    x = last_pos[0]
    idx = min(range(len(OBSTACLES_X)), key=lambda i: abs(OBSTACLES_X[i] - x))
    src = f" [{collision_src}]" if collision_src else ""
    return f"{idx + 1}번 장애물 부근(x={x:.1f}){src}"


# ─────────────────────────────────────────────
# 5. 단일 trial 실행
# ─────────────────────────────────────────────

def run_single_trial(cfg: TrialConfig, log_dir: Path, pulse_extra_args: list[str],
                      world: str = "main", start_pose=START_POSE, aux_launcher=None) -> dict:
    """aux_launcher(log_dir, tag) -> [(proc, log_f), ...]: 드론이 START_POSE에 도달한 직후
    (FSM 시작 직전) 추가 프로세스를 띄우고 싶을 때 쓴다 (예: 동적 장애물 노드).
    반환된 프로세스들은 trial 종료 시 정리된다."""
    kill_sim_processes()

    tag = f"trial{cfg.trial_id:03d}_{cfg.method}"
    px4_log_path = log_dir / f"{tag}_px4.log"
    mavros_log_path = log_dir / f"{tag}_mavros.log"
    pulse_log_path = log_dir / f"{tag}_pulse.log"

    px4_proc, px4_log_f = start_px4_sitl(px4_log_path, world=world,
                                        spawn_xy=(start_pose[0], start_pose[1]))
    mavros_proc, mavros_log_f = None, None
    ctrl = None
    pulse_proc, pulse_log_f = None, None
    aux_procs = []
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

        # mavros 로컬 프레임 <-> Gazebo world 프레임 오프셋(≈스폰 위치)을 먼저 측정.
        # 이걸 반영하지 않으면 "x=-8로 가라"는 명령이 실제로는 world x≈-7에 드론을
        # 놓게 돼서 open-loop 좌표 전체가 ~1m 어긋난다.
        offset_x, offset_y = ctrl.capture_frame_offset()
        trial_pulse_args = list(pulse_extra_args) + [
            "--origin-offset-x", f"{offset_x}", "--origin-offset-y", f"{offset_y}"]

        ctrl.stream_setpoints(3.0)
        if not ctrl.set_offboard_and_arm():
            raise TrialSetupError(f"OFFBOARD/ARM 실패 (mode={ctrl.mode}, armed={ctrl.armed})")

        # 드론이 START_POSE에 실제로 도달할 때까지 대기. 이걸 안 하면 드론이
        # 스폰 위치(장애물1 바로 옆, ~1.4m)에서 FSM을 돌게 돼서 라이다 range_min
        # 클램핑 값을 보고 시작부터 회피해버림 ("설계 결함 2").
        if not ctrl.wait_reached_start():
            raise TrialSetupError(
                f"드론이 START_POSE({start_pose})에 도달하지 못함 - FSM 시작 전제 불충족")

        # 추가 노드(동적 장애물 등)를 FSM 시작 직전에 띄운다.
        if aux_launcher is not None:
            aux_procs = aux_launcher(log_dir, tag) or []

        # 워밍업 퍼블리셔는 계속 돌려둔 채로 pulse_experiment.py를 띄운다.
        # rclpy 노드 초기화에 시간이 걸리므로, 이 프로세스가 자기 setpoint를
        # 실제로 발행하기 시작할 때까지 스트림 공백이 생기면 PX4가 OFFBOARD를
        # 이탈할 수 있음 (COM_OF_LOSS_T 기본 0.5s) -> 겹치는 구간을 둔다.
        ctrl.start_setpoint_stream_thread()
        pulse_proc, pulse_log_f = run_pulse_experiment(cfg.method, pulse_log_path, trial_pulse_args)
        time.sleep(HANDOFF_OVERLAP_SEC)
        ctrl.stop_setpoint_stream_thread()

        result, elapsed, last_pos, collision_src = monitor_trial(pulse_proc, pulse_log_f)
        note = nearest_obstacle_note(result, last_pos, collision_src)
        if result == "collision" and collision_src and not note:
            note = collision_src

    except TrialSetupError as e:
        result = "setup_failed"
        elapsed = time.time() - t0
        note = str(e)
    finally:
        for ap, af in aux_procs:
            terminate_process(ap, af)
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
    parser.add_argument("--collision-source", choices=["auto", "gazebo", "openloop"], default="auto",
                         help="pulse_experiment.py에 --collision-source 전달 "
                              "(auto=Gazebo 물리엔진 우선, 기본값)")
    args = parser.parse_args()

    pulse_extra_args = ["--collision-source", args.collision_source]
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

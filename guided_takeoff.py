#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from __future__ import annotations

import argparse
import time
from pymavlink import mavutil

# ==== Defaults (F450 3S indoor low-alt test) ====
DEFAULT_DEVICE = "/dev/ttyAMA0"
DEFAULT_BAUD = 57600

HB_TIMEOUT = 10
ARM_TIMEOUT = 10

THR_MIN = 1000
THR_IDLE = 1100
THR_LIFTOFF_START = 1350
THR_MAX = 1540 #야외 1700 -> 실내 1530(배터리 체크 12.5 이상일경우)

TARGET_ALT = 0.6      # m
ALT_TIMEOUT = 6.0      # sec
HOLD_SEC = 4.0

ROLL_MID  = 1445  # 오른쪽으로 날아가니까 왼쪽 보정
PITCH_MID = 1490

# [수정] 여기에 args를 쓰는 변수를 두면 안 됩니다. 
# 이 값들은 함수 내부로 이동했습니다.

def parse_args():
    p = argparse.ArgumentParser()
    p.add_argument("--device", default=DEFAULT_DEVICE, help="serial device (default: /dev/ttyAMA0)")
    p.add_argument("--baud", type=int, default=DEFAULT_BAUD, help="baudrate (default: 57600)")

    # ramp / feel tuning
    p.add_argument("--thr-idle", type=int, default=THR_IDLE)
    p.add_argument("--thr-start", type=int, default=THR_LIFTOFF_START)
    p.add_argument("--thr-max", type=int, default=THR_MAX)

    # 빠른 초반 출력: quick spool 구간
    p.add_argument("--spool-sec", type=float, default=0.35,
                   help="quick spool duration before ramp (default: 0.35s)")
    p.add_argument("--spool-step", type=int, default=30,
                   help="PWM increment per step in quick spool (default: 30)")
    p.add_argument("--spool-dt", type=float, default=0.03,
                   help="dt per step in quick spool (default: 0.03s)")

    # 이후 완만 램프
    p.add_argument("--ramp-step", type=int, default=50,
                   help="PWM increment per step in ramp (default: 15)")
    p.add_argument("--ramp-dt", type=float, default=0.05,
                   help="dt per step in ramp (default: 0.05s)")

    p.add_argument("--target-alt", type=float, default=TARGET_ALT)
    p.add_argument("--alt-timeout", type=float, default=ALT_TIMEOUT)
    p.add_argument("--hold-sec", type=float, default=HOLD_SEC)

    p.add_argument("--mode", default="STABILIZE")
    return p.parse_args()


def connect(device: str, baud: int):
    m = mavutil.mavlink_connection(device, baud=baud)
    m.wait_heartbeat(timeout=HB_TIMEOUT)
    print(f"[LINK] heartbeat ok ({device} @ {baud})")
    return m


def set_mode(m, mode: str, timeout: float = 5.0):
    mode_id = m.mode_mapping().get(mode)
    if mode_id is None:
        raise RuntimeError(f"Unknown mode: {mode}")

    m.mav.set_mode_send(
        m.target_system,
        mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        mode_id,
    )

    t0 = time.time()
    while time.time() - t0 < timeout:
        if m.flightmode == mode:
            print(f"[MODE] {mode}")
            return
        time.sleep(0.1)
    raise TimeoutError(f"Mode timeout: {mode}")


def arm(m):
    print("[ARM] arming...")
    m.mav.command_long_send(
        m.target_system, m.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0,
        1, 0, 0, 0, 0, 0, 0
    )

    t0 = time.time()
    last_txt = 0.0
    while time.time() - t0 < ARM_TIMEOUT:
        msg = m.recv_match(type=["STATUSTEXT", "COMMAND_ACK"], blocking=False)
        if msg:
            if msg.get_type() == "STATUSTEXT":
                text = msg.text.decode(errors="ignore") if isinstance(msg.text, (bytes, bytearray)) else msg.text
                if ("PreArm" in str(text)) or ("Arm" in str(text)) or ("EKF" in str(text)):
                    if time.time() - last_txt > 0.2:
                        print("[FC]", text)
                        last_txt = time.time()
            elif msg.get_type() == "COMMAND_ACK":
                print(f"[ACK] cmd={msg.command} result={msg.result}")

        if m.motors_armed():
            print("[ARM] armed")
            return True

        time.sleep(0.1)

    raise TimeoutError("Arming timeout (see PreArm message above)")


def disarm(m, max_sec: float = 5.0):
    print("[DISARM] disarming...")
    try:
        m.arducopter_disarm()
    except Exception:
        # fallback
        m.mav.command_long_send(
            m.target_system, m.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            0, 0, 0, 0, 0, 0, 0
        )

    t0 = time.time()
    while time.time() - t0 < max_sec:
        if not m.motors_armed():
            print("[DISARM] done")
            return
        time.sleep(0.1)
    print("[WARN] disarm timeout (motors still armed?)")


def rc_override(m, thr: int, roll: int = ROLL_MID, pitch: int = PITCH_MID, yaw: int = 1500):
    m.mav.rc_channels_override_send(
        m.target_system, m.target_component,
        roll, pitch, thr, yaw,
        0, 0, 0, 0
    )


def get_baro_alt_nonblocking(m):
    """
    VFR_HUD는 들어오면 읽고, 없으면 None.
    (blocking=True로 기다리면 스로틀 램프가 끊겨서 체감 느려짐)
    """
    msg = m.recv_match(type="VFR_HUD", blocking=False)
    if not msg:
        return None
    return float(msg.alt)

def ramp_takeoff_stabilize(m, args):

    print("[TEST] Takeoff: ramp -> LONG pulse -> GENTLE cutback -> descend")

    # -----------------------------
    # Tunables (여기를 수정했습니다)
    # -----------------------------
    # [수정 1] 0.25초는 관성을 이기기에 너무 짧음
    MAX_PULSE_SEC = 0.5
    
    # [수정 2] 140을 깎으면 너무 많이 깎임 -> 80만 깎아서 1620 유지
    CUTBACK = 5              #1650-50=1600
    
    # args 사용 변수는 함수 내부에서 정의 (NameError 방지)
    HOLD_THR_MIN = args.thr_idle + 50 

    # -----------------------------
    # 1) Idle spin
    # -----------------------------
    thr = args.thr_idle
    rc_override(m, thr)
    time.sleep(0.15)

    # -----------------------------
    # 2) Quick spool
    # -----------------------------
    print(f"[SEQ] Quick Spool -> {args.thr_start}")
    t_end = time.time() + max(0.0, args.spool_sec)
    while time.time() < t_end:
        thr = min(thr + args.spool_step, args.thr_start, args.thr_max)
        rc_override(m, thr)
        time.sleep(max(0.0, args.spool_dt))
        if thr >= args.thr_start:
            break

    # -----------------------------
    # 3) Main ramp
    # -----------------------------
    print(f"[SEQ] Ramping Up to thr_max={args.thr_max}")
    start_time = time.time()
    reached_max = False

    while time.time() - start_time < args.alt_timeout:
        thr = min(thr + args.ramp_step, args.thr_max)
        rc_override(m, thr)

        alt = get_baro_alt_nonblocking(m)
        alt_str = f"{alt:.2f}m" if alt is not None else "N/A"
        # 너무 로그가 많으면 주석 처리 가능
        print(f"[THR] {thr} [ALT] {alt_str}")

        if thr >= args.thr_max:
            reached_max = True
            break

        time.sleep(max(0.0, args.ramp_dt))

    if not reached_max:
        print("[WARN] ramp timeout. Landing.")
        while thr > args.thr_idle:
            thr = max(args.thr_idle, thr - 40)
            rc_override(m, thr)
            time.sleep(0.08)
        rc_override(m, args.thr_idle)
        return

    # -----------------------------
    # 3.5) Pulse (길게 유지)
    # -----------------------------
    print(f"[PULSE] Hold thr_max={args.thr_max} for {MAX_PULSE_SEC:.2f}s (LIFT OFF!)")
    t_pulse = time.time()
    while time.time() - t_pulse < MAX_PULSE_SEC:
        rc_override(m, args.thr_max)
        # 0.05초마다 체크 (너무 길면 반응 느림)
        time.sleep(0.05)

    # -----------------------------
    # 3.6) Cutback (부드럽게)
    # -----------------------------
    hold_thr = max(HOLD_THR_MIN, args.thr_max - CUTBACK)
    thr = hold_thr
    print(f"[CUT] {args.thr_max} -> {hold_thr} (cutback={CUTBACK})")

    # -----------------------------
    # 4) Hold
    # -----------------------------
    print(f"[HOLD] {args.hold_sec:.2f}s at thr={thr}")
    hold_start = time.time()
    while time.time() - hold_start < args.hold_sec:
        rc_override(m, thr)
        time.sleep(0.1)

    # ---------------------------------------------------------
    # 5) Landing (Ultra-Low Alt Sink: 지면 밀착 후 즉시 정지)
    # ---------------------------------------------------------
    print("[LAND] Stage 1: Lowering to Safety Buffer")

    # Stage 1: 현재 홀드 스로틀에서 1220(지면 근접)까지 천천히 하강
    # 기체가 확 떨어지지 않도록 -10씩 깎으며 미세하게 내려갑니다.
    current_thr = thr
    while current_thr > 1220:
        current_thr -= 10
        rc_override(m, current_thr)
        time.sleep(0.2) # 하강 속도 조절
        if current_thr % 50 == 0:
            print(f" -> Lowering: {current_thr}")

    # Stage 2: 지면 밀착 하강 (1220 -> 1140)
    # 이 구간에서는 기체가 바닥에 거의 붙어 있어야 합니다.
    print("[LAND] Stage 2: Final Inch to Ground")
    while current_thr > 1140:
        current_thr -= 20
        rc_override(m, current_thr)
        time.sleep(0.1) 
        
    # Stage 3: Touchdown & Instant Kill (안착 및 즉시 차단)
    # 바닥에 닿았을 것이므로 0.3초만 눌러주고 바로 끕니다.
    print("[LAND] Stage 3: Ground Contact - Cutting Power")
    rc_override(m, 1050) # 바닥에 살짝 밀착
    time.sleep(0.3)      # 0.8초에서 0.3초로 단축 (모터 도는 시간 감소)

    # Stage 4: 최종 컷오프 및 물리적 정지 명령
    rc_override(m, 1000)
    print("[LAND] Disarming Motors...")
    try:
        m.arducopter_disarm() # 소프트웨어적으로 모터 정지 명령
    except:
        pass
    
    print("[LAND] Successfully Landed")

def clear_rc_override(m):
    m.mav.rc_channels_override_send(
        m.target_system, m.target_component,
        0, 0, 0, 0, 0, 0, 0, 0
    )


def main():
    args = parse_args()
    m = None

    try:
        m = connect(args.device, args.baud)
        set_mode(m, args.mode)
        arm(m)

        ramp_takeoff_stabilize(m, args)

    except Exception as e:
        print("[ERROR]", repr(e))
        
    finally:
        if m is not None:
            print("\n[SAFE] Emergency Landing Sequence Initiated")
            
            # ---------------------------------------------------------
            # [수정 핵심 1] STABILIZE 강제 전환 (Failsafe 탈출)
            # ---------------------------------------------------------
            try:
                print("1. Force STABILIZE Mode (Override Failsafe)")
                m.mav.set_mode_send(
                    m.target_system,
                    mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                    m.mode_mapping()["STABILIZE"]
                )
                time.sleep(0.2)
            except Exception:
                print(" -> Mode Set Failed")

            # ---------------------------------------------------------
            # [수정 핵심 2] 스로틀 바닥
            # ---------------------------------------------------------
            try:
                print("2. Force Throttle 1000")
                rc_override(m, 1000) 
                time.sleep(0.5) 
            except Exception:
                pass
            
            # ---------------------------------------------------------
            # [수정 핵심 3] 확인사살 Disarm
            # ---------------------------------------------------------
            print("3. Attempting DISARM")
            for i in range(3):
                try:
                    disarm(m, max_sec=1.0)
                    if not m.motors_armed():
                        print(" -> DISARM SUCCESS")
                        break
                except Exception:
                    pass
                print(f" -> Retry Disarm ({i+1}/3)...")

            # ---------------------------------------------------------
            # [수정 핵심 4] 최후의 정리
            # ---------------------------------------------------------
            try:
                if not m.motors_armed():
                    clear_rc_override(m)
                    print("4. RC Override Cleared")
                else:
                    print("[WARN] Motors still armed! Keeping Throttle 1000 lock.")
            except Exception:
                pass
                
        print("[END]")

if __name__ == "__main__":
    main()


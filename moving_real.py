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
THR_MAX = 1540  # 야외 1700 -> 실내 1530(배터리 체크 12.5 이상일경우)


TARGET_ALT = 0.6      # m
ALT_TIMEOUT = 6.0     # sec
HOLD_SEC = 1.0


ROLL_MID  = 1480  # 오른쪽으로 날아가니까 왼쪽 보정
PITCH_MID = 1500


# ====================================================
# 이동 세기 설정 (1500 기준, 멀어질수록 더 기울어짐)
# ====================================================
MOVE_PITCH_FWD  = 1500  # 앞으로: pitch 높임




def parse_args():
    p = argparse.ArgumentParser()
    p.add_argument("--device", default=DEFAULT_DEVICE)
    p.add_argument("--baud", type=int, default=DEFAULT_BAUD)


    p.add_argument("--thr-idle",  type=int,   default=THR_IDLE)
    p.add_argument("--thr-start", type=int,   default=THR_LIFTOFF_START)
    p.add_argument("--thr-max",   type=int,   default=THR_MAX)


    p.add_argument("--spool-sec",  type=float, default=0.35)
    p.add_argument("--spool-step", type=int,   default=30)
    p.add_argument("--spool-dt",   type=float, default=0.03)


    p.add_argument("--ramp-step", type=int,   default=50)
    p.add_argument("--ramp-dt",   type=float, default=0.05)


    p.add_argument("--target-alt",  type=float, default=TARGET_ALT)
    p.add_argument("--alt-timeout", type=float, default=ALT_TIMEOUT)
    p.add_argument("--hold-sec",    type=float, default=HOLD_SEC)


    p.add_argument("--mode", default="STABILIZE")
    return p.parse_args()




# ====================================================
# 연결 / 모드 / 암 / 디스암
# ====================================================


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
        0, 1, 0, 0, 0, 0, 0, 0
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
        m.mav.command_long_send(
            m.target_system, m.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0, 0, 0, 0, 0, 0, 0, 0
        )
    t0 = time.time()
    while time.time() - t0 < max_sec:
        if not m.motors_armed():
            print("[DISARM] done")
            return
        time.sleep(0.1)
    print("[WARN] disarm timeout (motors still armed?)")




# ====================================================
# RC 오버라이드 / 고도 읽기
# ====================================================


def rc_override(m, thr: int, roll: int = ROLL_MID, pitch: int = PITCH_MID, yaw: int = 1500):
    m.mav.rc_channels_override_send(
        m.target_system, m.target_component,
        roll, pitch, thr, yaw,
        0, 0, 0, 0
    )




def get_baro_alt_nonblocking(m):
    msg = m.recv_match(type="VFR_HUD", blocking=False)
    if not msg:
        return None
    return float(msg.alt)




# ====================================================
# 이동 함수 (앞 / 뒤 / 왼쪽 / 오른쪽)
# ====================================================


def move_forward(m, duration: float = 1.0, thr: int = 1535):
    """앞으로 이동: pitch 높임"""
    print(f"[MOVE] Forward {duration:.1f}s")
    t_end = time.time() + duration
    while time.time() < t_end:
        m.mav.rc_channels_override_send(
            m.target_system, m.target_component,
            ROLL_MID, MOVE_PITCH_FWD, thr, 1500, 0, 0, 0, 0
        )
        time.sleep(0.05)
    rc_override(m, thr)  # 중립 복귀
    print("[MOVE] Neutral")




def move_yaw(m, duration: float = 1.0, thr: int = 1535):
    print(f"[MOVE] Backward {duration:.1f}s")
    t_end = time.time() + duration
    while time.time() < t_end:
        m.mav.rc_channels_override_send(
            m.target_system, m.target_component,
            ROLL_MID, MOVE_PITCH_BWD, thr, 1480, 0, 0, 0, 0
        )
        time.sleep(0.05)
    rc_override(m, thr)
    print("[MOVE] Neutral")




# ====================================================
# 이륙 시퀀스
# ====================================================


def ramp_takeoff_stabilize(m, args):
    print("[TEST] Takeoff: ramp -> LONG pulse -> GENTLE cutback -> move -> descend")


    MAX_PULSE_SEC = 1.0
    CUTBACK = 5
    HOLD_THR_MIN = args.thr_idle + 50


    # 1) Idle spin
    thr = args.thr_idle
    rc_override(m, thr)
    time.sleep(0.15)


    # 2) Quick spool
    print(f"[SEQ] Quick Spool -> {args.thr_start}")
    t_end = time.time() + max(0.0, args.spool_sec)
    while time.time() < t_end:
        thr = min(thr + args.spool_step, args.thr_start, args.thr_max)
        rc_override(m, thr)
        time.sleep(max(0.0, args.spool_dt))
        if thr >= args.thr_start:
            break


    # 3) Main ramp
    print(f"[SEQ] Ramping Up to thr_max={args.thr_max}")
    start_time = time.time()
    reached_max = False


    while time.time() - start_time < args.alt_timeout:
        thr = min(thr + args.ramp_step, args.thr_max)
        rc_override(m, thr)
        alt = get_baro_alt_nonblocking(m)
        alt_str = f"{alt:.2f}m" if alt is not None else "N/A"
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


    # 3.5) Pulse
    print(f"[PULSE] Hold thr_max={args.thr_max} for {MAX_PULSE_SEC:.2f}s (LIFT OFF!)")
    t_pulse = time.time()
    while time.time() - t_pulse < MAX_PULSE_SEC:
        rc_override(m, args.thr_max)
        time.sleep(0.05)


    # 3.6) Cutback
    hold_thr = max(HOLD_THR_MIN, args.thr_max - CUTBACK)
    thr = hold_thr
    print(f"[CUT] {args.thr_max} -> {hold_thr} (cutback={CUTBACK})")


    # 4) Hold
    print(f"[HOLD] {args.hold_sec:.2f}s at thr={thr}")
    hold_start = time.time()
    while time.time() - hold_start < args.hold_sec:
        rc_override(m, thr)
        time.sleep(0.1)


    # ====================================================
    # 5) 이동 시퀀스 (여기서 원하는 대로 수정하세요!)
    # ====================================================
    print("[SEQ] Movement Sequence Start")


    move_forward(m,  duration=1.0, thr=hold_thr)
    time.sleep(0.3)


    move_yaw(m, duration=1.0, thr=hold_thr)
    time.sleep(0.3)


    print("[SEQ] Movement Sequence Done")


    # ====================================================
    # 6) Landing
    # ====================================================
    print("[LAND] Stage 1: Lowering to Safety Buffer")
    current_thr = thr
    while current_thr > 1220:
        current_thr -= 10
        rc_override(m, current_thr)
        time.sleep(0.2)
        if current_thr % 50 == 0:
            print(f" -> Lowering: {current_thr}")


    print("[LAND] Stage 2: Final Inch to Ground")
    while current_thr > 1140:
        current_thr -= 20
        rc_override(m, current_thr)
        time.sleep(0.1)


    print("[LAND] Stage 3: Ground Contact - Cutting Power")
    rc_override(m, 1050)
    time.sleep(0.3)


    rc_override(m, 1000)
    print("[LAND] Disarming Motors...")
    try:
        m.arducopter_disarm()
    except Exception:
        pass


    print("[LAND] Successfully Landed")




def clear_rc_override(m):
    m.mav.rc_channels_override_send(
        m.target_system, m.target_component,
        0, 0, 0, 0, 0, 0, 0, 0
    )




# ====================================================
# main
# ====================================================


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


            try:
                print("2. Force Throttle 1000")
                rc_override(m, 1000)
                time.sleep(0.5)
            except Exception:
                pass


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




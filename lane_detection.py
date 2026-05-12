#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
lane_detector.py
────────────────
흰색 두 줄 도로를 인식하고, 수평선(교차로)이 나타나면
turn_plan 순서에 따라 TURN 또는 FORWARD 를 반환한다.

단독 실행 (카메라/영상 테스트):
    python lane_detector.py --src 0
    python lane_detector.py --src video.mp4 --plan 0 1 0 1

드론 코드에서 import:
    from lane_detector import LaneDetector
    det = LaneDetector(src=0, turn_plan=[False, True, False])
    command, frame = det.step()   # "FORWARD" | "TURN" | "END"
    # 실제 yaw 완료 후:
    det.confirm_turn()
"""

import argparse
import cv2
import numpy as np

# 상태 머신 상태값
_ST_LANE         = "LANE"          # 직선 주행 중
_ST_INTERSECTION = "INTERSECTION"  # 수평선 감지 → 교차로 안
_ST_EXIT_WAIT    = "EXIT_WAIT"     # 수평선 사라진 후 안정화 대기


class LaneDetector:
    """
    turn_plan      : 교차로 순서대로 True(회전)/False(직진) 리스트
                     예) [False, True, False, True]
                     리스트 범위를 넘으면 False(직진) 처리
    direction      : "left" | "right"
    confirm_frames : 수평선이 이 프레임 수만큼 연속으로 보여야 교차로 진입 확정
    exit_frames    : 수평선이 이 프레임 수만큼 연속으로 안 보여야 이탈 확정
    exit_wait_frames: 이탈 확정 후 LANE 복귀까지 대기 프레임 (다음 교차로 오인식 방지)
    """

    def __init__(self,
                 src=0,
                 turn_plan: list | None = None,
                 direction: str = "left",
                 confirm_frames: int = 3,
                 exit_frames: int = 5,
                 exit_wait_frames: int = 15):

        self.cap = cv2.VideoCapture(src)
        if not self.cap.isOpened():
            raise RuntimeError(f"Cannot open source: {src}")

        self.turn_plan        = turn_plan or []
        self.direction        = direction
        self.confirm_frames   = confirm_frames
        self.exit_frames      = exit_frames
        self.exit_wait_frames = exit_wait_frames

        # ── 상태 머신 ────────────────────────────────────
        self._state           = _ST_LANE
        self._h_seen_count    = 0   # 수평선 연속 감지 프레임 수
        self._h_gone_count    = 0   # 수평선 연속 미감지 프레임 수
        self._exit_wait_left  = 0   # EXIT_WAIT 남은 프레임

        # ── 방향 / 회전 상태 ─────────────────────────────
        self.cross_count      = 0   # 지금까지 확정된 교차로 수
        self.initial_heading  = "N"
        self.heading          = "N"
        self.total_turns      = 0   # 실제 yaw 완료 횟수

    # ── 출발 기준 회전 여부 ──────────────────────────────
    @property
    def is_rotated(self) -> bool:
        """현재 heading 이 출발 방향(N)과 다르면 True."""
        return self.heading != self.initial_heading

    # ── 이미지 처리 ──────────────────────────────────────

    def _white_mask(self, frame):
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        return cv2.inRange(hsv,
                           np.array([0,   0, 200]),
                           np.array([180, 40, 255]))

    def _detect_lines(self, mask):
        edges = cv2.Canny(mask, 50, 150)
        lines = cv2.HoughLinesP(edges, 1, np.pi / 180,
                                threshold=60,
                                minLineLength=60,
                                maxLineGap=30)
        vertical, horizontal = [], []
        if lines is None:
            return vertical, horizontal
        for l in lines:
            x1, y1, x2, y2 = l[0]
            dx, dy = abs(x2 - x1), abs(y2 - y1)
            if dy > dx * 2:
                vertical.append((x1, y1, x2, y2))
            elif dx > dy * 2:
                horizontal.append((x1, y1, x2, y2))
        return vertical, horizontal

    def _lane_center(self, vertical_lines, width):
        if len(vertical_lines) < 2:
            return None
        xs = sorted((x1 + x2) // 2 for x1, y1, x2, y2 in vertical_lines)
        return (xs[0] + xs[-1]) // 2

    # ── 방향 업데이트 ─────────────────────────────────────

    def _update_heading(self):
        if self.direction == "left":
            mapping = {"N": "W", "W": "S", "S": "E", "E": "N"}
        else:
            mapping = {"N": "E", "E": "S", "S": "W", "W": "N"}
        self.heading      = mapping[self.heading]
        self.total_turns += 1

    def confirm_turn(self):
        """
        드론이 실제 yaw 회전을 완료한 뒤 외부(drone_camera.py)에서 호출.
        이 시점에 heading/total_turns 갱신 → is_rotated 가 여기서 변경됨.
        """
        self._update_heading()
        print(f"[CONFIRM_TURN] heading={self.heading}  "
              f"total_turns={self.total_turns}  is_rotated={self.is_rotated}")

    # ── 교차로 상태 머신 ──────────────────────────────────
    #
    #  LANE ──(수평선 confirm_frames 연속)──▶ INTERSECTION  ← 여기서만 cross_count++
    #                                              │
    #                                   (수평선 exit_frames 연속 없음)
    #                                              │
    #                                         EXIT_WAIT  ← exit_wait_frames 대기
    #                                              │
    #  LANE ◀────────────────────────────────────┘
    #
    def _update_state(self, h_detected: bool) -> bool:
        """
        반환값 True : 이번 프레임에 교차로 '진입 확정' 이벤트 발생
        """
        entered = False

        if self._state == _ST_LANE:
            if h_detected:
                self._h_seen_count += 1
                if self._h_seen_count >= self.confirm_frames:
                    # 교차로 진입 확정
                    self._state        = _ST_INTERSECTION
                    self._h_seen_count = 0
                    self._h_gone_count = 0
                    entered            = True
                    print(f"[STATE] LANE → INTERSECTION")
            else:
                self._h_seen_count = 0   # 연속 아니면 리셋

        elif self._state == _ST_INTERSECTION:
            if not h_detected:
                self._h_gone_count += 1
                if self._h_gone_count >= self.exit_frames:
                    self._state          = _ST_EXIT_WAIT
                    self._exit_wait_left = self.exit_wait_frames
                    self._h_gone_count   = 0
                    print(f"[STATE] INTERSECTION → EXIT_WAIT")
            else:
                self._h_gone_count = 0   # 아직 교차로 안

        elif self._state == _ST_EXIT_WAIT:
            self._exit_wait_left -= 1
            if self._exit_wait_left <= 0:
                self._state = _ST_LANE
                print(f"[STATE] EXIT_WAIT → LANE  (cross#{self.cross_count} cleared)")

        return entered

    # ── 한 프레임 처리 ───────────────────────────────────

    def step(self):
        """
        반환값: (command, frame)
            command : "FORWARD" | "TURN" | "END"
            frame   : 시각화 이미지 (영상 종료 시 None)
        """
        ret, frame = self.cap.read()
        if not ret:
            return "END", None

        frame = cv2.resize(frame, (320, 240))

        mask                 = self._white_mask(frame)
        vertical, horizontal = self._detect_lines(mask)
        center               = self._lane_center(vertical, frame.shape[1])
        h_detected           = len(horizontal) >= 2

        # 상태 머신 업데이트
        entered = self._update_state(h_detected)

        command = "FORWARD"

        # 교차로 진입 확정 시 turn_plan 확인
        if entered:
            self.cross_count += 1
            plan_idx = self.cross_count - 1
            do_turn  = (self.turn_plan[plan_idx]
                        if plan_idx < len(self.turn_plan) else False)

            print(f"[INTERSECTION #{self.cross_count}]  "
                  f"plan={'TURN' if do_turn else 'STRAIGHT'}  "
                  f"heading={self.heading}  is_rotated={self.is_rotated}")

            if do_turn:
                command = "TURN"
                print(f"  → TURN {self.direction.upper()} 명령 발생  "
                      f"(yaw 완료 후 confirm_turn() 호출 필요)")
            else:
                print(f"  → STRAIGHT (직진 유지)")

        # ── 시각화 ──────────────────────────────────────
        for x1, y1, x2, y2 in vertical:
            cv2.line(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
        for x1, y1, x2, y2 in horizontal:
            cv2.line(frame, (x1, y1), (x2, y2), (0, 0, 255), 3)
        if center is not None:
            cv2.line(frame, (center, 0), (center, 240), (255, 0, 0), 2)

        state_color = {
            _ST_LANE:         (200, 200, 200),
            _ST_INTERSECTION: (0,   0,   255),
            _ST_EXIT_WAIT:    (0,   165, 255),
        }
        rc = (0, 255, 255) if self.is_rotated else (255, 255, 255)
        cc = (0, 0,   255) if command == "TURN" else (0, 255, 0)

        overlay = [
            (f"cmd       : {command}",          (10, 20),  cc),
            (f"state     : {self._state}",       (10, 40),  state_color[self._state]),
            (f"heading   : {self.heading}",      (10, 60),  (0, 255, 255)),
            (f"is_rotated: {self.is_rotated}",   (10, 80),  rc),
            (f"cross#    : {self.cross_count}",  (10, 100), (200, 200, 200)),
            (f"turns     : {self.total_turns}",  (10, 120), (200, 200, 200)),
        ]
        for text, pos, color in overlay:
            cv2.putText(frame, text, pos,
                        cv2.FONT_HERSHEY_SIMPLEX, 0.42, color, 1)

        return command, frame

    def release(self):
        self.cap.release()


# ── 단독 실행 (카메라/영상 테스트) ──────────────────────

def main():
    p = argparse.ArgumentParser()
    p.add_argument("--src",            default="0",
                   help="웹캠 번호(0,1,...) 또는 영상 파일 경로")
    p.add_argument("--direction",      default="left",
                   choices=["left", "right"])
    p.add_argument("--confirm-frames", type=int, default=3,
                   help="교차로 진입 확정 연속 프레임 수")
    p.add_argument("--exit-frames",    type=int, default=5,
                   help="교차로 이탈 확정 연속 프레임 수")
    p.add_argument("--exit-wait",      type=int, default=15,
                   help="이탈 후 LANE 복귀 대기 프레임 수")
    p.add_argument("--plan",           type=int, nargs="*",
                   default=[0, 1, 0, 1],
                   help="교차로별 계획 (0=직진, 1=회전), 예) --plan 0 1 0 1")
    args = p.parse_args()

    src       = int(args.src) if args.src.isdigit() else args.src
    turn_plan = [bool(v) for v in args.plan]

    print(f"[CONFIG] src={src}  direction={args.direction}  plan={turn_plan}")
    print(f"         confirm={args.confirm_frames}  "
          f"exit={args.exit_frames}  exit_wait={args.exit_wait}")

    det = LaneDetector(
        src=src,
        turn_plan=turn_plan,
        direction=args.direction,
        confirm_frames=args.confirm_frames,
        exit_frames=args.exit_frames,
        exit_wait_frames=args.exit_wait,
    )

    try:
        while True:
            command, frame = det.step()

            if command == "END":
                print("[END] source exhausted")
                break

            print(f"cmd={command:<8}  state={det._state:<15}  "
                  f"heading={det.heading}  is_rotated={det.is_rotated}  "
                  f"cross={det.cross_count}  turns={det.total_turns}")

            # 단독 실행: 실제 yaw 없이 즉시 confirm
            if command == "TURN":
                det.confirm_turn()

            cv2.imshow("LaneDetector", frame)
            if cv2.waitKey(30) == 27:   # ESC
                break
    finally:
        det.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
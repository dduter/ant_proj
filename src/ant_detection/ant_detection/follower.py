# 파일 역할: 플로우차트 3-2의 대상 선택, 접근·감속·정지, 양쪽 ±30° 재탐색, 5장 촬영 및 판독 결과 처리 상태기계.
"""3-2 추종·정지·ArUco 촬영 상태기계(Follower) 도메인 모듈 (ROS 통신과 분리된 순수 로직)."""
from collections import deque
from dataclasses import dataclass
import math

from ant_interfaces.msg import ArucoResult

from .defaults import FOLLOW_DEFAULTS, SIZE
from .geometry import area, bearing, center, clip_box, iou, make_roi, wrap

# 상태 정의
IDLE, SELECT, SCAN, FOLLOW, LOST_WAIT, LOST_SEARCH, STOP, CAPTURE, WAIT_RESULT, DONE = (
    'IDLE', 'SELECT', 'SCAN', 'FOLLOW', 'LOST_WAIT', 'LOST_SEARCH', 'STOP', 'CAPTURE', 'WAIT_RESULT', 'DONE')

# 액션 종료 사유 (빈 문자열은 카메라 고장·예외·노드 종료에 따른 ABORTED)
ARRIVED, WRONG_MARKER, NO_MARKER, MARKER_LOST, CANCELED = (
    'ARRIVED', 'WRONG_MARKER', 'NO_MARKER', 'MARKER_LOST', 'CANCELED')

# ArUco 판독 응답 상태
TARGET_FOUND, OTHER_ID, NOT_FOUND = ArucoResult.TARGET_FOUND, ArucoResult.OTHER_ID, ArucoResult.NOT_FOUND


@dataclass
class FrameOut:
    """한 프레임 처리 결과로 촬영할 ROI 목록 및 묶음 경계 여부."""
    rois: list = None          # [(candidate_index, roi, is_target_person)] 또는 None
    first: bool = False        # 5장 묶음 중 첫 장
    last: bool = False         # 5장 묶음 중 마지막 장


@dataclass
class Rotation:
    """제자리 회전 탐색(SCAN / LOST_SEARCH) 진행 상태."""
    direction: int       # +1 = 왼쪽(반시계), -1 = 오른쪽
    goal: float          # 목표 회전각 (rad)
    t0: float            # 회전 시작 시각 (초)
    time_limit: float    # 최대 허용 시간 (초)
    done: float = 0.0    # 누적 회전량 (rad)


@dataclass
class Person:
    """현재 추종 중인 대상 1명의 관측·이력 정보."""
    box: tuple
    bearing: float
    heading_at_seen: float
    t_start: float
    t_seen: float
    t_best: float
    heights: deque
    best: float = 0.0
    t_near: float = None
    lost_fail: int = 0
    shot_set: int = 1


class Follower:
    """추종·정지·촬영 판단기. 외부 노드는 start / on_frame / on_result / tick 만 호출한다."""

    def __init__(self, params=None):
        self.p = {**FOLLOW_DEFAULTS, **(params or {})}
        self.state, self.reason, self.log = IDLE, '', []

    def start(self, now, marker_id):
        self.marker_id, self.reason, self.log = marker_id, '', []
        self.heading, self._cmd, self._t_tick = 0.0, (0.0, 0.0), now
        self._yaw, self._yaw_t, self.t_frame = None, None, None
        self.fx, self.cx = 1.0, 0.0
        self.person, self.rot = None, None
        self.checked, self.rejected_ids, self.rejected_dirs = 0, [], []
        self._go(SELECT, now, 'start')

    def finish(self, now, reason, why=''):
        self.reason = reason
        self._go(DONE, now, why or reason)

    @property
    def active(self):
        return self.state not in (IDLE, DONE)

    def _go(self, state, now, why=''):
        self.log.append((now, self.state, state, why))
        self.state, self.t_state, self.t_empty = state, now, None

    @property
    def wants_pose(self):
        return self.state in (SELECT, SCAN)

    @property
    def wants_odom(self):
        return self.state in (SCAN, LOST_SEARCH)

    @property
    def region(self):
        """FOLLOW 상태에서는 직전 각반 주변 범위만, 그 외 상태에서는 640 전체 화면."""
        if self.state != FOLLOW:
            return 0, 0, SIZE, SIZE
        x, y, w, h = self.person.box
        g = self.p['near_ratio'] * h
        return clip_box(x - g, y - g, x + w + g, y + h + g)

    # ------------------------------------------------ 영상(검출 후보) 1장 수신
    def on_frame(self, now, dets, fx, cx, t_frame=None):
        t_frame = now if t_frame is None else t_frame
        self.fx, self.cx, self.t_frame = fx, cx, t_frame
        if self.state in (SELECT, SCAN):
            ok = self._allowed(dets)
            if ok:
                self._follow_new(now, max(ok, key=area), t_frame)
            elif self.state == SELECT:
                self.t_empty = now if self.t_empty is None else self.t_empty
                if now - self.t_empty >= self.p['unseen_s']:
                    self._start_scan(now)
        elif self.state == FOLLOW:
            d = self._match(dets, self.person.box)
            if d is not None:
                self._seen(d, t_frame)
                self._judge_stop(now)
        elif self.state == LOST_WAIT:
            d = self._match(dets, self._box_after_turn())
            if d is not None:
                self._resume(now, d, t_frame)
        elif self.state == LOST_SEARCH:
            d = self._match_after_turn(dets)
            if d is not None:
                self._resume(now, d, t_frame)
        elif self.state in (STOP, CAPTURE, WAIT_RESULT):
            d = self._match(dets, self.person.box)
            if d is not None:
                self._seen(d, t_frame)
            if self.state == CAPTURE and t_frame >= self.t_next_shot:
                return self._capture(now, dets, d, t_frame)
        return FrameOut()

    # ------------------------------------------------ ArUco 판독 결과 수신
    def on_result(self, now, shot_set, status, read_ids):
        if self.state != WAIT_RESULT or shot_set != self.person.shot_set:
            return False
        if status == TARGET_FOUND:
            self.finish(now, ARRIVED)
            return True
        if status == NOT_FOUND:
            self._not_found(now, 'NOT_FOUND')
        else:
            for i in read_ids:
                if i != self.marker_id and i not in self.rejected_ids:
                    self.rejected_ids.append(int(i))
            self._reject(now, 'OTHER_ID')
        return True

    def _not_found(self, now, why):
        if self.person.shot_set == 1:
            self.person.shot_set = 2
            self._begin_capture(now, why + ', retake')
        else:
            self._reject(now, why + ' twice')

    # ------------------------------------------------ 20 Hz 주기 점검 및 속도 산출
    def tick(self, now, yaw=None):
        turned = self._cmd[1] * (now - self._t_tick)
        self._t_tick = now
        if yaw is not None:
            if self._yaw is not None:
                turned = wrap(yaw - self._yaw)
            self._yaw_t = now
        self._yaw = yaw
        self.heading += turned
        v, w = 0.0, 0.0
        if self.state == SELECT:
            if now - self.t_state > self.p['first_frame_wait_s']:
                if self.t_frame is None:
                    self.finish(now, '', 'no camera image')
                else:
                    self._start_scan(now)
        elif self.state == SCAN:
            w, over = self._rotate(now, turned, yaw is not None)
            if over:
                self._finish_empty(now)
        elif self.state == FOLLOW:
            v, w = self._follow(now)
        elif self.state == LOST_WAIT:
            if now - self.t_state >= self.p['lost_wait_s']:
                self._start_lost_search(now)
        elif self.state == LOST_SEARCH:
            w, over = self._rotate(now, turned, yaw is not None)
            if over:
                self._lost_failed(now)
        elif self.state == STOP:
            if now - self.t_state >= self.p['follow_settle_s']:
                self._begin_capture(now, 'settled')
        elif self.state == CAPTURE:
            if now - self.t_state > self.p['capture_max_s']:
                self._not_found(now, 'capture timeout')
        elif self.state == WAIT_RESULT:
            if now - self.t_state > self.p['result_wait_s']:
                self._not_found(now, 'result timeout')
        wmax = max(0.0, self.p['max_ang_vel'])
        vmax = max(0.0, self.p['follow_max_vel'])
        if not (math.isfinite(v) and math.isfinite(w)):
            v, w = 0.0, 0.0
        self._cmd = (min(max(v, 0.0), vmax), min(max(w, -wmax), wmax))
        return self._cmd

    # ------------------------------------------------ 대상 선택, 회전 탐색
    def _bearing(self, box):
        return bearing(center(box)[0], self.fx, self.cx)

    def _allowed(self, dets):
        return [d for d in dets if all(abs(wrap(self.heading + self._bearing(d.box) - r)) > self.p['reject_half_rad']
                                       for r in self.rejected_dirs)]

    def _follow_new(self, now, d, t_frame):
        self.person = Person(d.box, self._bearing(d.box), self.heading, now, t_frame, now,
                             deque([d.box[3]], maxlen=self.p['avg_frames']))
        self._go(FOLLOW, now, f'person {self.checked + 1}')

    def _start_scan(self, now):
        self.rot = Rotation(1, self.p['scan_rad'], now, self.p['scan_max_s'])
        self._go(SCAN, now)

    def _rotate(self, now, turned, has_yaw):
        r = self.rot
        if has_yaw:
            r.done += turned * r.direction
        if r.done >= r.goal or now - r.t0 > r.time_limit:
            return 0.0, True
        if not has_yaw:
            return 0.0, now - max(r.t0, self._yaw_t or r.t0) > self.p['odom_wait_s']
        if self.t_frame is None or now - self.t_frame > self.p['unseen_s']:
            return 0.0, False
        return r.direction * self.p['scan_ang_vel'], False

    # ------------------------------------------------ FOLLOW
    def _same_size(self, d):
        a, b = d.box[3], self.person.box[3]
        return min(a, b) >= self.p['match_size_ratio'] * max(a, b)

    def _box_after_turn(self):
        q = self.person
        x, y, w, h = q.box
        b = q.bearing - (self.heading - q.heading_at_seen)
        if abs(b) >= math.pi / 2:
            return None
        u = self.cx - self.fx * math.tan(b)
        return (u - w / 2, y, w, h) if 0 <= u <= SIZE else None

    def _match(self, dets, pb):
        if pb is None:
            return None
        gate = max(self.p['match_gate'] * pb[3], self.p['match_gate_min_px'])
        near = []
        for d in dets:
            dist = math.dist(center(d.box), center(pb))
            if self._same_size(d) and (dist <= gate or iou(d.box, pb) > 0):
                near.append((dist, d))
        return min(near, key=lambda n: n[0])[1] if near else None

    def _match_after_turn(self, dets):
        q = self.person
        last = q.heading_at_seen + q.bearing
        near = [(abs(wrap(self.heading + self._bearing(d.box) - last)), d)
                for d in self._allowed(dets) if self._same_size(d)]
        near = [n for n in near if n[0] <= self.p['lost_match_rad']]
        return min(near, key=lambda n: n[0])[1] if near else None

    def _seen(self, d, t):
        q = self.person
        q.box, q.bearing, q.heading_at_seen, q.t_seen = d.box, self._bearing(d.box), self.heading, t
        q.heights.append(d.box[3])

    def _resume(self, now, d, t):
        self.person.heights.clear()
        self.person.t_near = None
        self._seen(d, t)
        self._go(FOLLOW, now, 'found again')

    def _judge_stop(self, now):
        q = self.person
        if len(q.heights) < q.heights.maxlen:
            return
        avg = sum(q.heights) / len(q.heights)
        if avg >= q.best + self.p['grow_eps_px']:
            q.best, q.t_best = avg, now
        if avg < self.p['follow_slow_px']:
            q.t_near = None
        elif q.t_near is None:
            q.t_near = now
        if avg >= self.p['follow_stop_px']:
            self._go(STOP, now, f'height {avg:.0f} px')
        elif q.t_near is not None and now - max(q.t_near, q.t_best) >= self.p['stall_s']:
            self._go(STOP, now, f'stalled at {avg:.0f} px')

    def _follow(self, now):
        q = self.person
        if now - q.t_seen > self.p['unseen_s']:
            self._go(LOST_WAIT, now, 'unseen')
            return 0.0, 0.0
        if now - q.t_best >= self.p['follow_no_progress_s'] or now - q.t_start >= self.p['follow_person_s']:
            self._reject(now, 'no progress or person time over')
            return 0.0, 0.0
        slow = sum(q.heights) / len(q.heights) >= self.p['follow_slow_px']
        v = self.p['follow_slow_vel'] if slow else self.p['follow_max_vel']
        return v, self.p['turn_gain'] * (q.bearing - (self.heading - q.heading_at_seen))

    # ------------------------------------------------ LOST
    def _start_lost_search(self, now):
        q = self.person
        side = 1 if q.bearing >= 0 else -1
        direction = side if q.lost_fail % 2 == 0 else -side
        offset = wrap(self.heading - q.heading_at_seen) * direction
        goal = max(0.0, self.p['lost_search_rad'] - offset)
        limit = 2 * goal / self.p['scan_ang_vel'] + self.p['odom_wait_s']
        self.rot = Rotation(direction, goal, now, limit)
        self._go(LOST_SEARCH, now)

    def _lost_failed(self, now):
        self.person.lost_fail += 1
        if self.person.lost_fail >= self.p['lost_max_fail']:
            self.finish(now, MARKER_LOST)
        else:
            self._go(LOST_WAIT, now, 'search failed')

    # ------------------------------------------------ CAPTURE
    def _begin_capture(self, now, why):
        self.shots, self.t_next_shot = 0, now
        self._go(CAPTURE, now, f'set {self.person.shot_set}, {why}')

    def _capture(self, now, dets, target, t_frame):
        rois = [(i, make_roi(d.box, self.p['roi_margin_ratio']), d is target) for i, d in enumerate(dets)]
        self.shots += 1
        self.t_next_shot = t_frame + self.p['shot_interval_s'] * 0.9
        last = self.shots >= self.p['shot_count']
        if last:
            self._go(WAIT_RESULT, now)
        return FrameOut(rois, self.shots == 1, last)

    # ------------------------------------------------ 탈락, 다음 사람, 종료
    def _reject(self, now, why):
        q = self.person
        self.rejected_dirs.append(wrap(q.heading_at_seen + q.bearing))
        self.checked += 1
        if self.checked < self.p['follow_max_people']:
            self._go(SELECT, now, 'reject: ' + why)
        else:
            self._finish_empty(now)

    def _finish_empty(self, now):
        self.finish(now, WRONG_MARKER if self.rejected_ids else NO_MARKER)

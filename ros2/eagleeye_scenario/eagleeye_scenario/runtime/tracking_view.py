# -*- coding: utf-8 -*-
"""추적 카드 — 판단 노드가 지금 누구를 쫓는지 관리 페이지에 보인다. ROS 를 모른다.

    /decision/state              PatrolState   → on_state    지금 상태 · 대상 번호 · 위험도
    /perception/tracks           TrackedObject → on_tracks   대상의 자리 · 속도
    /decision/track_hint_result  String(JSON)  → on_hint_result  시연 힌트를 판단이 어떻게 처리했나
    /control/cmd                 ControlCmd    → on_control  제어 노드가 살아 있나 — 도착 시각만 본다
    (실행기 스냅숏)               SUSPECT · PATROL 참값 · 보낸 힌트 · 큐 상태

`scenario_node` 가 ROS 콜백에서 넣고, 웹 스레드가 `view()` 로 읽는다. 락 하나로 지킨다.

**대상이 정말 SUSPECT 인지를 보인다**(`match`). 판단은 인지 트랙을 쫓으므로 번호만 봐서는 그 차가 SUSPECT 인지
알 수 없다. 대상 트랙 자리와 SUSPECT 참값 자리가 MATCH_M 안이면 일치로 본다 — 시연 중에 엉뚱한 차를 쫓기
시작하면 여기서 바로 드러난다. 인지와 시나리오가 같은 MGeo 맵 좌표를 쓴다는 가정 위의 값이다.
"""
from __future__ import annotations

import json
import math
import threading
import time

# PatrolState.state — eagleeye_msgs/PatrolState.msg 상태 코드와 같은 순서다.
STATES = {
    0: ('PATROL', '순찰'),
    1: ('OBSERVE', '관찰'),
    2: ('REPORT', '보고'),
    3: ('TRACKING', '추적 중'),
    4: ('HANDOVER', '인계'),
    5: ('RETURN', '복귀'),
    6: ('ABORT', '정지'),
}
FOLLOWING = (1, 2, 3, 4)            # 대상을 따라가는 상태
CHASING = (3, 4)                    # 추적이 발동한 상태

STATE_STALE_SEC = 1.5               # 판단은 10 Hz 로 낸다 — 이만큼 끊기면 판단 노드 신호 없음
TRACKS_STALE_SEC = 1.0              # 인지 트랙이 이만큼 늙으면 대상 자리를 모른다고 본다
MATCH_M = 4.0                       # 대상 트랙과 SUSPECT 참값이 이만큼 안이면 같은 차
TRUTH_ID = 900_000                  # 참값 대상 번호 — eagleeye_common.suspect_fix.TRUTH_ID 와 같다(runner.TRUTH_ID 주석)
# 제어 노드는 30 Hz 로 /control/cmd 를 낸다 — 설 때도 제동 명령을 계속 싣는다(control_node._hold). 이만큼 끊기면 죽은 것으로
# 본다. 판단이 순찰을 내는데 차가 서 있던 일이 이것이었다(2026-09-27 상암 — 제어 노드가 예외로 죽고 launch 는 다시 띄우지
# 않았다. 판단 · 관제 어디에도 드러나지 않았다).
CONTROL_STALE_SEC = 1.0


class TrackingView:

    def __init__(self, now=None):
        self._now = now or time.monotonic
        self.lock = threading.Lock()
        self._state = None          # dict — 마지막 PatrolState
        self._tracks = {}           # 번호 → (x, y, vx, vy)
        self._tracks_at = None
        self._result = None         # dict — 마지막 힌트 결과
        self._result_at = None
        self._chase_since = None    # 추적(TRACKING · HANDOVER)에 들어간 시각
        self._chase_target = 0
        self._control_at = None     # 마지막 /control/cmd 도착 시각

    # ── 넣기 (ROS 콜백) ───────────────────────────────────
    def on_state(self, state, target_id, risk, hold_reason='', abort_reason=''):
        now = self._now()
        state, target_id = int(state), int(target_id)
        with self.lock:
            if state in CHASING:
                # 번호가 바뀌어도(인지가 같은 차를 새 번호로 냄) 추적은 이어진다 — 시각은 처음 들어간 때 그대로.
                if self._chase_since is None:
                    self._chase_since = now
                self._chase_target = target_id
            else:
                self._chase_since, self._chase_target = None, 0
            self._state = {'state': state, 'target_id': target_id, 'risk': float(risk),
                           'hold_reason': hold_reason, 'abort_reason': abort_reason, 'at': now}

    def on_tracks(self, tracks):
        """tracks — (번호, x, y, vx, vy) 들. 번호 0(연관 없는 검출)은 버린다."""
        now = self._now()
        table = {int(n): (float(x), float(y), float(vx), float(vy)) for n, x, y, vx, vy in tracks if n}
        with self.lock:
            self._tracks, self._tracks_at = table, now

    def on_control(self):
        """제어 지령 한 건이 왔다. 내용은 보지 않는다 — 살아 있는지만 본다(30 Hz 라 락 한 번이면 된다)."""
        now = self._now()
        with self.lock:
            self._control_at = now

    def on_hint_result(self, text):
        try:
            body = json.loads(text)
        except (TypeError, ValueError):
            return
        if not isinstance(body, dict):
            return
        with self.lock:
            self._result, self._result_at = body, self._now()

    def target_xy(self):
        """(상태 이름, 대상 번호, x, y) — 판단이 대상을 따라가는 동안. 대상 트랙이 안 보이면 x · y 가 None.
        대상이 없거나 판단 신호가 끊겼으면 None. 실행기가 1 초마다 기록에 남긴다(`TRACK_MATCH`)."""
        now = self._now()
        with self.lock:
            st = self._state
            if st is None or now - st['at'] > STATE_STALE_SEC or st['state'] not in FOLLOWING or not st['target_id']:
                return None
            fresh = self._tracks_at is not None and now - self._tracks_at <= TRACKS_STALE_SEC
            track = self._tracks.get(st['target_id']) if fresh else None
        name = STATES.get(st['state'], ('?', ''))[0]
        if track is None:
            return name, st['target_id'], None, None
        return name, st['target_id'], track[0], track[1]

    # ── 읽기 (웹 스레드) ───────────────────────────────────
    def view(self, suspect=None, patrol=None, last_hint=None, cues=()):
        """카드에 그릴 dict.

            suspect · patrol   실행기 스냅숏의 참값 {'x', 'y', 'speed_kmh', ...} (없으면 None)
            last_hint          실행기가 마지막으로 보낸 힌트 (`runner.last_hint`)
            cues               추적 큐 [{'index', 'label', 'state', 'remain'}] — 앱이 설정과 큐 상태를 합쳐 준다
        """
        now = self._now()
        with self.lock:
            st = None if self._state is None else dict(self._state)
            tracks = dict(self._tracks) if self._tracks_at is not None \
                and now - self._tracks_at <= TRACKS_STALE_SEC else {}
            result = None if self._result is None else dict(self._result, age_sec=round(now - self._result_at, 1))
            chase_since = self._chase_since
            control_at = self._control_at

        control_age = None if control_at is None else now - control_at
        out = {'control': {'alive': control_age is not None and control_age <= CONTROL_STALE_SEC,
                           'age_sec': None if control_age is None else round(control_age, 1)},
               'connected': st is not None and now - st['at'] <= STATE_STALE_SEC,
               'state': None, 'label': '판단 노드 신호 없음', 'chasing': False, 'following': False,
               'reason': '', 'chase_sec': None, 'target': None,
               'hint': self._hint_view(last_hint, result), 'cues': list(cues or [])}
        if st is None:
            return out
        name, label = STATES.get(st['state'], ('?', '알 수 없음'))
        out.update(state=name, label=label, chasing=st['state'] in CHASING, following=st['state'] in FOLLOWING,
                   reason=st['abort_reason'] or st['hold_reason'],
                   chase_sec=None if chase_since is None else round(now - chase_since, 1))
        if not out['connected']:
            out['label'] = '%s (판단 노드 신호 끊김 %.0f s)' % (label, now - st['at'])
        if st['state'] in FOLLOWING and st['target_id']:
            out['target'] = self._target_view(st['target_id'], st['risk'], tracks, suspect, patrol)
        return out

    @staticmethod
    def _target_view(number, risk, tracks, suspect, patrol):
        target = {'track_id': 'TRACK-%d' % number, 'number': number, 'risk': round(risk, 1),
                  'seen': number in tracks, 'speed_kmh': None, 'x': None, 'y': None,
                  'gap_m': None, 'suspect_m': None, 'match': None, 'truth': number == TRUTH_ID}
        if number == TRUTH_ID:
            # 참값 대상 — 판단 · 제어가 SUSPECT 참값을 대상 자체로 쫓는다. 인지 트랙에 이 번호는 없다.
            target.update(track_id='SUSPECT 참값', seen=suspect is not None)
            if suspect:
                target.update(x=round(suspect['x'], 1), y=round(suspect['y'], 1),
                              speed_kmh=suspect.get('speed_kmh'), suspect_m=0.0, match=True)
                if patrol:
                    target['gap_m'] = round(math.hypot(suspect['x'] - patrol['x'], suspect['y'] - patrol['y']), 1)
            return target
        if number not in tracks:
            return target
        x, y, vx, vy = tracks[number]
        target.update(x=round(x, 1), y=round(y, 1), speed_kmh=round(math.hypot(vx, vy) * 3.6, 1))
        if patrol:
            target['gap_m'] = round(math.hypot(x - patrol['x'], y - patrol['y']), 1)
        if suspect:
            d = math.hypot(x - suspect['x'], y - suspect['y'])
            target['suspect_m'] = round(d, 1)
            target['match'] = d <= MATCH_M
        return target

    @staticmethod
    def _hint_view(last_hint, result):
        """보낸 힌트와 그 결과. 결과는 **이번 힌트의 것**만 붙인다 — 지난 힌트의 성공이 이번 것처럼 보이면 안 된다."""
        if last_hint is None:
            return None
        hint = {'sent_t': last_hint.get('t'), 'source': last_hint.get('source'), 'zone': last_hint.get('zone'),
                'result': None}
        if result is not None and result.get('hint_id') == last_hint.get('hint_id'):
            hint['result'] = {k: result.get(k) for k in ('ok', 'track_id', 'distance_m', 'reason', 'state',
                                                          'age_sec')}
        return hint

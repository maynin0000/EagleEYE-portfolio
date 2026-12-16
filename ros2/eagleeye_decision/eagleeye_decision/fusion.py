"""AI 이상 점수 결합 — final_risk = α · risk_rule + (1 − α) · 100 · ai_score. ROS 없이 돈다(S15P21A205-102).

명세 08 §3.7-(3) · 12 §4. /ai/anomaly(AnomalyScore)가 fresh_sec(1.0 s) 넘게 끊기면 α = 1.0(룰 베이스만)으로 폴백하고
로그를 남긴다. α 기본은 1.0 — AI 모델을 검증한 뒤 낮춘다.

  명세에 없어 정한 것
  - 토픽이 살아 있어도 그 트랙의 점수가 fresh_sec 안에 없으면 그 트랙만 α = 1.0 — 점수 없는 트랙을 0 점으로 깎지 않는다
  - "서로 다른 근거 2종"(OBSERVE → REPORT)에는 AI 점수를 쓴 트랙의 evidence_codes 를 룰 코드와 합쳐 센다. UNKNOWN 은 세지 않는다
  - 관제 사건 근거에는 룰 코드별 기여분 뒤에 룰에 없는 AI 코드를 AI 값으로 붙인다
  - 표준 코드 표(명세 12 §4.2)에 없는 코드는 값과 함께 버린다
"""

import collections
import itertools
import math

STANDARD_CODES = ('LANE_TOUCH', 'LANE_CROSS', 'SWERVE', 'ZIGZAG', 'HARD_BRAKE', 'HARD_ACCEL', 'FLOW_DEV',
                  'WEAVING', 'UNKNOWN')
FORGET_SEC = 10.0                   # 이만큼 늙은 트랙 점수는 버린다

AiScore = collections.namedtuple('AiScore', 't score codes values model')


def evidence_kinds(codes):
    """서로 다른 근거 종류 수 — UNKNOWN 은 뺀다."""
    return len({c for c in codes if c != 'UNKNOWN'})


class AiFusion:
    """트랙별 AI 점수를 들고 있다가 룰 위험도와 결합한다."""

    def __init__(self, alpha=1.0, fresh_sec=1.0):
        self.alpha = min(1.0, max(0.0, float(alpha)))
        self.fresh_sec = float(fresh_sec)
        self.scores = {}                # 트랙 번호 → AiScore
        self.last_at = None             # 마지막으로 점수를 받은 시각
        self.live = False               # 지난 check 때 토픽이 살아 있었나

    def receive(self, now, track_id, score, codes=(), values=(), model=''):
        if not math.isfinite(float(score)):
            return
        pairs = [(str(c), float(v)) for c, v in itertools.zip_longest(codes, values, fillvalue=0.0)
                 if c in STANDARD_CODES]
        self.last_at = now
        self.scores[int(track_id)] = AiScore(now, min(1.0, max(0.0, float(score))), tuple(c for c, _ in pairs),
                                             tuple(v for _, v in pairs), str(model))

    def check(self, now):
        """토픽이 살아났거나 끊겼으면 ('live' | 'lost', 로그 글), 그대로면 None. 늙은 점수는 버린다."""
        for number in [n for n, s in self.scores.items() if now - s.t > FORGET_SEC]:
            del self.scores[number]
        live = self.last_at is not None and now - self.last_at <= self.fresh_sec
        if live == self.live:
            return None
        self.live = live
        if live:
            only = ' (1.0 이라 룰 베이스만)' if self.alpha >= 1.0 else ''
            return 'live', f'AI 점수 들어옴 — α {self.alpha:g}{only}'
        return 'lost', f'AI 점수 {self.fresh_sec:g} s 넘게 끊김 — α 1.0 으로 폴백(룰 베이스만)'

    def _used(self, now, track_id):
        """이 트랙에 AI 점수를 쓰나 — α < 1 이고 그 트랙 점수가 새것이면 그 점수, 아니면 None."""
        s = self.fresh_score(now, track_id)
        if self.alpha >= 1.0:
            return None
        return s

    def fresh_score(self, now, track_id):
        s = self.scores.get(int(track_id))
        return s if s is not None and 0 <= now - s.t <= self.fresh_sec else None

    def fuse(self, now, track_id, rule_risk, rule_codes):
        """(최종 위험도, 근거 코드 목록, 쓴 α)."""
        s = self._used(now, track_id)
        if s is None:
            return rule_risk, list(rule_codes), 1.0
        risk = self.alpha * rule_risk + (1.0 - self.alpha) * 100.0 * s.score
        return min(100.0, risk), list(dict.fromkeys(list(rule_codes) + list(s.codes))), self.alpha

    def evidence(self, now, track_id, rule_pairs):
        """사건에 싣는 근거 [(코드, 값)] — 룰 기여분에, AI 점수를 쓴 트랙이면 룰에 없는 AI 코드를 AI 값으로 붙인다."""
        pairs = list(rule_pairs)
        s = self._used(now, track_id)
        if s is not None:
            have = {c for c, _ in pairs}
            pairs += [(c, v) for c, v in zip(s.codes, s.values) if c not in have]
        return pairs

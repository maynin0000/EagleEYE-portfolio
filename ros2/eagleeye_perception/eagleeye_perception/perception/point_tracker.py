"""프레임 간 추적 — 점 목록에 번호를 이어 붙이고 속도를 추정한다. 레이더 · LiDAR 가 같이 쓴다(S15P21A205-132).

  짝짓기   점마다 아직 짝이 없는 트랙 가운데 가장 가까운 것을 고른다(한 트랙은 점 하나에만). 짝이 되면 번호를
           물려받고 위치 변화로 속도를 저역통과 추정한다. 짝이 없거나 너무 빨리 움직인 것이면 새 번호다.
  predict  트랙의 마지막 속도로 이번 시각 위치를 예측해 거리를 잰다. LiDAR 는 한 프레임이 약 0.2 s 라 달리는 차가
           그 사이 4~6 m 움직인다. 레이더는 예측 없이 지금까지와 똑같이 둔다.
  hold_sec 짝을 못 찾은 트랙을 이 시간 동안 기억했다가 다시 나타나면 같은 번호를 준다 — 클러스터가 한두 프레임
           빠져도 번호가 이어진다. 기억만 하고 내보내지 않는다(없는 물체를 앞에 세우지 않는다).
  번호     IdAllocator 하나를 여러 추적기가 같이 쓰면 센서가 달라도 번호가 겹치지 않는다. 융합 목록에서 한 번호가
           두 물체를 가리키면 받는 쪽이 한 물체로 본다.

속도는 짝이 처음 붙은 프레임부터 채워진다 — 그 프레임은 위치 변화를 그대로 쓰고 다음 프레임부터 저역통과한다. 갓
나타난 점은 속도 0 · matched False 로 나가고, 부르는 쪽이 신뢰도로 구분한다.
"""

import math


class IdAllocator:
    """추적 번호 발급기. 1 부터 준다 — 0 은 "번호 없음" 자리라 쓰지 않는다."""

    def __init__(self):
        self._next = 1

    def next(self):
        number = self._next
        self._next += 1
        return number


class PointTracker:

    def __init__(self, match_dist=4.0, velocity_alpha=0.4, max_speed=60.0, predict=False,
                 hold_sec=0.0, ids=None):
        self.match_dist = match_dist            # 이보다 멀면 같은 물체로 보지 않는다 (m)
        self.velocity_alpha = velocity_alpha    # 속도 저역통과 계수
        self.max_speed = max_speed              # 마지막 위치에서 이보다 빨리 움직였으면 오매칭 (m/s)
        self.predict = predict
        self.hold_sec = hold_sec
        self.ids = ids if ids is not None else IdAllocator()
        # 트랙: [맵 x, 맵 y, vx, vy, 번호, 마지막으로 본 시각]
        self._tracks = []
        self._prev_t = None

    def update(self, points, now):
        """points: [(맵 x, 맵 y)] → [(x, y, vx, vy, 짝지어짐, 번호)] — points 순서 그대로."""
        fresh = self._prev_t is not None and now - self._prev_t > 1e-3
        taken = set()
        out = []
        for px, py in points:
            vx = vy = 0.0
            matched = False
            number = 0
            hits = 0
            best_i = self._nearest(px, py, now, taken) if fresh else -1
            if best_i >= 0:
                bx, by, bvx, bvy, number, seen, hits = self._tracks[best_i]
                gap = now - seen
                taken.add(best_i)
                # 처음 짝이 붙은 트랙은 위치 변화를 그대로 쓴다 — 0 에서 저역통과로 올리면 0.4 → 0.64 → 0.78 배로
                # 다가오는 뒤차 속도를 서너 프레임 동안 낮게 본다(차선 변경 뒤차 TTC, S15P21A205-129).
                a = self.velocity_alpha if hits else 1.0
                vx = a * (px - bx) / gap + (1.0 - a) * bvx
                vy = a * (py - by) / gap + (1.0 - a) * bvy
                matched = True
                hits += 1
            if not number:
                number = self.ids.next()
            out.append((px, py, vx, vy, matched, number, hits))

        kept = [t for i, t in enumerate(self._tracks)
                if i not in taken and now - t[5] <= self.hold_sec]
        self._tracks = [[x, y, vx, vy, number, now, hits] for x, y, vx, vy, _, number, hits in out] + kept
        self._prev_t = now
        return [row[:6] for row in out]

    def _nearest(self, px, py, now, taken):
        """짝이 될 트랙의 순번. 없으면 -1."""
        best_i, best_d = -1, self.match_dist
        for i, (tx, ty, tvx, tvy, _, seen, _hits) in enumerate(self._tracks):
            gap = now - seen
            if i in taken or gap <= 1e-3:
                continue
            # 지난 프레임에 못 보고 기억만 하던 트랙은 hold_sec 안에서만 짝을 찾는다
            if seen < self._prev_t and gap > self.hold_sec:
                continue
            cx, cy = (tx + tvx * gap, ty + tvy * gap) if self.predict else (tx, ty)
            d = math.hypot(px - cx, py - cy)
            if d >= best_d:
                continue
            if math.hypot(px - tx, py - ty) / gap > self.max_speed:
                continue
            best_i, best_d = i, d
        return best_i

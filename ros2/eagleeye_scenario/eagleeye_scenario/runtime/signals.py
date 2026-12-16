# -*- coding: utf-8 -*-
"""관리 페이지의 신호등 제어 — 색을 강제로 지정하고, 지금 색을 지도에 보인다(S15P21A205-226).

시연에서 재현하려는 것은 **정당한 급제동**(적색 신호에 따른 감속)이다. 배경 NPC 의
난수적 신호 대기에 기대면 같은 장면이 두 번 나오지 않는다. 그래서 사람이 지도에서
신호를 눌러 색을 정한다.

    거는 길   gRPC `SetTrafficLightState` (`sim/world.set_traffic_light`)
    먹는 길   MORAI → `morai_io_node` 조회 스레드 → `/ground_truth/traffic_lights`
              → 제어 노드 `signal_gate` → 정지선 앞 speed_cap.
              **새로 깔 배관이 없다.** 색만 바꾸면 PATROL 이 알아서 선다
    읽는 길   교차로 제어기 단위 `GetIntersectionTLInfo` 한 바퀴 + 제어기 응답에
              없는 신호만 id 로 (`morai_io_node` 와 같은 방식)

## 신호는 낱개가 아니라 **묶음**이다 (S15P21A205-232)

신호 하나를 걸면 그 접근로의 **머리 하나**만 바뀐다. 같이 켜져야 하는 나머지는
교차로 주기대로 돌아 적색이 되고, 지도는 신호를 낱개로 그리므로 "녹색으로
고정했는데 적색으로 보인다" 가 된다. 쌍둥이(같은 링크에 물린 두 머리)는 정지선
좌표가 같아 **같은 픽셀에 겹쳐** 그려지기까지 한다.

Sangam 실측 2026-09-24 — 6개를 걸었을 때 같이 켜졌어야 하는데 안 걸린 신호가
17개였다. 그래서 `synced_traffic_light_set.json` 의 묶음을 읽어
(`mgeo/graph.synced_with`) **묶음 전체를 건다.**

MORAI 의 `set_sibling` 도 같은 일을 하는 것으로 보이지만 이 빌드에서 미검증이라
쓰지 않는다. 우리가 묶음을 알고 있으므로 낱개로 거는 편이 무엇이 바뀌는지
화면에 그대로 드러난다.

## 읽기는 화면용, 붙들기는 주행용 (S15P21A205-232)

이 둘을 하나로 묶어 두었던 것이 틀렸다. `신호 제어` 모드를 벗어나면 조회
스레드가 멎는데, 그러면 **색 읽기뿐 아니라 붙들기까지 멈췄다.** 사람이 신호를
녹색으로 고정해 두고 주행을 보려고 다른 모드로 돌아가면 그 순간부터 교차로
주기가 신호를 되찾아 갔다 — 화면은 마지막 읽은 색에서 얼어붙어 그 사실이
보이지도 않았다 (2026-09-24 Sangam 실측, 녹색 고정 5개 중 4개가 적색으로).

    읽기   화면이 쓰는 것이다. 비싸고(제어기 한 바퀴) 화면이 볼 때만 필요하다
    붙들기 **주행 동작을 좌우한다.** 붙들 것이 있으면 화면과 무관하게 돈다

그래서 스레드는 `watching or _held` 인 동안 돈다. 화면이 안 볼 때는 읽지 않고
**읽지 않은 채로 다시 건다**(`reassert(blind=True)`) — 덮였는지 알 길이 없으니
그냥 같은 값을 넣는다. 머리말 아래대로 같은 값을 다시 넣는 것은 해가 없다.

## 붙들어 둔다

강제 지정이 얼마나 유지되는지는 이 빌드에서 **미검증이다**(`부록-gRPC-API.md` §6
에서 ◐). 교차로 제어기가 다음 현시에 덮어쓸 수 있다. 그래서 지정한 색을 들고
있다가 읽은 색이 다르면 다시 건다(`POLL_HZ`). 제어기가 덮으면 곧 되돌아오고, 안
덮으면 같은 값을 다시 넣는 것이라 해가 없다 — **어느 쪽으로 밝혀져도 화면 동작은
같다.** `release` 하면 그만 걸고 제어기 주기에 맡긴다.

## 주행 루프와 같은 연결을 쓴다

`SimClient` 는 호출을 락으로 직렬화한다. 주행 루프가 30 Hz 로 그 락을 쓰므로 읽기는
**화면이 신호 제어를 켜 둔 동안만 1 Hz** 다. 제어기 단위로 읽는 까닭도 같다 — K-City
7곳 한 바퀴가 11~20 ms 인데, 신호 81개를 낱개로 물으면 그만큼 주행 명령이 밀린다.
"""
from __future__ import annotations

import threading
import time

from ..sim import world as W
from . import config as cfgmod

# 읽기 · 재지정 주기(Hz). 사람이 누르는 속도에 맞춘 값이다.
POLL_HZ = 1.0

# 시뮬레이터가 응답하는 바퀴에 id 로 이만큼 연달아 못 읽으면 없는 신호로 본다.
# `traffic_light_poller.GIVE_UP_AFTER` 와 같은 뜻이다 — 로컬 MGeo 에는 있는데
# 시뮬레이터가 모르는 신호가 실제로 있다(K-City IntTL8, 2026-09-15 실측).
GIVE_UP_AFTER = 3

# 지도에서 신호를 집을 때 인정하는 거리(m). 신호 좌표는 신호등 머리가 아니라
# **정지선**이라(`mgeo/graph.signals`) 링크 폭 남짓이면 충분하다.
PICK_RADIUS_M = 25.0

# 화면 버튼. **화면은 이 목록으로 그린다** — 색을 늘려도 UI 를 고치지 않는다.
SIGNAL_COLORS = [
    {'value': W.TL_RED, 'label': '적색'},
    {'value': W.TL_YELLOW, 'label': '황색'},
    {'value': W.TL_GREEN, 'label': '직진 녹색'},
    {'value': W.TL_LEFT, 'label': '좌회전 녹색'},
    {'value': W.TL_GREEN | W.TL_LEFT, 'label': '녹색+좌회전'},
    {'value': W.TL_RED | W.TL_LEFT, 'label': '적색+좌회전'},
]
ALLOWED_COLORS = {c['value'] for c in SIGNAL_COLORS}


def color_name(bits):
    """20 → '황+녹'. 색을 모르면 '없음'. 제어 노드 상태 줄과 같은 표기다."""
    if bits is None:
        return '없음'
    lit = [name for bit, name in ((W.TL_RED, '적'), (W.TL_YELLOW, '황'),
                                  (W.TL_GREEN, '녹'), (W.TL_LEFT, '좌'))
           if bits & bit]
    return '+'.join(lit) or str(bits)


class SignalControl:
    """지도에서 고른 신호의 색을 정하고, 지금 색을 들고 있는다.

    시뮬레이터와 MGeo 를 **함수로** 받는다 — 맵이 바뀌면 그래프가 갈리고, 주행
    준비 전에는 시뮬레이터가 없기 때문이다. 시뮬레이터가 없으면 읽기도 지정도
    하지 않고 까닭을 화면에 적는다(관리 페이지는 `--dry-run` 으로도 떠야 한다).
    """

    def __init__(self, sim_of, graph_of, log=None, background=True):
        self._sim_of = sim_of            # () -> SimClient | None
        self._graph_of = graph_of        # () -> LinkGraph
        self._log = log or (lambda kind, text: None)
        # 일꾼 스레드를 띄울지. 시험은 `refresh`·`reassert` 를 손으로 돌리므로
        # 끈다 — 뒤에서 1 Hz 로 같은 일을 하면 호출 횟수를 셀 수 없다.
        self._background = bool(background)
        self.lock = threading.RLock()
        self._thread = None
        self._stop = threading.Event()
        self.watching = False
        self._colors = {}                # 신호 id -> 비트 (None 이면 색을 모른다)
        self._held = {}                  # 신호 id -> {'color': 비트, 'sibling': bool}
        self._reasserts = {}             # 신호 id -> 다시 건 횟수(제어기가 덮은 횟수)
        self._misses = {}                # 신호 id -> id 조회 연속 실패
        self._missing = set()            # 시뮬레이터가 모르는 것으로 본 신호
        self._read_at = None             # 마지막으로 읽은 시각(monotonic)
        self._error = None

    # ── 화면이 부르는 것 ────────────────────────────────────
    def watch(self, on):
        """색 **읽기**를 켜고 끈다. 붙들기는 이것과 무관하다(머리말).

        여기서 읽지 않는다. 시뮬레이터가 멎어 있으면 한 바퀴가 타임아웃 몇 번
        만큼 걸리는데, 그동안 이 HTTP 요청이 돌아가지 않으면 화면이 멎는다.
        스레드가 곧바로 한 바퀴 돌며 결과는 다음 상태 응답에 실린다.
        """
        on = bool(on)
        with self.lock:
            if on == self.watching:
                return self.view()
            self.watching = on
        self._sync_thread()
        return self.view()

    def pick(self, xy):
        """지도 좌표에서 가장 가까운 차량 신호. 멀면 None.

        **연동 묶음도 같이 준다** — 무엇이 같이 바뀌는지 누르기 전에 알아야 한다.
        """
        best, best_d = None, None
        for s in self._graph_of().signals(car_only=True):
            dx = float(xy[0]) - s['position'][0]
            dy = float(xy[1]) - s['position'][1]
            d = dx * dx + dy * dy
            if best_d is None or d < best_d:
                best, best_d = s, d
        if best is None or best_d > PICK_RADIUS_M ** 2:
            return None
        group = self._graph_of().synced_with(best['idx'])
        return {'id': best['idx'], 'position': [round(v, 2) for v in best['position']],
                'link': best['link'], 'distance': round(best_d ** 0.5, 1),
                'group': group}

    def set(self, light_id, color, sibling=False):
        """신호와 **그 연동 묶음**의 색을 지정하고 붙든다(머리말).

        고른 신호를 먼저 건다. 그것이 실패하면 예외를 그대로 올린다 — 사람이 누른
        것이 안 먹었다는 뜻이라 화면이 까닭을 보여야 한다. 묶음의 나머지는 하나가
        죽어도 나머지를 계속 건다. 되읽어 화면에 실제 색을 준다.
        """
        lid = str(light_id or '').strip()
        if not lid:
            raise cfgmod.ConfigError('신호를 고르지 않았다')
        if lid not in {s['idx'] for s in self._graph_of().signals(car_only=False)}:
            raise cfgmod.ConfigError('이 맵에 없는 신호다: %s' % lid)
        try:
            bits = int(color)
        except (TypeError, ValueError):
            raise cfgmod.ConfigError('색이 숫자가 아니다: %r' % (color,))
        if bits not in ALLOWED_COLORS:
            raise cfgmod.ConfigError('쓸 수 없는 색이다: %s' % bits)
        sim = self._require_sim()

        group = self._graph_of().synced_with(lid)
        # 고른 것부터. 실패하면 SimError 가 그대로 올라간다 — 까닭을 화면에 보여 준다.
        W.set_traffic_light(sim, lid, bits, sibling=bool(sibling))
        done = [lid]
        for other in group[1:]:
            try:
                W.set_traffic_light(sim, other, bits, sibling=bool(sibling))
            except Exception as exc:          # noqa: BLE001 — 하나가 죽어도 나머지는 건다
                self._log('warn', '연동 신호 %s 를 걸지 못했다 — %s' % (other, exc))
                continue
            done.append(other)
        with self.lock:
            for member in done:
                # `lead` 는 사람이 **고른** 신호다. 화면이 묶음을 한 줄로 접고,
                # `자동` 한 번에 묶음째 풀 수 있는 근거다.
                self._held[member] = {'color': bits, 'sibling': bool(sibling),
                                      'lead': lid}
                self._reasserts.pop(member, None)
                self._missing.discard(member)
                self._misses.pop(member, None)
            self._error = None
        # 붙들 것이 생겼다. 화면이 안 보고 있어도 스레드가 돌아야 한다(머리말).
        self._sync_thread()
        self._log('ok', '신호 %s 를 %s 으로 지정했다%s'
                  % (lid, color_name(bits),
                     ' (연동 %d개 포함)' % (len(done) - 1) if len(done) > 1 else ''))

        ok, got = W.read_traffic_light(sim, lid)
        if ok:
            with self.lock:
                self._colors[lid] = got
                self._read_at = time.monotonic()
            if got != bits:
                self._log('warn', '신호 %s 가 지시대로 바뀌지 않았다 — 보냄 %s · 되읽음 %s'
                          % (lid, color_name(bits), color_name(got)))
        return self.view()

    def release(self, light_id=None):
        """붙들기를 그만둔다. 색은 교차로 제어기 주기에 맡긴다.

        **묶음째 푼다.** 묶음의 한 신호만 놓으면 그 접근로가 반쯤 고정된 채로
        남는데, 그런 상태를 화면에 보여 줄 방법도 없고 쓸 데도 없다. 묶음의
        어느 신호를 주든 같은 묶음이 통째로 풀린다.

        지정한 색을 되돌리지는 **않는다** — 원래 현시를 알 길이 없다. 제어기가
        다음 현시에 덮어쓰면 그대로 돌아간다.
        """
        with self.lock:
            if light_id is None:
                held, self._held = self._held, {}
                self._reasserts.clear()
            else:
                lid = str(light_id).strip()
                entry = self._held.get(lid)
                lead = (entry or {}).get('lead', lid)
                held = {m: v for m, v in self._held.items()
                        if v.get('lead', m) == lead}
                for m in held:
                    self._held.pop(m, None)
                    self._reasserts.pop(m, None)
        for lid in held:
            self._log('info', '신호 %s 를 자동으로 되돌렸다' % lid)
        self._sync_thread()
        return self.view()

    def reset(self, reason=''):
        """맵이 바뀌었을 때처럼, 들고 있던 것이 뜻을 잃을 때 비운다."""
        with self.lock:
            self._colors = {}
            self._held = {}
            self._reasserts = {}
            self._misses = {}
            self._missing = set()
            self._read_at = None
            self._error = None
        self._sync_thread()
        if reason:
            self._log('info', '신호 상태를 비웠다 — %s' % reason)

    def holds(self):
        """붙들어 둔 것을 설정에 저장할 모양으로 — 사람이 **고른** 신호(lead)만, id 순.

        묶음의 나머지는 싣지 않는다. 다시 걸 때 `set` 이 MGeo 연동 묶음으로 풀어 같은 신호들을 건다.
        """
        with self.lock:
            leads = {}
            for lid, v in self._held.items():
                lead = v.get('lead', lid)
                if lead == lid or lead not in leads:
                    leads[lead] = {'id': lead, 'color': int(v['color']), 'sibling': bool(v.get('sibling'))}
            return [leads[k] for k in sorted(leads)]

    def view(self):
        """화면이 쓰는 모양. **앱 락을 잡지 않는다** — 상태 응답이 여기서 막히면 안 된다."""
        with self.lock:
            age = None if self._read_at is None else round(
                time.monotonic() - self._read_at, 1)
            return {
                'watching': self.watching,
                # 붙들기만 도는 중인가. 이때 `colors` 는 마지막으로 읽은 값에서
                # 멈춰 있다 — 화면이 그것을 현재 색으로 그리면 안 된다.
                'holding': bool(self._held) and not self.watching,
                'connected': self._sim_of() is not None,
                'age': age,
                'colors': dict(self._colors),
                'held': {lid: dict(v) for lid, v in self._held.items()},
                'reasserts': dict(self._reasserts),
                'missing': sorted(self._missing),
                'error': self._error,
            }

    # ── 읽기 ────────────────────────────────────────────────
    def refresh(self):
        """한 바퀴 읽는다. 제어기를 먼저, 응답에 없는 신호만 id 로.

        하나도 못 읽으면 들고 있던 색을 **바꾸지 않는다** — 받는 쪽에서 색이 갑자기
        없어지는 것보다 나이가 드는 편이 낫다(`traffic_light_poller` 와 같은 판단).
        """
        sim = self._sim_of()
        if sim is None:
            with self.lock:
                self._error = '시뮬레이터에 연결되지 않았다'
            return {}
        try:
            graph = self._graph_of()
            controllers = graph.controllers()
            wanted = [s['idx'] for s in graph.signals(car_only=True)]
        except Exception as exc:                  # noqa: BLE001 — 지도가 없어도 화면은 산다
            with self.lock:
                self._error = '%s: %s' % (type(exc).__name__, exc)
            return {}

        lights, answered = {}, False
        for c in controllers:
            got = W.read_intersection_lights(sim, c['idx'])
            if got is None:
                continue
            answered = True
            lights.update(got)

        with self.lock:
            misses = dict(self._misses)
            missing = set(self._missing)
        # 제어기가 하나도 답하지 않았으면 낱개 조회도 하지 않는다. 시뮬레이터가
        # 멎은 것이라, 신호 수십 개를 타임아웃마다 물으면 그동안 주행 명령이
        # `SimClient` 락에서 밀린다. 제어기가 아예 없는 맵에서만 낱개로 간다.
        if controllers and not answered:
            wanted = []
        for lid in wanted:
            if lid in lights or lid in missing:
                continue
            ok, bits = W.read_traffic_light(sim, lid)
            if not ok:
                if answered:
                    misses[lid] = misses.get(lid, 0) + 1
                    if misses[lid] >= GIVE_UP_AFTER:
                        missing.add(lid)
                continue
            answered = True
            misses[lid] = 0
            lights[lid] = bits

        with self.lock:
            self._misses = misses
            self._missing = missing
            if lights or answered:
                self._colors = lights
                self._read_at = time.monotonic()
                self._error = None
            else:
                self._error = '신호 상태를 읽지 못했다'
        return lights

    # ── 붙들기 ──────────────────────────────────────────────
    def reassert(self, blind=False):
        """읽은 색이 붙들어 둔 색과 다르면 다시 건다(머리말).

        `blind` 면 읽은 색을 보지 않고 **그냥 다시 건다.** 화면이 색을 읽고 있지
        않을 때다 — 덮였는지 알 길이 없으니 같은 값을 넣는 쪽을 고른다. 그때는
        덮인 횟수도 세지 않는다. 세어도 뜻이 없고, 화면에 "다시 건 n회" 가
        1 Hz 로 오르기만 한다.

        로그는 신호마다 **처음 한 번만** 남긴다. 제어기가 계속 덮으면 1 Hz 로
        쌓여 기록 카드가 그것만으로 찬다. 횟수는 `view()` 의 `reasserts` 에 있다.
        """
        sim = self._sim_of()
        if sim is None:
            return
        with self.lock:
            held = {lid: dict(v) for lid, v in self._held.items()}
            colors = dict(self._colors)
        for lid, want in held.items():
            if not blind and colors.get(lid) == want['color']:
                continue
            try:
                W.set_traffic_light(sim, lid, want['color'], sibling=want['sibling'])
            except Exception as exc:              # noqa: BLE001 — 한 신호가 죽어도 나머지는 건다
                with self.lock:
                    self._error = '%s: %s' % (type(exc).__name__, exc)
                continue
            if blind:
                continue                          # 덮였는지 모르므로 세지 않는다
            with self.lock:
                first = lid not in self._reasserts
                self._reasserts[lid] = self._reasserts.get(lid, 0) + 1
            if first:
                self._log('warn', '신호 %s 의 색이 되돌아가 다시 걸었다 — 교차로 주기가 덮는다'
                          % lid)

    # ── 스레드 ──────────────────────────────────────────────
    def _sync_thread(self):
        """읽을 것이나 붙들 것이 있으면 돌리고, 둘 다 없으면 세운다.

        **락을 잡은 채로 부르지 않는다** — 세울 때 스레드를 join 하는데 그
        스레드도 같은 락을 쓴다.
        """
        with self.lock:
            want = self.watching or bool(self._held)
        if want:
            self._start()
        else:
            self._stop_thread()

    def holding(self):
        """붙들 것이 있는가. 화면이 안 봐도 일꾼이 돌아야 하는 까닭이다(머리말)."""
        with self.lock:
            return bool(self._held)

    def _start(self):
        if not self._background:
            return
        if self._thread is None or not self._thread.is_alive():
            self._stop.clear()
            self._thread = threading.Thread(
                target=self._run, name='signal-control', daemon=True)
            self._thread.start()

    def _stop_thread(self, timeout=2.0):
        self._stop.set()
        thread, self._thread = self._thread, None
        if thread is not None:
            thread.join(timeout)

    def _run(self):
        period = 1.0 / POLL_HZ
        while not self._stop.is_set():
            try:
                # 화면이 볼 때만 읽는다. 붙들기는 늘 한다(머리말).
                watching = self.watching
                if watching:
                    self.refresh()
                self.reassert(blind=not watching)
            except Exception as exc:              # noqa: BLE001 — 스레드가 죽으면 색이 멎는다
                with self.lock:
                    self._error = '%s: %s' % (type(exc).__name__, exc)
            self._stop.wait(period)

    def close(self):
        self._stop_thread()

    def _require_sim(self):
        sim = self._sim_of()
        if sim is None:
            raise cfgmod.ConfigError(
                '시뮬레이터에 연결되지 않았다 — 신호를 바꿀 수 없다')
        return sim

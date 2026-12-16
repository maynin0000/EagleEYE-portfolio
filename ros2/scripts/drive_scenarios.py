# -*- coding: utf-8 -*-
"""주행 시나리오 하네스 — 주행 종류를 **하나씩 띄워** 보고 통과/실패를 숫자로 낸다.

    python3 drive_scenarios.py --list              # 시나리오 목록
    python3 drive_scenarios.py 추종                # 하나만
    python3 drive_scenarios.py --all               # 전부 차례로
    python3 drive_scenarios.py 추월 --seconds 90   # 관찰 시간을 늘려

**스택이 이미 떠 있어야 한다.** 이 도구는 세계(NPC)를 만들고 토픽을 지켜볼 뿐, 노드를 띄우거나
죽이지 않는다 — 그래야 「지금 돌고 있는 그 스택」을 그대로 잰다.

    ros2 launch eagleeye_bringup eagleeye.launch.py map_name:=R_KR_PG_KIAPI comm:=false

**로그 문자열이 아니라 토픽으로 잰다.** 로그는 스택을 어떻게 띄웠느냐에 따라 어디로 갈지
모르고 형식도 바뀐다. `/decision/state` · `/control/cmd` · `/decision/target` · `/perception/pose`
넷이면 상태 전이 · 제동 · 갭 목표 · 속도 · 경로 이탈을 다 볼 수 있다.

시나리오마다 세 가지를 적는다 — **무엇을 놓는가 · 무엇을 보는가 · 무엇이면 통과인가.**
통과 기준을 코드에 적어 두면 "되는 것 같다" 가 "된다/안 된다" 가 된다.

DDS — 고정 ParticipantIndex 는 스택이 쓴다. 이 도구는 auto 로 띄운다.

    CYCLONEDDS_URI=file:///tmp/dds_auto.xml RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
      python3 drive_scenarios.py --all
"""
import argparse
import contextlib
import importlib.util
import math
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.normpath(os.path.join(HERE, '..', '..'))
MORAI_SCRIPTS = os.path.join(REPO, 'ros2', 'eagleeye_morai_io', 'scripts')
FAKE_AI = os.path.join(REPO, 'ros2', 'eagleeye_decision', 'scripts', 'fake_anomaly.py')

# 지금 떠 있는 스택의 맵 · 시작 링크 — 스택 기동 스크립트가 /root/current_stack 에 적고 demo.sh 가 읽어 넘긴다.
# 컷 도구가 스택과 다른 코스로 경로를 만들면 엉뚱한 자리에 배우를 놓는다.
DEFAULT_MAP = os.environ.get('EAGLEEYE_MAP') or 'R_KR_PG_KIAPI'
# MGeo 폴더는 비워 둔다 — `eagleeye_common.route` 가 노드와 **같은 순서**로 찾게 한다.
# 여기서 경로를 박으면 노드가 보는 맵과 갈라질 수 있고, 그러면 자차가 안 가는 자리에 차를 놓는다.
DEFAULT_MGEO = None


# ── spawn_lead.py 재사용 ────────────────────────────────────
#
# 액터를 놓고 모는 gRPC 절차는 이미 거기 있다(스폰 뒤 목록 차이로 id 를 알아내는 것 · 기어 P ·
# 속도 상한 · 조향 교란). 옮겨 적으면 둘이 갈라지므로 파일을 그대로 불러 쓴다.
def _spawn_lead():
    path = os.path.join(MORAI_SCRIPTS, 'spawn_lead.py')
    spec = importlib.util.spec_from_file_location('spawn_lead', path)
    mod = importlib.util.module_from_spec(spec)
    sys.path.insert(0, MORAI_SCRIPTS)
    spec.loader.exec_module(mod)
    return mod


@contextlib.contextmanager
def fake_ai(score, codes):
    """관찰 동안만 가짜 AI 점수를 낸다 — **추적을 실제로 열어 보는 스위치**.

    운영 기본값 α 0.8 에서 `final = 0.8·룰 + 0.2·100·점수` 다. 점수가 0 이면 REPORT(65)를
    열려고 룰이 81 을 10 s 버텨야 한다 — 가벼운 사행으로는 안 된다(2026-09-25 실측: 관찰
    11 s · 추적 0 s). 점수를 주면 룰에 요구되는 값이 그만큼 내려간다 — 얼마로 내려가는지
    실행할 때 찍는다.

    AI 팀 노드가 오면 이 스위치를 안 켜면 된다. 판단 노드는 한 줄도 바뀌지 않는다.
    """
    if not score:
        yield None
        return
    need = (65.0 - (1.0 - 0.8) * 100.0 * score) / 0.8
    print(f'    가짜 AI — 점수 {score:g} · 근거 {codes} (이러면 룰 {need:.0f} 부터 REPORT)')
    proc = subprocess.Popen([sys.executable, FAKE_AI, '--score', str(score), '--codes', codes],
                            stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
    try:
        yield proc
    finally:
        proc.terminate()
        with contextlib.suppress(subprocess.TimeoutExpired):
            proc.wait(timeout=5)


class World:
    """시뮬레이터 쪽 준비 — NPC 배치 · 주행 · 교란 · 정리."""

    def __init__(self, args):
        self.a = args
        self.sl = _spawn_lead()
        self.channel, self.actor = self.sl._stub(args.endpoint)
        self.placed = []
        self.points = None          # 순찰 경로 — 앞뒤를 재는 자
        self.route_chain = []       # 그 경로의 링크 목록 — 칼치기를 우리 도로 안에서만 짜는 데 쓴다
        self.lead = None            # 이번 판에 놓은 차 id
        self.speed_mps = 20.0       # 자차 속도 어림 — wait_moving 이 잰다
        self.lag_s = 2.6            # 자세를 읽고 차가 실제 생기기까지 — put · learn_lag 가 잰다
        self.want_m = None          # 이번 판이 노린 갭 (m)
        self._hints = {}            # 경로 탐색 hint — 자차 · 앞차를 따로 이어 간다

    def clear(self):
        gone = [v for v in self.sl._states(self.actor)
                if v != self.a.vehicle and self.sl._destroy(self.actor, v)]
        self.placed, self.lead, self._swerve = [], None, None
        self._hints.pop('lead', None)
        return gone

    def reset_lane(self, node, timeout_s=45.0):
        """경로 차로로 되돌려 **출발선을 맞춘다**.

        차로 상태는 판을 넘어 남는다. 2026-09-25 실측에서 추종 판의 추월이 자차를 왼쪽
        차로에 두고 끝났고, 다음 차선변경 판의 'left' 요청이 `요청 left 무시 — 지금 옆 차로`
        로 버려졌다. 판마다 같은 자리에서 시작해야 결과를 견줄 수 있다.
        """
        if self.points is None:
            return True
        # DDS 발견이 끝나기 전에 보내면 아무도 못 받는다 — 제어 노드가 붙을 때까지 기다린다.
        wait = time.monotonic() + 5.0
        while node.lane_pub.get_subscription_count() == 0 and time.monotonic() < wait:
            time.sleep(0.1)
        # **되풀이해서 보낸다.** 차선 변경이 KEEP 이 아닌 동안 온 요청은 버려지고, 받아들여진
        # 뒤에도 방향지시등 30 m 를 달린 다음에야 옮기기 시작한다 — 한 번만 보내고 25 s 를
        # 기다리면 아슬아슬하게 모자란다(2026-09-25 실측).
        # **앞 판이 남긴 차선 변경부터 취소한다.** 급제동 판에서 비켜 가려고 켜 둔 차선 변경이 대기로 남아,
        # 다음 판에서 요청도 안 했는데 혼자 옮기기 시작했다(2026-09-25). 경로 차로에 있어도 대기 중일 수 있다.
        node.lane_pub.publish(node.String(data='cancel'))
        time.sleep(0.3)
        end, last = time.monotonic() + timeout_s, 0.0
        while time.monotonic() < end:
            pose = self.ego()
            if pose and (self.off_route_m(pose[0], pose[1]) or 0.0) < 1.5:
                node.lane_pub.publish(node.String(data='cancel'))
                return True
            if time.monotonic() - last > 5.0:
                last = time.monotonic()
                node.lane_pub.publish(node.String(data='return'))
            time.sleep(0.5)
        pose = self.ego()
        off = self.off_route_m(pose[0], pose[1]) if pose else None
        print(f'  !! 경로 차로로 안 돌아온다 — 지금 옆 {off:.1f} m' if off is not None else
              '  !! 경로 차로 복귀를 확인하지 못했다')
        return False

    def wait_cruising(self, timeout_s=60.0, min_mps=12.0):
        """**순항 속도까지** 올라오길 기다린다 — 촬영은 같은 출발선에서 시작해야 한다.

        `wait_moving` 은 1 s 에 3 m 만 움직여도 통과다. 앞 컷이 급제동으로 끝났으면 그
        감속 꼬리를 '달린다' 로 읽는다(2026-09-25 실측 — 220 m 앞에 사람을 세웠는데 3 s 에
        자차가 서 있었다). 여기서는 **직접 잰다** — wait_moving 에 기대면 그 안의 창과
        여기 창이 어긋나 20 m/s 인데도 실패로 읽는다.
        """
        end = time.monotonic() + timeout_s
        while time.monotonic() < end:
            a, t0 = self.ego(), time.monotonic()
            time.sleep(1.0)
            b, t1 = self.ego(), time.monotonic()
            if a and b:
                self.speed_mps = math.dist(a[:2], b[:2]) / max(t1 - t0, 1e-3)
                if self.speed_mps >= min_mps:
                    return True
        print(f'  !! 순항 속도({min_mps:g} m/s)까지 안 올라온다 — 지금 {self.speed_mps:.1f} m/s')
        return False

    def wait_moving(self, timeout_s=40.0):
        """자차가 굴러가기 시작할 때까지 기다린다.

        선 채로 시작한 판은 아무것도 재지 못한다 — 앞차를 놓아도 자차가 다가가질 않으니
        '잘 섰다' 로 읽힌다. 한 판을 시작하기 전에 **같은 출발선**에 세운다.
        """
        end = time.monotonic() + timeout_s
        while time.monotonic() < end:
            a, t0 = self.ego(), time.monotonic()
            time.sleep(1.0)
            b, t1 = self.ego(), time.monotonic()
            if a and b and math.dist(a[:2], b[:2]) > 3.0:
                self.speed_mps = math.dist(a[:2], b[:2]) / max(t1 - t0, 1e-3)
                return True
        return False

    def actor_xy(self, vid):
        return self.sl._states(self.actor).get(vid)

    def _nearest(self, who, x, y):
        """경로 위 (인덱스, 중심에서 벗어난 거리 m).

        **hint 를 이어 줘야 한다.** `nearest_offset` 은 hint 둘레 450 점(≈225 m)만 보고,
        거기서 20 m 안에 점이 있으면 전역 재탐색을 하지 않는다. hint 0 으로 부르면 3691 m
        코스의 한 조각만 보게 되어, 2026-09-25 에 차선 변경 횡변위가 19.1 m 로 나왔다 —
        제어 노드가 같은 순간 이탈 0.1 m 를 찍고 있었다.
        """
        if self.points is None:
            return None, None
        from eagleeye_common.route import nearest_offset
        if who not in self._hints:
            # 첫 잠금은 **경로 전체**를 본다. hint 0 으로 시작하면 그 창 안에서 20 m 안쪽에
            # 아무 점이나 걸리는 순간 전역 재탐색이 안 돌아 엉뚱한 곳에 박힌다.
            i = min(range(len(self.points)),
                    key=lambda k: (self.points[k][0] - x) ** 2 + (self.points[k][1] - y) ** 2)
            self._hints[who] = i
        i, d = nearest_offset(self.points, x, y, hint=self._hints[who], closed=True)
        self._hints[who] = i
        return i, d

    def off_route_m(self, x, y, who='ego'):
        """순찰 경로 중심에서 벗어난 거리 (m) — 차로를 옮기면 이게 커진다.

        `who` 를 꼭 나눠 준다. 앞차 좌표를 'ego' 로 물으면 **자차의 탐색 hint 가 앞차 쪽으로
        끌려가** 다음 자차 측정이 엉뚱해진다(2026-09-25).
        """
        return self._nearest(who, x, y)[1]

    def along(self, who, x, y):
        """경로 위 몇 번째 점인가 — 앞뒤를 재는 좌표."""
        return self._nearest(who, x, y)[0]

    def ahead_gap_m(self, ego_xy, lead_xy, spacing=0.5):
        """자차 기준 앞이면 +, 뒤면 − (m). 경로가 닫혀 있으므로 반 바퀴로 접는다."""
        ei, li = self.along('ego', *ego_xy), self.along('lead', *lead_xy)
        if ei is None or li is None:
            return None
        n = len(self.points)
        d = (li - ei) % n
        if d > n / 2:
            d -= n
        return d * spacing

    def ego(self):
        return self.sl._ego_pose(self.actor, self.a.vehicle)

    def route(self, pose):
        ns = argparse.Namespace(map_name=self.a.map_name, mgeo_dir=self.a.mgeo_dir, start_link='')
        return self.sl._route_points(ns, pose)

    def plan(self):
        """순찰 경로를 **한 번만** 만든다.

        `plan_route` 는 MGeo 를 파싱한다 — 수 초 걸린다. 판마다 새로 만들면 그 사이 자차가
        21 m/s 로 40 m 넘게 지나가, '앞 45 m' 로 놓은 차가 코앞에 생긴다. 2026-09-25 에
        이동 0 m · 최근접 4.8 m 로 드러났다. 코스는 닫힌 한 바퀴라 한 번 만들면 계속 쓴다.
        """
        if self.points is None:
            pose = self.ego()
            if pose is not None:
                from eagleeye_common.route import plan_route
                planned = plan_route(self.a.map_name, self.a.mgeo_dir,
                                     start_link=os.environ.get('EAGLEEYE_START_LINK', ''),
                                     pose=(pose[0], pose[1], pose[2]))
                if planned is not None:
                    self.points, self.route_chain = planned[0], list(planned[1]['chain'])
                    self.route_info = planned[1]
        return self.points

    def put(self, ahead_m, drive=False, limit_kmh=0.0, goal_m=1500.0, swerve=0.0,
            swerve_sec=1.5, swerve_every=5.0, swerve_count=0, offset_m=0.0, start_kmh=0.0):
        """경로 위 `ahead_m` 앞에 차를 놓는다. drive=False 면 기어 P 로 세워 둔다."""
        points = self.plan()
        if points is None:
            return None
        # **달리는 차 앞에 놓는 것은 움직이는 과녁이다.** 자세를 읽고 gRPC 로 차가 실제
        # 생기기까지 1.5 s 쯤 걸리고, 그동안 자차는 21 m/s 로 30 m 넘게 간다. 그만큼 더 앞에
        # 놓는다 — 지연은 지난 판에서 잰 값을 쓰고, 이번 판에서 다시 잰다.
        a, ta = self.ego(), time.monotonic()
        time.sleep(0.4)
        t0 = time.monotonic()
        pose = self.ego()                 # 경로를 만든 뒤에 **다시** 읽는다 — 그 사이 움직였다
        if pose is None:
            return None
        if a is not None:                 # 지금 속도로 다시 잰다 — 앞 판이 세워 놓았을 수 있다
            self.speed_mps = math.dist(a[:2], pose[:2]) / max(t0 - ta, 1e-3)
        lead_m = ahead_m + self.speed_mps * self.lag_s
        x, y, heading = self.sl._point_ahead(points, pose, lead_m)
        if offset_m:            # 경로 옆으로 비켜 세운다 — 진행 방향 왼쪽이 + (차로를 반만 막기)
            rad = math.radians(heading)
            x, y = x - math.sin(rad) * offset_m, y + math.cos(rad) * offset_m
        vid = self.sl._spawn(self.actor, self.a.lead_id, x, y, heading, z=pose[3], speed_kmh=start_kmh)
        if vid is None:
            return None
        self.want_m, self._t0 = ahead_m, t0
        print(f'    앞차 자리 — 목표 {ahead_m:g} m · 지연 보정 +{lead_m - ahead_m:.0f} m'
              f' (자차 {self.speed_mps:.0f} m/s × {self.lag_s:.1f} s)')
        self.placed.append(vid)
        self.lead = vid
        self.sl._enable(self.actor, vid, 'SetPause', False)
        self.sl._enable(self.actor, vid, 'SetPhysics', True)
        if drive:
            gx, gy, _ = self.sl._point_ahead(points, pose, ahead_m + goal_m)
            self.sl._drive(self.actor, vid, (gx, gy), limit_kmh)
        else:
            self.sl._enable(self.actor, vid, 'SetAI', False)
            self._park(vid)
        self._swerve = (vid, swerve, swerve_sec, swerve_every, swerve_count) if swerve > 0 else None
        self.lag_s = max(0.3, min(6.0, time.monotonic() - self._t0))
        return vid

    def learn_lag(self, first_gap_m):
        """실제로 잡힌 첫 갭으로 지연 어림을 고친다 — 다음 판이 더 정확해진다."""
        if self.want_m is None or first_gap_m is None or self.speed_mps <= 1.0:
            return
        miss = self.want_m - first_gap_m          # 양수면 너무 가깝게 놓았다
        self.lag_s = max(0.3, min(6.0, self.lag_s + miss / self.speed_mps))

    def _park(self, vid):
        """기어 P. D 로 두면 크리핑으로 굴러가 '세워 둔 차' 가 아니게 된다(spawn_lead 실측)."""
        from morai.actor import actor_set_pb2
        try:
            self.actor.SetVehicleGear(actor_set_pb2.VehicleGear(
                actor_info=self.sl._actor(vid), gear=self.sl.GEAR_P), timeout=10.0)
        except Exception:                                       # noqa: BLE001
            pass

    def path_offset(self, vid, value_m):
        """NPC 를 제 경로에서 옆으로 `value_m` 만큼 민다 — **차선 변경을 확실히 만든다**.

        `--swerve`(조향 교란)는 흔들리는 폭이 들쭉날쭉해서, 0.7 이면 룰이 안 걸리고 2.5 면
        두 차로 밖으로 날아간다(2026-09-24 실측). 이쪽은 값을 그대로 지키므로 「옆 차로로
        옮겼다」를 정확히 만들 수 있다.

        `PATH_OFFSET_TYPE_FIX = 1` — 생성된 모듈의 최상위 속성으로 안 나와 숫자로 준다.
        """
        from morai.actor import actor_set_pb2 as s

        try:
            self.actor.SetVehiclePathOffset(s.VehiclePathOffset(
                actor_info=self.sl._actor(vid), value=float(value_m),
                lat_bias_mode=1), timeout=10.0)
            return True
        except Exception as exc:                                # noqa: BLE001
            print(f'  경로 오프셋 실패 — {type(exc).__name__}: {str(exc)[:100]}')
            return False

    def weave_tick(self, now, state):
        """앞차에게 **옆 차로 목적지**를 번갈아 준다 — 도로 위에서 차로를 옮기게 한다.

        조향 교란(`--swerve`)은 폭을 못 지킨다. 0.7 이면 룰이 거의 안 걸리고, 0.9 면
        도로 밖 20 m 로 날아가 버린다(2026-09-25 실측 — 날아간 뒤로는 관찰할 대상이 없다).
        `SetVehiclePathOffset` 은 이 빌드에서 안 먹었다.

        목적지를 주면 **내장 AI 가 알아서 도로를 따라** 그쪽으로 간다 — 차로를 넘되 도로는
        안 벗어난다. 좌 · 우를 번갈아 주면 차로를 왔다 갔다 한다.
        """
        plan = getattr(self, '_weave', None)
        if not plan or self.points is None:
            return
        vid, amp, every, _ = plan          # 속도 상한은 처음 한 번만 — 다시 주면 그때마다 찍는다
        if now - state.get('at', 0.0) < every:
            return
        xy = self.actor_xy(vid)
        if xy is None:
            return
        state['at'] = now
        state['n'] = state.get('n', 0) + 1
        i = self.along('lead', *xy)
        n = len(self.points)
        ahead = self.points[(i + 400) % n]              # 0.5 m 간격 · 200 m 앞
        nxt = self.points[(i + 404) % n]
        rad = math.atan2(nxt[1] - ahead[1], nxt[0] - ahead[0])
        side = amp if state['n'] % 2 else -amp
        gx = ahead[0] - math.sin(rad) * side
        gy = ahead[1] + math.cos(rad) * side
        self.sl._drive(self.actor, vid, (gx, gy), 0.0)
        print(f"    ⇠ 앞차에게 {'왼쪽' if side > 0 else '오른쪽'} 차로 목적지를 줬다 "
              f"({state['n']}번째)")

    def cruise(self, vid, ratio):
        """NPC 속도를 링크 제한속도 × `ratio`% 로 — **이 빌드에서 먹는 유일한 속도 수단이다.**

        `SetVehicleDynamicsSpeedLimit` · 크루즈 CONSTANT 는 안 먹었다(30 · 70 을 줘도 둘 다
        16.5 m/s). LINK 방식은 먹는다 — 150 을 주니 216 km/h 까지 갔다(2026-09-25 실측).
        """
        from morai.actor import actor_set_pb2 as s

        try:
            self.actor.SetVehicleEgoCruise(s.EgoCruiseControl(
                actor_info=self.sl._actor(vid), cruise_on=True, cruise_type=1,
                link_speed_ratio=int(ratio), constant_velocity=0.0), timeout=10.0)
        except Exception as exc:                                # noqa: BLE001
            print(f'  크루즈 실패 — {type(exc).__name__}: {str(exc)[:80]}')
            return False
        # **자차 제어권을 되돌린다.** 이 명령은 자차까지 CRUISE(6)로 바꿔, 우리 스로틀을 무시하고
        # 링크 제한 × 비율에 묶는다(2026-09-25 — 스로틀 1.0 인데 9 m/s). KEYBOARD 를 거쳐 AUTO 로.
        for mode in (1, 3):
            try:
                self.actor.SetVehicleControlMode(s.VehicleControlModeParam(
                    actor_info=self.sl._actor(self.a.vehicle), mode=mode), timeout=10.0)
            except Exception:                                   # noqa: BLE001
                pass
        return True

    def _lane_tables(self):
        """차로 표를 한 번만 만든다 — 차로 색인 · 링크 표 · (경로 링크와 그 옆 차로 링크 → (경로 안 순번, 차로 번호))."""
        import json
        from eagleeye_common.lane_index import LaneIndex
        from eagleeye_common.route import MGEO

        if getattr(self, '_lanes', None) is not None:
            return
        folder = os.path.join(self.a.mgeo_dir or MGEO, self.a.map_name)
        self._lanes = LaneIndex(folder)
        with open(os.path.join(folder, 'link_set.json'), encoding='utf-8') as f:
            self._links = {l['idx']: l for l in json.load(f)}
        self._where = {}
        for i, l in enumerate(self.route_chain):
            self._where[l] = (i, 0)
            for name, sign in (('left', 1), ('right', -1)):
                n = self._links.get(l, {}).get(f'{name}_lane_change_dst_link_idx')
                if n and n in self._links:
                    self._where.setdefault(n, (i, sign))

    def hop_lane(self, vid, side):
        """NPC 를 **우리 도로의 옆 차로로** 칼치기시킨다. 옮긴 차로 번호(+1 왼쪽 · 0 경로 · -1 오른쪽) 또는 None.

        경로 오프셋 · 옆으로 비킨 목적지 · 조향 교란은 안 되거나 폭을 못 지켰다. 경로를 링크로 주면
        1~2 초 만에 옆 3.5 m 로 옮긴다(2026-09-25 실측).

        **옆 차로 링크를 우리 경로를 따라 이어 붙인다.** 옆 차로로 옮긴 링크에서 '가장 긴 후속' 을
        따라가면 갈림길에서 다른 도로로 빠져, 앞차가 옆 17 m 로 나가고 자차도 따라 나갔다(같은 날).
        경로의 링크마다 그 옆 차로 링크를 대응시키면 도로를 벗어나지 않는다.
        """
        from morai.actor import actor_set_pb2 as s
        from morai.common import resource_identifier_pb2 as rid
        from morai.map import link_info_pb2

        if not self.route_chain:
            return None
        self._lane_tables()
        try:
            got = self.actor.GetActorState(self.sl._actor(vid), timeout=5.0)
        except Exception:                                       # noqa: BLE001
            return None
        loc, rot = got.transform.location, got.transform.rotation
        cands = self._lanes.candidates(loc.x, loc.y, math.radians(rot.z))
        where = next((self._where[c.link] for c in cands if c.link in self._where), None)
        if where is None:
            return None
        i, lane = where
        want = lane + (1 if side == 'left' else -1)
        if want not in (-1, 0, 1):
            return None

        def at(j):
            l = self.route_chain[j % len(self.route_chain)]
            if want == 0:
                return l
            return self._links.get(l, {}).get(('left' if want > 0 else 'right') + '_lane_change_dst_link_idx')

        first = at(i)
        if not first or first not in self._links:
            return None
        # 옮긴 차로 링크에서 앞으로 이어 붙이되, **우리 도로(경로 차로 · 좌우 옆 차로)를 벗어나는 링크에서
        # 끊는다.** 경로 차로 링크마다 옆 차로를 대응시키는 방식은 옆 차로가 없는 링크에서 경로가 한 링크로
        # 끝나 앞차가 옮기지 않았다(2026-09-25). 가장 긴 후속만 따라가면 갈림길에서 다른 도로로 빠졌다.
        if getattr(self, '_linkmap', None) is None:
            from eagleeye_common.route import LinkMap
            self._linkmap = LinkMap(self.a.map_name, self.a.mgeo_dir or None)
        chain = []
        for l in self._linkmap.chain_forward(first, max_links=20):
            if l not in self._where:
                break
            chain.append(l)
        if len(chain) < 3:                  # 너무 짧으면 경로 끝에서 앞차가 선다 — 경로 차로 링크로 잇는다
            chain += [self.route_chain[(i + k) % len(self.route_chain)] for k in range(1, 8)]
        # **내장 AI 는 새 경로를 다음 링크 경계에서야 받는다**(2026-09-26 KIAPI 실측 — 42 m 링크에서는 1.5 s 만에
        # 옮겼고, 902 m 링크 A219AR140003 안에서는 첫 웨이포인트를 지금 자리 앞으로 줘도 여섯 번 다 무시).
        # 원하는 순간에 칼치기해야 하면 demo_cuts.LeadDriver(우리가 모는 두 번째 Ego)를 쓴다.
        try:
            self.actor.SetVehicleRoute(s.VehicleRoute(
                actor_info=self.sl._actor(vid), decision_range=5.0,
                links=[link_info_pb2.LinkInfo(id=rid.ResourceIdentifier(value=l), waypoint_idx=0)
                       for l in chain]), timeout=10.0)
        except Exception as exc:                                # noqa: BLE001
            print(f'  경로 지정 실패 — {type(exc).__name__}: {str(exc)[:80]}')
            return None
        return want

    def swerve_tick(self, now, state):
        """교란을 시간에 맞춰 넣는다 — 관찰 루프가 매 틱 부른다. state 는 호출자가 들고 있는 dict."""
        if not getattr(self, '_swerve', None):
            return
        vid, mag, sec, every, count = self._swerve
        if state.get('n', 0) >= count:
            return
        if now - state.get('at', 0.0) < every:
            return
        state['at'] = now
        state['n'] = state.get('n', 0) + 1
        # **좌우를 번갈아 민다.** 같은 쪽으로만 밀면 한 번 밀린 만큼이 쌓여 도로를 벗어난다
        # (2026-09-25 실측 — 0.85 로 7 m, 0.9 로 20 m). 번갈아 밀면 제자리로 돌아오면서
        # 차선을 넘나든다 — 그게 우리가 보려는 사행이다.
        self.sl._disturb(self.actor, vid, mag if state['n'] % 2 else -mag, sec)


# ── 관찰 ────────────────────────────────────────────────────
STATE_NAMES = {0: 'PATROL', 1: 'OBSERVE', 2: 'REPORT', 3: 'TRACKING',
               4: 'HANDOVER', 5: 'RETURN', 6: 'ABORT'}
MODE_NAMES = {0: 'PATROL', 1: 'FOLLOW', 2: 'HOLD', 3: 'RETURN'}


class Watch:
    """토픽 넷을 지켜보며 한 판의 기록을 모은다."""

    def __init__(self, node_cls, rclpy, msgs, qos):
        self.states = []            # (t, state, target, risk)
        self.modes = []             # (t, mode, target, desired_gap)
        self.cmds = []              # (t, throttle, brake, steer, signal)
        self.poses = []             # (t, x, y, v)
        self.leads = []             # (t, 앞뒤 갭 m(+앞/−뒤), 직선거리 m) — gRPC 로 0.5 s 마다
        self.lane_reqs = []         # (t, 요청 문자열)
        self.lats = []              # 경로 중심에서 벗어난 거리 (m) — 차로 옮기기를 본다
        self.seen_states = set()
        self.aborts = []
        self.node = node_cls(self, rclpy, msgs, qos)

    def on_state(self, m):
        t = time.monotonic()
        self.states.append((t, m.state, m.target_id, m.risk_score))
        self.seen_states.add(m.state)
        if m.state == 6 and (not self.aborts or self.aborts[-1] != m.abort_reason):
            self.aborts.append(m.abort_reason)

    def on_mode(self, m):
        self.modes.append((time.monotonic(), m.mode, m.target_id, m.desired_gap))

    def on_cmd(self, m):
        self.cmds.append((time.monotonic(), m.throttle, m.brake, m.steering, m.turn_signal))

    def on_lane(self, m):
        self.lane_reqs.append((time.monotonic(), m.data))

    def on_pose(self, m):
        p = m.pose.pose.position
        self.poses.append((time.monotonic(), p.x, p.y, m.twist.twist.linear.x))

    # ── 물음에 답하는 것들 ──
    def ever(self, *names):
        want = {k for k, v in STATE_NAMES.items() if v in names}
        return bool(self.seen_states & want)

    def secs_in(self, *names):
        want = {k for k, v in STATE_NAMES.items() if v in names}
        out = 0.0
        for i in range(1, len(self.states)):
            if self.states[i - 1][1] in want:
                out += self.states[i][0] - self.states[i - 1][0]
        return out

    def max_brake(self):
        return max((c[2] for c in self.cmds), default=0.0)

    def speeds(self):
        return [p[3] for p in self.poses]

    def distance(self):
        d = 0.0
        for i in range(1, len(self.poses)):
            d += math.dist(self.poses[i][1:3], self.poses[i - 1][1:3])
        return d

    def signals(self):
        return {c[4] for c in self.cmds}

    def stuck_sec(self):
        """가장 길게 **선 채로** 있던 시간 (s).

        세우는 것과 **갇히는 것**은 다르다. 2026-09-25 실측에서 자차가 `앞지르는 중 ·
        차선 옮기는 중 +0.0 m · brk 1.00 · v 0.00` 으로 14 s 넘게 갇혔다 — 앞차를 치우자
        풀렸다. 최저 속도만 보면 이걸 '잘 섰다' 로 읽는다.
        """
        worst = run = 0.0
        for i in range(1, len(self.poses)):
            if self.poses[i][3] < 0.5:
                run += self.poses[i][0] - self.poses[i - 1][0]
                worst = max(worst, run)
            else:
                run = 0.0
        return worst

    def state_flips(self):
        return sum(1 for i in range(1, len(self.states))
                   if self.states[i][1] != self.states[i - 1][1])

    def follow_gaps(self):
        return [m[3] for m in self.modes if m[1] == 1 and m[3] > 0]

    def closest_to_lead(self):
        """앞차에 가장 가까웠던 직선거리 — 1 m 아래면 스친 것이다."""
        return min((g[2] for g in self.leads), default=None)

    def passed_lead(self):
        """앞에 있던 차가 뒤로 갔는가 — **추월이 끝났는가**."""
        gaps = [g[1] for g in self.leads if g[1] is not None]
        if not gaps:
            return False, '앞차 위치 표본 없음'
        was_ahead = any(g > 3.0 for g in gaps)
        now_behind = any(g < -3.0 for g in gaps[len(gaps) // 3:])
        return (was_ahead and now_behind,
                f'앞뒤 갭 {gaps[0]:+.0f} → {gaps[-1]:+.0f} m (최소 {min(gaps):+.0f})')


def _make_node(rclpy, msgs, qos):
    from rclpy.node import Node

    class Probe(Node):
        def __init__(self, watch, _rclpy, _msgs, _qos):
            super().__init__('drive_scenarios')
            PatrolState, ControlCmd, FollowTarget, Odometry, String = _msgs
            self.create_subscription(PatrolState, '/decision/state', watch.on_state, _qos['state'])
            self.create_subscription(FollowTarget, '/decision/target', watch.on_mode, _qos['follow'])
            self.create_subscription(ControlCmd, '/control/cmd', watch.on_cmd, _qos['cmd'])
            self.create_subscription(Odometry, '/perception/pose', watch.on_pose, _qos['pose'])
            self.create_subscription(String, '/control/lane_change_request', watch.on_lane,
                                     _qos['lane'])
            # 차선변경 시나리오에서 판단 노드가 내는 것과 **같은 요청**을 직접 넣는다.
            self.String = String
            self.lane_pub = self.create_publisher(String, '/control/lane_change_request',
                                                  _qos['lane'])
    return Probe


# ── 시나리오 ────────────────────────────────────────────────
#
# 각각 (준비, 판정)이다. 준비는 World 를 받아 세계를 만들고 **한 줄 설명**을 돌려준다.
# 주행 중에 무언가를 넣어야 하면 `(설명, inject)` 를 돌려준다 — inject(node, 흐른 시간)는
# 매 틱 불린다.
#
# 판정은 Watch 를 받아 `(항목, 통과, 근거)` 목록을 낸다. **통과 기준을 코드에 적어 두면**
# "되는 것 같다" 가 "된다 / 안 된다" 가 된다.
SAFE_CLEARANCE_M = 2.0          # 앞차와 이보다 가까웠으면 스친 것으로 본다


def _no_abort(w):
    return ('ABORT 없음', not w.aborts, '' if not w.aborts else w.aborts[-1][:60])


def _not_stuck(w, limit_s=20.0):
    stuck = w.stuck_sec()
    return (f'{limit_s:g} s 넘게 갇히지 않는다', stuck < limit_s, f'가장 길게 선 시간 {stuck:.0f} s')


def _no_hit(w):
    near = w.closest_to_lead()
    if near is None:
        return ('앞차를 안 박는다', True, '앞차 없음')
    return ('앞차를 안 박는다', near > SAFE_CLEARANCE_M, f'최근접 {near:.1f} m')


def _patrol(world, a):
    world.clear()
    return '아무것도 안 놓는다 — 순찰만 본다'


def _check_patrol(w):
    sp = w.speeds()
    fast = sum(1 for v in sp if v > 10.0)
    return [_no_abort(w),
            ('달린다', bool(sp) and fast > len(sp) * 0.5, f'10 m/s 넘은 표본 {fast}/{len(sp)}'),
            ('주행 거리 200 m 이상', w.distance() > 200.0, f'{w.distance():.0f} m')]


def _lead_stop_near(world, a):
    world.clear()
    vid = world.put(ahead_m=45.0, drive=False)
    return f'앞 45 m 에 **정차한** 차 (id {vid}) — 돌아갈 틈이 없다. 세워야 한다'


def _check_brake(w):
    sp = w.speeds()
    return [_no_hit(w),
            ('크게 줄인다', bool(sp) and min(sp) < 5.0, f'최저 {min(sp):.1f} m/s' if sp else '표본 없음'),
            ('제동을 쓴다', w.max_brake() > 0.3, f'최대 brk {w.max_brake():.2f}'),
            _not_stuck(w, 25.0), _no_abort(w)]


def _lead_stop_far(world, a):
    world.clear()
    vid = world.put(ahead_m=95.0, drive=False)
    return f'앞 95 m 에 **정차한** 차 (id {vid}) — 돌아갈 틈이 있다. 비켜 가야 한다'


def _check_avoid(w):
    passed, detail = w.passed_lead()
    return [_no_hit(w),
            ('비켜 지나간다', passed, detail),
            _not_stuck(w),
            ('선 채로 끝나지 않는다', bool(w.speeds()) and max(w.speeds()) > 8.0,
             f'최고 {max(w.speeds()):.1f} m/s' if w.speeds() else '표본 없음'),
            _no_abort(w)]


def _lead_follow(world, a):
    """**거리 유지(ACC)** 를 본다.

    앞차를 느리게 두면 **추월이 걸려** 거리 유지를 못 본다. 2026-09-25 실측 — 40 km/h 도,
    65 km/h 도 앞질렀다(앞뒤 갭 −1548 m). 목표 속도가 80 km/h 라 15 km/h 차이로도 추월
    조건을 넘는다. 78 km/h 로 둔다 — 따라붙되 추월은 안 거는 자리다.

    판단의 FOLLOW 모드는 **피의차량 추종**이라 보통 차에는 안 걸린다. 그건 추적 판이 본다.
    """
    world.clear()
    vid = world.put(ahead_m=60.0, drive=True, limit_kmh=78.0, goal_m=3000.0)
    return f'앞 60 m 에 78 km/h 로 가는 차 (id {vid}) — 뒤에서 거리를 지키는지'


def _check_follow(w):
    behind = [g[1] for g in w.leads if g[1] is not None]
    kept = [g for g in behind if 5.0 < g < 60.0]
    n_follow = sum(1 for m in w.modes if m[1] == 1)
    return [('뒤에 붙어 간다', bool(behind) and len(kept) > len(behind) * 0.4,
             f'앞차가 앞 5~60 m 인 표본 {len(kept)}/{len(behind)}'),
            ('앞지르지 않는다', not behind or min(behind) > -5.0,
             f'앞뒤 갭 최소 {min(behind):+.0f} m' if behind else '표본 없음'),
            _no_hit(w), _not_stuck(w), _no_abort(w),
            ('(참고) 판단 FOLLOW', True, f'표본 {n_follow}/{len(w.modes)} — 피의차량에만 걸린다')]


def _lead_slow(world, a):
    world.clear()
    vid = world.put(ahead_m=45.0, drive=True, limit_kmh=22.0, goal_m=2500.0)
    return f'앞 45 m 에 **22 km/h** 로 느리게 가는 차 (id {vid}) — 추월하는지'


def _check_overtake(w):
    passed, detail = w.passed_lead()
    return [('앞질렀다', passed, detail),
            _no_hit(w), _not_stuck(w),
            ('선 채로 끝나지 않는다', bool(w.speeds()) and max(w.speeds()) > 8.0,
             f'최고 {max(w.speeds()):.1f} m/s' if w.speeds() else '표본 없음'),
            _no_abort(w)]


def _lane_change(world, a):
    """앞차 없이 **차선 변경만** 건다 — 제어의 차로 옮기기를 따로 본다.

    판단 노드가 대상을 따라갈 때 내는 것과 같은 요청(`std_msgs/String` 'left'/'right')을
    직접 넣는다. 앞차를 놓고 기다리면 추종 · 추월 · 회피가 섞여 무엇이 옮긴 것인지 모른다.
    """
    world.clear()
    world.plan()
    sent = {}

    def inject(node, elapsed):
        if elapsed > 5.0 and 'go' not in sent:
            sent['go'] = True
            node.lane_pub.publish(node.String(data=a.lane_side))
            print(f'    ⇠ 차선 변경 요청을 **직접** 넣었다 — {a.lane_side}')
        elif elapsed > 28.0 and 'back' not in sent:
            sent['back'] = True
            node.lane_pub.publish(node.String(data='return'))
            print('    ⇠ 복귀 요청을 넣었다 — return')

    return (f'앞차 없음 — {a.lane_side} 로 옮겼다가 return 으로 되돌린다', inject)


def _check_lane(w):
    lat = [x for x in w.lats if x is not None]
    peak = max(lat) if lat else 0.0
    back = lat[-1] if lat else 0.0
    return [('차로를 실제로 옮긴다', peak > 2.0, f'경로 중심에서 최대 {peak:.1f} m'),
            ('경로 차로로 되돌아온다', bool(lat) and back < 1.5, f'끝에서 {back:.1f} m'),
            ('선 채로 끝나지 않는다', bool(w.speeds()) and max(w.speeds()) > 8.0,
             f'최고 {max(w.speeds()):.1f} m/s' if w.speeds() else '표본 없음'),
            _no_abort(w)]


def _lead_swerve(world, a):
    world.clear()
    vid = world.put(ahead_m=45.0, drive=True, limit_kmh=40.0, goal_m=2500.0,
                    swerve=a.swerve, swerve_sec=1.5, swerve_every=6.0, swerve_count=30)
    return (f'앞 45 m 에 40 km/h 로 가며 **사행하는** 차 (id {vid} · 세기 {a.swerve:g}) — '
            '관찰 → 보고 → 추적으로 가는지')


def _check_track(w):
    return [('관찰(OBSERVE)에 들어간다', w.ever('OBSERVE'), f'{w.secs_in("OBSERVE"):.0f} s'),
            ('추적(TRACKING)까지 간다', w.ever('TRACKING'), f'{w.secs_in("TRACKING"):.0f} s'),
            _no_hit(w), _no_abort(w)]


def _mixed(world, a):
    world.clear()
    vid = world.put(ahead_m=60.0, drive=True, limit_kmh=26.0, goal_m=2500.0,
                    swerve=a.swerve, swerve_sec=1.5, swerve_every=7.0, swerve_count=30)
    return (f'느리게 가며 사행하는 차 (id {vid}) — 추종 · 추월 · 급제동 · 추적이 **한 판에서 '
            '서로 부딪치는지** 본다')


def _check_mixed(w):
    hard = sum(1 for c in w.cmds if c[2] > 0.9)
    return [_no_abort(w), _no_hit(w), _not_stuck(w),
            ('차가 끝까지 서 있지 않는다', w.distance() > 100.0, f'{w.distance():.0f} m'),
            ('급제동이 잦지 않다', not w.cmds or hard < len(w.cmds) * 0.2,
             f'brk>0.9 {hard}/{len(w.cmds)}'),
            ('상태가 널뛰지 않는다', w.state_flips() < 12, f'상태 전이 {w.state_flips()} 회')]


SCENARIOS = {
    '순찰':     (_patrol,          _check_patrol,    60, '아무도 없는 길을 도는가'),
    '급제동':   (_lead_stop_near,  _check_brake,     45, '정차한 차 앞에서 서는가 (AEB · ACC)'),
    '추종':     (_lead_follow,     _check_follow,    75, '앞차 뒤에 붙는가'),
    '차선변경': (_lane_change,     _check_lane,      45, '차로 옮기기가 되는가 (요청을 직접 넣는다)'),
    '추월':     (_lead_slow,       _check_overtake, 100, '느린 차를 앞지르는가'),
    '회피':     (_lead_stop_far,   _check_avoid,     70, '선 차를 비켜 가는가'),
    '추적':     (_lead_swerve,     _check_track,    120, '사행하는 차를 관찰 · 추적하는가'),
    '통합':     (_mixed,           _check_mixed,    120, '여럿이 겹칠 때 서로 부딪치는가'),
}


def run_one(name, world, args):
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from std_msgs.msg import String
    from eagleeye_msgs.msg import ControlCmd, FollowTarget, PatrolState

    setup, check, secs, why = SCENARIOS[name]
    secs = args.seconds or secs
    print(f'\n{"=" * 68}\n■ {name} — {why}')

    # 구독 QoS 는 발행 쪽과 맞춘다. 구독이 더 엄격하면 매칭이 안 되고, 증상은 **표본 0** 뿐이다.
    #   /decision/state   RELIABLE · TRANSIENT_LOCAL → VOLATILE 구독도 붙는다
    #   /decision/target  RELIABLE · VOLATILE
    #   /control/cmd      RELIABLE · VOLATILE
    #   /perception/pose  qos_profile_sensor_data (BEST_EFFORT)
    reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.VOLATILE)
    qos = {'state': reliable, 'follow': reliable, 'cmd': reliable, 'lane': reliable,
           'pose': qos_profile_sensor_data}
    msgs = (PatrolState, ControlCmd, FollowTarget, Odometry, String)
    watch = Watch(_make_node(rclpy, msgs, qos), rclpy, msgs, qos)

    # **세계는 노드를 띄운 뒤에 만든다.** 노드 생성도 1 s 넘게 걸리는데 그동안 자차는 20 m
    # 넘게 간다 — 먼저 놓으면 '앞 45 m' 가 관찰 시작 때 12 m 가 되어 있다(2026-09-25 실측).
    if not world.wait_moving():
        print('  !! 자차가 안 움직인다 — 순찰을 시작했는지, 시뮬이 KEYBOARD 모드가 아닌지 볼 것')
        watch.node.destroy_node()
        return False, []
    world.plan()
    world.reset_lane(watch.node)
    note = setup(world, args)
    note, inject = note if isinstance(note, tuple) else (note, None)
    print(f'  준비: {note}')
    print(f'  관찰: {secs:g} s')

    swerve_state, began = {}, time.monotonic()
    end = began + secs
    last_seen, last_poll, last_lane = None, 0.0, 0
    ai = fake_ai(args.fake_ai, args.ai_codes)
    with ai:
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(watch.node, timeout_sec=0.1)
            now = time.monotonic()
            world.swerve_tick(now, swerve_state)
            if inject is not None:
                inject(watch.node, now - began)
            if world.points is not None and watch.poses:
                watch.lats.append(world.off_route_m(*watch.poses[-1][1:3]))

            # 앞차 위치는 토픽에 없다 — gRPC 로 0.5 s 마다 묻는다. 이래야 '실제로 앞질렀는가' 와
            # '스쳤는가' 를 잰다. 자차 위치는 토픽의 것을 쓴다(인지가 보는 자리 = 제어가 쓰는 자리).
            if world.lead and watch.poses and now - last_poll > 0.5:
                last_poll = now
                xy = world.actor_xy(world.lead)
                if xy:
                    ego = watch.poses[-1][1:3]
                    watch.leads.append((now, world.ahead_gap_m(ego, xy), math.dist(ego, xy)))
                    if len(watch.leads) == 1:
                        world.learn_lag(watch.leads[0][2])

            if watch.states and watch.states[-1][1] != last_seen:
                last_seen = watch.states[-1][1]
                print(f'    → {STATE_NAMES.get(last_seen, last_seen)}'
                      + (f' #{watch.states[-1][2]}' if watch.states[-1][2] else ''))
            if len(watch.lane_reqs) != last_lane:
                last_lane = len(watch.lane_reqs)
                print(f'    ⇢ 차선 변경 요청 — {watch.lane_reqs[-1][1][:60]}')
    watch.node.destroy_node()

    rows = check(watch)
    near = watch.closest_to_lead()
    print(f'  표본: 상태 {len(watch.states)} · 지령 {len(watch.cmds)} · pose {len(watch.poses)}'
          f' · 앞차 {len(watch.leads)} · 이동 {watch.distance():.0f} m'
          + (f' · 앞차 {watch.leads[0][2]:.0f} → {watch.leads[-1][2]:.0f} m'
             f' (최근접 {near:.1f})' if watch.leads else ''))
    ok = True
    for label, passed, detail in rows:
        ok = ok and passed
        print(f'   {"통과" if passed else "실패"}  {label:<24} {detail}')
    return ok, rows


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument('name', nargs='?', help='시나리오 이름 (--list 로 목록)')
    p.add_argument('--list', action='store_true', help='시나리오 목록')
    p.add_argument('--all', action='store_true', help='전부 차례로')
    p.add_argument('--seconds', type=float, default=0.0, help='관찰 시간(초) — 비우면 시나리오 기본값')
    p.add_argument('--lane-side', dest='lane_side', default='left',
                   choices=('left', 'right'), help='차선변경 시나리오에서 넣을 방향')
    p.add_argument('--fake-ai', dest='fake_ai', type=float, default=0.0, metavar='점수',
                   help='관찰 동안 가짜 AI 점수를 낸다 (0~1). 추적 · 통합을 실제로 열어 본다')
    p.add_argument('--ai-codes', dest='ai_codes', default='SWERVE,LANE_CROSS',
                   help='가짜 AI 근거 코드')
    p.add_argument('--swerve', type=float, default=0.8, help='사행 교란 세기 (기본 0.8)')
    p.add_argument('--endpoint', default='127.0.0.1:7789')
    p.add_argument('--map', dest='map_name', default=DEFAULT_MAP)
    p.add_argument('--mgeo-dir', dest='mgeo_dir', default=DEFAULT_MGEO)
    p.add_argument('--vehicle', default='Ego')
    p.add_argument('--id', dest='lead_id', default='lead')
    p.add_argument('--keep', action='store_true', help='끝나고 NPC 를 치우지 않는다')
    args = p.parse_args()

    if args.list or (not args.name and not args.all):
        print('시나리오 — 스택이 떠 있는 상태에서 하나씩 돌린다\n')
        for k, (_, _, secs, why) in SCENARIOS.items():
            print(f'  {k:<8} {secs:>4.0f} s   {why}')
        print('\n  python3 drive_scenarios.py 추종')
        print('  python3 drive_scenarios.py --all')
        return 0

    names = list(SCENARIOS) if args.all else [args.name]
    bad = [n for n in names if n not in SCENARIOS]
    if bad:
        print(f'모르는 시나리오: {", ".join(bad)} — --list 로 확인할 것')
        return 2

    import rclpy
    rclpy.init()
    world = World(args)
    results = []
    try:
        for n in names:
            try:
                ok, _ = run_one(n, world, args)
            except Exception as exc:                            # noqa: BLE001
                print(f'   !! {n} 중단 — {type(exc).__name__}: {exc}'[:200])
                ok = False
            results.append((n, ok))
    finally:
        if not args.keep:
            gone = world.clear()
            print(f'\n정리 — {"치웠다 " + " · ".join(gone) if gone else "치울 차 없음"}')
        if rclpy.ok():
            rclpy.shutdown()

    print(f'\n{"=" * 68}\n총평')
    for n, ok in results:
        print(f'  {"통과" if ok else "실패"}  {n}')
    return 0 if all(ok for _, ok in results) else 1


if __name__ == '__main__':
    sys.exit(main())

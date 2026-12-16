# -*- coding: utf-8 -*-
"""시연 영상 촬영용 — 주행 종류를 **한 컷씩** 만든다.

`drive_scenarios.py` 가 통과/실패를 재는 물건이라면, 이것은 **카메라 앞에 상황을 만드는**
물건이다. 차이는 셋이다 —

  * **카운트다운이 있다.** 사건이 몇 초 뒤 일어나는지 알려 주고 세어 준다. 녹화 버튼을
    누를 틈을 준다.
  * **한 컷이 한 사건이다.** 여러 지표를 재지 않는다. 화면에 무엇이 보일지 한 줄로 적고,
    실제로 그 일이 일어나면 진행 상황을 찍는다.
  * **보행자를 쓴다.** 사람이 길에 서 있다가 자차가 서면 건너가고, 비면 자차가 다시 간다 —
    영상으로 보여 주기 좋은 장면인데 측정 하네스에는 없던 배우다.

스택이 이미 떠 있어야 한다. 이 도구는 세계만 만들고 노드는 건드리지 않는다.

    python3 demo_cuts.py --list          컷 목록
    python3 demo_cuts.py 추월            한 컷
    python3 demo_cuts.py --all           전부 차례로 (컷 사이에 멈춰 물어본다)
    python3 demo_cuts.py 보행자 --lead 300   더 멀리서 준비 (녹화 시간을 더 준다)

DDS — 고정 ParticipantIndex 는 스택이 쓴다. 이 도구는 auto 로 띄운다.

    CYCLONEDDS_URI=file:///tmp/dds_auto.xml RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
      python3 demo_cuts.py 추월
"""
import argparse
import importlib.util
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.normpath(os.path.join(HERE, '..', '..'))
MORAI_SCRIPTS = os.path.join(REPO, 'ros2', 'eagleeye_morai_io', 'scripts')
VENDOR = os.path.join(REPO, 'ros2', 'eagleeye_morai_io', 'eagleeye_morai_io', 'vendor')

PED_MODEL = 'Man1'              # place_pedestrian.py 가 쓰는 이름 — 이 빌드에서 먹는다
PED_ID = 'DemoPed'
# 사건이 일어날 자리까지. 21 m/s 면 12 초쯤 — 카운트다운 5 s 를 빼도 7 초가 남아,
# 달려오는 그림이 먼저 찍히고 사건이 이어진다.
DEFAULT_LEAD_M = 250.0


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    sys.path.insert(0, os.path.dirname(path))
    spec.loader.exec_module(mod)
    return mod


scenarios = _load('drive_scenarios', os.path.join(HERE, 'drive_scenarios.py'))


# ── 배우 ────────────────────────────────────────────────────
class Stage(scenarios.World):
    """측정 하네스의 World 에 **보행자**를 더한다."""

    def __init__(self, args):
        super().__init__(args)
        sys.path.insert(0, VENDOR)
        self.ped = None
        self.traffic = []           # 대상이 빠져나갈 느린 차들 — clear 가 다 치운다

    def _ped_info(self):
        from morai.common import enum_pb2, object_identifier_pb2, object_info_pb2

        return object_info_pb2.ObjectInfo(
            id=object_identifier_pb2.ObjectIdentifier(value=PED_ID),
            object_type=enum_pb2.ObjectType.OBJECT_TYPE_PEDESTRIAN)

    def hold_speed(self, vid, kmh=0.0):
        """NPC 를 kmh 에 **묶어 둔다** — SetVelocity(km/h)를 5 Hz 로 되풀이하는 스레드. vid None 이면 푼다.

        크루즈 비율 · 속도 상한은 NPC 를 늦추지 못했다(20 % 를 줘도 16 m/s). SetVelocity 는 한 번 주면 곧 다시
        가속하지만 5 Hz 로 되풀이하면 그 속도에 머문다 — 45 → 12.7 m/s, 12.5 → 3.8 m/s(2026-09-25 실측).
        """
        import threading
        from morai.actor import actor_set_pb2 as s

        stop = getattr(self, '_hold_stop', None)
        if stop is not None:
            stop.set()
        self._hold_stop = None
        if vid is None:
            return
        stop = threading.Event()
        info = self.sl._actor(vid)

        def run():
            while not stop.is_set():
                try:
                    self.actor.SetVelocity(s.SetVelocityParam(actor_info=info, velocity=float(kmh)), timeout=2.0)
                except Exception:                               # noqa: BLE001
                    pass
                stop.wait(0.2)

        threading.Thread(target=run, daemon=True).start()
        self._hold_stop = stop

    def clear(self):
        self.traffic = []
        self.hold_speed(None)
        driver = getattr(self, 'driver', None)
        if driver is not None:              # 우리가 모는 앞차 — 명령을 끊고 나서 지운다
            driver.stop()
            self.driver = None
        gone = super().clear()
        try:                                # 앞 판이 두고 간 것도 지운다 — 이름이 고정이라 가능
            self.actor.DestroyActor(self._ped_info(), timeout=5.0)
            if self.ped is not None:
                gone.append('보행자')
        except Exception:                                       # noqa: BLE001
            pass
        self.ped = None
        return gone

    # ── 차로 · 주변 차 ──
    def lane_offset_at(self, i, want):
        """경로 점 i 자리에서 want 차로(+1 왼쪽 · −1 오른쪽) 중심의 경로 기준 옆 거리 (m)와 그 차로 링크. 없으면 (None, None).

        MGeo 의 옆 차로 링크를 경로 법선에 투영해 잰다. 좌 · 우 표기가 기하와 어긋난 링크가 있어
        (eagleeye_scenario README — A219AR140056~060) **부호로** 가린다 — 두 표기를 다 보고 맞는 쪽을 쓴다.
        """
        self._lane_tables()
        pts, n = self.points, len(self.points)
        (ax, ay), (bx, by) = pts[i % n], pts[(i + 2) % n]
        norm = math.hypot(bx - ax, by - ay) or 1.0
        nx, ny = -(by - ay) / norm, (bx - ax) / norm
        cands = self._lanes.candidates(ax, ay, math.atan2(by - ay, bx - ax))
        mine = [self._where[c.link][0] for c in cands if c.link in self._where]
        if not mine:
            return None, None
        base = self.route_chain[mine[0] % len(self.route_chain)]
        for key in ('left_lane_change_dst_link_idx', 'right_lane_change_dst_link_idx'):
            other = self._links.get(base, {}).get(key)
            lp = self._links.get(other or '', {}).get('points') or ()
            if not lp:
                continue
            p = min(lp, key=lambda q: (q[0] - ax) ** 2 + (q[1] - ay) ** 2)
            d = (p[0] - ax) * nx + (p[1] - ay) * ny
            if 2.5 <= abs(d) <= 5.5 and (d > 0) == (want > 0):
                return d, other
        return None, None

    def lane_spot(self, s_m, lane):
        """코스 s_m 자리 lane 차로(0 · +1 · −1) 중심 — (x, y, 진행 방향 deg, 차로 링크). 그 차로가 없으면 None."""
        pts = self.plan()
        n = len(pts)
        i = int(round(s_m / ROUTE_SPACING)) % n
        (ax, ay), (bx, by) = pts[i], pts[(i + 4) % n]
        heading = math.degrees(math.atan2(by - ay, bx - ax))
        if lane == 0:
            self._lane_tables()
            (cx, cy), (dx, dy) = pts[i], pts[(i + 2) % n]
            cands = self._lanes.candidates(cx, cy, math.atan2(dy - cy, dx - cx))
            link = next((c.link for c in cands if self._where.get(c.link, (0, 1))[1] == 0), None)
            return (ax, ay, heading, link) if link else None
        d, link = self.lane_offset_at(i, lane)
        if d is None:
            return None
        norm = math.hypot(bx - ax, by - ay) or 1.0
        return ax - (by - ay) / norm * d, ay + (bx - ax) / norm * d, heading, link

    def _chain_from(self, first):
        """first 링크에서 앞으로 우리 도로(경로 차로 · 좌우 옆 차로) 안에서만 이은 링크 사슬."""
        if getattr(self, '_linkmap', None) is None:
            from eagleeye_common.route import LinkMap
            self._linkmap = LinkMap(self.a.map_name, self.a.mgeo_dir or None)
        chain = []
        for link in self._linkmap.chain_forward(first, max_links=20):
            if link not in self._where:
                break
            chain.append(link)
        return chain or [first]

    def put_traffic(self, s_m, lane, kmh):
        """느린 주변 차 한 대 — lane 차로 코스 s_m 자리에 띄워 **내장 AI 로 kmh 에 묶어** 그 차로를 따라 몬다. id 또는 None.

        속도 상한(SetVehicleDynamicsSpeedLimit)은 **m/s 로 준다** — km/h 로 주면 AI 속도(59 km/h)보다 높은 상한이 되어
        안 먹는 것처럼 보였다(eagleeye_scenario 2026-09-24 실측 · spawn_lead._drive 가 그렇게 보냈다). 차로는 경로로 묶는다
        — 목적지만 주면 AI 가 길을 짜며 차로를 바꿀 수 있다.
        """
        from morai.actor import actor_set_pb2 as s
        from morai.common import resource_identifier_pb2 as rid
        from morai.map import link_info_pb2

        spot = self.lane_spot(s_m, lane)
        pose = self.ego()
        if spot is None or pose is None:
            return None
        x, y, heading, link = spot
        vid = self.sl._spawn(self.actor, 'traffic', x, y, heading, z=pose[3] + 0.3, speed_kmh=kmh)
        if vid is None:
            return None
        for rpc, on in (('SetPause', False), ('SetPhysics', True)):
            self.sl._enable(self.actor, vid, rpc, on)
        info = self.sl._actor(vid)
        try:
            self.actor.SetVehicleDynamicsSpeedLimit(s.VehicleDynamicsSpeedLimit(
                actor_info=info, speed_limiter=True, speed_limit=float(kmh) / 3.6, reset=False), timeout=10.0)
            self.actor.SetVehicleRoute(s.VehicleRoute(
                actor_info=info, decision_range=5.0,
                links=[link_info_pb2.LinkInfo(id=rid.ResourceIdentifier(value=l), waypoint_idx=0)
                       for l in self._chain_from(link)]), timeout=10.0)
        except Exception as exc:                                # noqa: BLE001
            print(f'  주변 차 설정 실패 — {type(exc).__name__}: {str(exc)[:80]}')
        self.sl._enable(self.actor, vid, 'SetAI', True)
        self.traffic.append((vid, lane))
        return vid

    def put_pedestrian(self, ahead_m, offset_m=0.0):
        """경로 위 `ahead_m` 앞, 차로 옆 `offset_m` 에 사람을 **세운다**(아직 안 걷는다).

        차량과 달리 보행자는 우리가 준 id 가 그대로 붙는다 — 이름으로 찾고 지울 수 있다.
        z 는 자차가 선 높이를 쓴다. 0 을 주면 지면 아래에 생겨 안 보인다.
        """
        from morai.actor import actor_spawn_pb2 as sp
        from morai.common import type_pb2

        points = self.plan()
        pose = self.ego()
        if points is None or pose is None:
            return None
        lead_m = ahead_m + self.speed_mps * self.lag_s
        x, y, heading = self.sl._point_ahead(points, pose, lead_m)
        rad = math.radians(heading)
        x, y = x - math.sin(rad) * offset_m, y + math.cos(rad) * offset_m
        self.spot, self.heading = (x, y), heading
        try:
            self.actor.SpawnPedestrian(sp.PedestrianSpawnParam(
                spawn_info=sp.ActorSpawnInfo(
                    actor_info=self._ped_info(),
                    transform=type_pb2.Transform(
                        location=type_pb2.Vector3(x=float(x), y=float(y), z=float(pose[3]) + 0.2),
                        rotation=type_pb2.Vector3(x=0.0, y=0.0, z=float(heading) + 90.0)),
                    model_name=PED_MODEL, label=PED_ID),
                velocity=0.0, active_dist=0.0, move_dist=0.0, start_action=False),
                timeout=10.0)
        except Exception as exc:                                # noqa: BLE001
            print(f'  보행자 소환 실패 — {type(exc).__name__}: {str(exc)[:100]}')
            return None
        self.ped = PED_ID
        print(f'    사람 — 경로 {ahead_m:g} m 앞 · 옆 {offset_m:+.1f} m ({x:.1f}, {y:.1f})')
        return PED_ID

    def teleport_ego(self, s_m):
        """자차를 경로 위 s_m 자리로 옮긴다 — **녹화 전에** 쓴다. 1.5 m 위에 놓아 떨어뜨리고 물리 · 제어권을
        다시 건다(땅에 박히면 스로틀 1.0 에도 안 움직였다, 2026-09-25)."""
        from morai.actor import actor_set_pb2 as st
        from morai.common import type_pb2

        pts = self.plan()
        n = len(pts)
        i = int(round(s_m / 0.5)) % n
        x, y = pts[i]
        nx, ny = pts[(i + 4) % n]
        h = math.degrees(math.atan2(ny - y, nx - x))
        ego = self.sl._actor(self.a.vehicle)
        z = self.actor.GetActorState(ego, timeout=5.0).transform.location.z
        self.actor.SetTransform(st.SetTransformParam(actor_info=ego, transform=type_pb2.Transform(
            location=type_pb2.Vector3(x=x, y=y, z=z + 1.5),
            rotation=type_pb2.Vector3(x=0.0, y=0.0, z=h))), timeout=10.0)
        for rpc, val in (('SetPause', False), ('SetPhysics', True)):
            getattr(self.actor, rpc)(st.EnableActor(actor_info=ego, enable=val), timeout=5.0)
        time.sleep(1.0)
        for mode in (1, 3):
            self.actor.SetVehicleControlMode(st.VehicleControlModeParam(actor_info=ego, mode=mode), timeout=5.0)
            time.sleep(0.3)
        self._hints.pop('ego', None)

    def put_walker(self, x, y, heading_deg, z):
        """사람을 (x, y) 에 heading_deg 쪽을 보고 **세워 둔다**(아직 안 걷는다). 걷기는 walk 로 준다."""
        from morai.actor import actor_spawn_pb2 as sp
        from morai.common import type_pb2

        try:
            self.actor.SpawnPedestrian(sp.PedestrianSpawnParam(
                spawn_info=sp.ActorSpawnInfo(
                    actor_info=self._ped_info(),
                    transform=type_pb2.Transform(
                        location=type_pb2.Vector3(x=float(x), y=float(y), z=float(z)),
                        rotation=type_pb2.Vector3(x=0.0, y=0.0, z=float(heading_deg))),
                    model_name=PED_MODEL, label=PED_ID),
                velocity=0.0, active_dist=0.0, move_dist=0.0, start_action=False), timeout=10.0)
        except Exception as exc:                                # noqa: BLE001
            print(f'  보행자 소환 실패 — {type(exc).__name__}: {str(exc)[:100]}')
            return False
        self.ped = PED_ID
        return True

    def walk(self, heading_deg, kmh):
        """사람을 **heading_deg 쪽으로 kmh 로** 걷게 한다. kmh 0 이면 그 자리에 선다(보는 방향은 그대로).

        MORAI 걷기 명령(ControlPedestrian)은 **direction.z 를 향할 각도**(도 · 동쪽 0 · 반시계, 스폰 yaw 와 같다)로,
        **speed 를 km/h 로** 읽는다. direction.x · y 는 안 쓴다 — 2026-09-25 실측: z 90 → 정북,
        z -135 → 남서, speed 5 → 1.37 m/s, 0 → 선다. 전에는 (dx, dy, 0) 을 줘서 늘 동쪽(0°)으로
        걸었고 1.2 를 m/s 로 알고 줘서 0.33 m/s 였다 — 횡단보도를 대각선으로 느릿느릿 질러갔다.
        경로점 명령(SetPedestrianWaypoint · 스폰 waypoints)은 이 빌드에서 사람을 한 발짝도 안 옮긴다.
        """
        from morai.actor import actor_control_pb2 as ctl
        from morai.common import type_pb2

        try:
            self.actor.ControlPedestrian(ctl.PedestrianCtrlCmd(
                actor_info=self._ped_info(),
                direction=type_pb2.Vector3(x=0.0, y=0.0, z=float(heading_deg)), speed=float(kmh)), timeout=5.0)
            return True
        except Exception as exc:                                # noqa: BLE001
            print(f'  걷기 명령 실패 — {type(exc).__name__}: {str(exc)[:80]}')
            return False

    def signed_lateral(self, who, x, y):
        """경로 기준 옆 거리(왼쪽 +). who 마다 탐색 hint 를 따로 쓴다(drive_scenarios._nearest)."""
        i, _ = self._nearest(who, x, y)
        if i is None:
            return None
        n = len(self.points)
        (ax, ay), (bx, by) = self.points[i], self.points[(i + 2) % n]
        hx, hy = bx - ax, by - ay
        norm = math.hypot(hx, hy) or 1.0
        return ((x - ax) * -hy + (y - ay) * hx) / norm

    def ped_xy(self):
        try:
            got = self.actor.GetActorState(self._ped_info(), timeout=5.0)
        except Exception:                                       # noqa: BLE001
            return None
        loc = got.transform.location
        return float(loc.x), float(loc.y)


# ── 컷 ──────────────────────────────────────────────────────
#
# 각 컷은 (준비, 화면 설명, 진행 함수 · 없으면 None, 길이 초) 다.
# 준비는 Stage 와 args 를 받아 세계를 만든다. 진행 함수는 매 틱 (stage, watch, 흐른 시간)을
# 받아 필요하면 무대를 움직인다 — 보행자를 걷게 하는 것이 그 자리다.
def _longest_straight(pts, tol_deg=3.0, spacing=0.5):
    """경로에서 방향이 tol_deg 안으로 이어지는 가장 긴 직선 → (시작 s m, 길이 m)."""
    n = len(pts)
    hd = [math.atan2(pts[(i + 4) % n][1] - pts[i][1], pts[(i + 4) % n][0] - pts[i][0]) for i in range(n)]
    best, i = (0.0, 0.0), 0
    while i < n:
        j = i
        while j + 1 < i + n and abs(math.degrees(
                (hd[(j + 1) % n] - hd[i] + math.pi) % (2 * math.pi) - math.pi)) <= tol_deg:
            j += 1
        if (j - i) * spacing > best[1]:
            best = (i * spacing, (j - i) * spacing)
        i = j + 1
    return best


def _cut_overtake(stage, a):
    """느린 차를 앞지른다 — 지시등 · 차로 옮김 · 추월 · 복귀"""
    stage.clear()
    # **가장 긴 직선에서 찍는다**(KIAPI 코스 0 m 부터 1422 m). 굽은 길에서는 자차 목표 속도가 13 m/s 안팎이라
    # 느린 차를 따라잡지 못하고 멀리서 바라만 봤다(2026-09-25 사용자 — 직선에서 시작). 직선 초입으로 옮기고
    # 순찰 속도가 다시 붙은 뒤에 앞차를 놓는다.
    pts = stage.plan()
    s0, run = _longest_straight(pts)
    stage.teleport_ego((s0 + 20.0) % (len(pts) * 0.5))
    print(f'    직선 {run:.0f} m (코스 {s0:.0f} m 부터) 초입으로 옮겼다 — 순찰 속도 회복을 기다린다 …', flush=True)
    stage.wait_cruising(timeout_s=45.0, min_mps=15.0)
    # **NPC 속도는 못 정한다** — 속도 상한 명령이 이 빌드에서 안 먹어 늘 59 km/h 안팎이다(2026-09-25 실측).
    # 자차(80 km/h)와 차이가 초당 4 m 남짓이라 멀리 두면 따라잡는 데 45 초가 걸렸다. 50 m 앞에 둔다.
    # **달리는 채로 생기게 한다.** 서 있다 급가속하면 룰이 그것을 이상주행(HARD_ACCEL · FLOW_DEV)으로 세어
    # 관찰 대상으로 잡고, 관찰 대상은 추월하지 않아 두 번 머뭇거렸다(2026-09-25 실측).
    vid = stage.put(ahead_m=a.lead, drive=True, goal_m=3000.0, start_kmh=a.overtake_kmh)
    # **앞차를 느리게 묶는다**(overtake_kmh). 59 km/h 그대로 두면 자차와 속도차가 1~5 m/s 라 30 m 뒤에서 좁히지
    # 못하고 옆 차로에서도 오래 나란히 달려 멀리서 바라만 보는 그림이었다(2026-09-25 사용자). 녹화가 시작되고
    # 다가가 바짝 붙고(순찰 ACC · 약 6 m), 앞차가 15 m 안에 든 뒤 4 초를 따라가다 나간다(overtake.start_gap_m · 공격성 3).
    stage.hold_speed(vid, a.overtake_kmh)
    return f'느린 차(id {vid}) 뒤에 **바짝 붙어 몇 초 따라가다 왼쪽으로 앞지르고 돌아온다**'


def _cut_brake(stage, a):
    """장애물 급제동 — 선 차 앞에서 세운다"""
    stage.clear()
    vid = stage.put(ahead_m=a.lead, drive=False)
    return f'차로 한가운데 **선 차**(id {vid}) 앞에서 급제동해 선다'


def _cut_avoid(stage, a):
    """차로를 반만 막은 차를 비껴간다 — 서지 않고 옆으로 피한다

    **차로 한가운데 선 차는 비켜 가지 못한다.** 2026-09-25 실측 — 300 m 앞에 놓아도
    `긴급제동 #10465 — 앞 25.4 m · TTC 1.11 s` 로 25 m 에서야 보였다. 22 m/s 에서 1.1 초다.
    차로를 반(옆 1.6 m)만 막아도 같았고, 선 뒤에는 `지시등 좌 · 차선 옮기는 중 · brk 1.00`
    으로 **30 초 내내 갇혔다** — 차로 옮김은 전진으로만 나아가는데 ACC 가 전진을 막는다.

    그래서 시연에서는 차로 **가장자리**(옆 2.6 m)에 세운다. 차로 안에서 비껴갈 수 있어
    `avoidance.py` 가 차선 변경을 부르지 않고, 안 서고 지나가는 그림이 나온다.
    """
    stage.clear()
    vid = stage.put(ahead_m=a.lead, drive=False, offset_m=a.block_offset)
    return (f'차로를 반쯤 막고 **선 차**(id {vid}, 옆 {a.block_offset:+.1f} m) 를 '
            '서지 않고 **비껴 지나간다**')


def _cut_pedestrian(stage, a):
    """횡단보도를 건너는 사람 앞에 선다 → 다 건너면 다시 간다 (K-City)

    자차를 신호 없는 횡단보도 `cross_runup_m` 앞으로 **녹화 전에** 옮기고, 순찰 속도가 다시 붙으면
    카운트다운한다(한 바퀴 돌아오길 기다리지 않는다 — 2026-09-25 사용자).

    사람은 횡단보도 오른쪽 끝에서 `ped_curb_m` 밖 인도에 **건너갈 쪽을 보고** 서 있다가, 자차가
    `ped_trigger_m` 안에 오거나 3.5 초 안에 닿을 거리가 되면 **도로와 직각으로, 줄무늬 한가운데를 따라
    똑바로** 건넌다. 건너편 끝에서 `ped_clear_m` 밖에 멈춘다 — 제어의 횡단보도 정지는 폴리곤 변에서
    1.5 m 안의 사람을 건너는 사람으로 본다(driving/crosswalk_gate.py). 그 안에 세우면 영영 안 떠난다.
    """
    stage.clear()
    pts = stage.plan()
    info = getattr(stage, 'route_info', None) or {}
    if pts is None or not info.get('crosswalks'):
        return '!! 이 코스에는 횡단보도가 없다 — K-City 로 띄울 것(stack_kcity.sh)'
    n, spacing = len(pts), 0.5
    length = n * spacing
    cws = info['crosswalks']
    good = [c for c in cws if not c.signal and not any(
        d.signal and 0.0 < (c.s - d.s) % length < a.cross_clear_m for d in cws)]
    good = good or [c for c in cws if not c.signal] or list(cws)
    c = good[0]
    mid = int(round((c.s + c.end) / 2.0 / spacing)) % n
    (mx, my), (nx, ny) = pts[mid], pts[(mid + 4) % n]
    rad = math.atan2(ny - my, nx - mx)
    tx, ty, lx, ly = math.cos(rad), math.sin(rad), -math.sin(rad), math.cos(rad)
    ts = [(q[0] - mx) * tx + (q[1] - my) * ty for poly in c.polys for q in poly]
    ls = [(q[0] - mx) * lx + (q[1] - my) * ly for poly in c.polys for q in poly]
    t_mid = (min(ts) + max(ts)) / 2.0                        # 줄무늬 띠 한가운데
    start, end = min(ls) - a.ped_curb_m, max(ls) + a.ped_clear_m
    ox, oy = mx + tx * t_mid, my + ty * t_mid
    heading = math.degrees(rad) + 90.0                      # 도로 왼쪽으로 직각 — 오른쪽 인도에서 건너편으로

    stage.teleport_ego((c.s - a.cross_runup_m) % length)
    pose = stage.ego()
    stage.put_walker(ox + lx * start, oy + ly * start, heading, pose[3] + 0.2)
    stage.cross = {'o': (ox, oy), 'l': (lx, ly), 'end': end, 's': c.s, 'length': length, 'heading': heading}
    print(f'    횡단보도 {c.idx} — 폭 {max(ls) - min(ls):.1f} m · 사람은 오른쪽 끝 {a.ped_curb_m:g} m 밖에서 '
          f'{end - start:.1f} m 를 {a.ped_speed:g} km/h 로 건넌다 · 자차 {a.cross_runup_m:g} m 앞')
    # 옮긴 뒤 판단이 과속(위치가 튄 것)으로 한 번 서고 복귀한다 — 순찰 속도가 다시 붙은 뒤에 찍는다
    print('    자차 순찰 속도 회복을 기다린다 …', flush=True)
    stage.wait_cruising(timeout_s=40.0, min_mps=a.cross_min_mps)
    state = {}

    def lateral(st):
        here = st.ped_xy()
        if here is None:
            return None
        cr = st.cross
        return (here[0] - cr['o'][0]) * cr['l'][0] + (here[1] - cr['o'][1]) * cr['l'][1]

    def during(st, watch, elapsed):
        if not watch.poses or st.ped is None or 'done' in state:
            return
        cr = st.cross
        ex, ey = watch.poses[-1][1:3]
        gap = (cr['s'] - st.along('ego', ex, ey) * 0.5) % cr['length']
        if gap > cr['length'] - 30.0:
            gap = 0.0                                       # 이미 지나갔다
        v = watch.poses[-1][3]
        if 'go' not in state:
            if v < 0.5 and gap < 60.0:
                state.setdefault('stopped_at', elapsed)
            else:
                state.pop('stopped_at', None)
            waited = 'stopped_at' in state and elapsed - state['stopped_at'] >= 1.0
            if gap < a.ped_trigger_m or gap < v * 3.5 or waited:
                state['go'] = elapsed
                st.walk(cr['heading'], a.ped_speed)
                print(f'    ⇠ [{elapsed:4.0f} s] 자차가 횡단보도 {gap:.0f} m 앞 · {v:.1f} m/s — 사람이 건너기 시작한다')
            return
        lat = lateral(st)
        if lat is None:
            return
        state.setdefault('lat0', lat)
        if 'checked' not in state and elapsed - state['go'] >= 2.0:
            state['checked'] = True
            if lat - state['lat0'] < 1.0:
                print(f"    !! 사람이 건너편으로 안 간다 (옆 {state['lat0']:+.1f} → {lat:+.1f} m)")
        if lat >= cr['end']:
            state['done'] = elapsed
            st.walk(cr['heading'], 0.0)
            print(f'    ⇠ [{elapsed:4.0f} s] 사람이 건너편에 닿아 섰다 (옆 {lat:+.1f} m)')
        elif state.get('p') != int(elapsed):
            state['p'] = int(elapsed)
            print(f'      사람 옆 {lat:+5.1f} m · 자차 횡단보도 {gap:4.0f} m 앞 · {v:4.1f} m/s')

    return ('**횡단보도**를 똑바로 건너는 사람 → 자차가 정지선 앞에 서서 기다린다 → 다 건너면 다시 간다', during)


def _cut_lane_change(stage, a):
    """차로만 옮겼다가 돌아온다 — 앞차 없이 차선 변경만"""
    stage.clear()
    stage.plan()
    sent = {'tries': 0, 'at': 0.0}

    def during(st, watch, elapsed):
        node, off = watch.node, (watch.lats[-1] if watch.lats else 0.0)
        if 'back' in sent:
            return
        # **옆 차로에 다 들어가고 3 초 머문 뒤에** 되돌린다. 2.5 m 에서 바로 되돌리니 반만 나갔다
        # 돌아와 차선 변경으로 안 보였다(2026-09-25). 옆 차로 중심은 구간마다 2.6 ~ 3.9 m 라 2.2 m 를 넘으면
        # 들어간 것으로 본다.
        if off > 2.2:
            sent.setdefault('in_at', elapsed)
            if elapsed - sent['in_at'] >= 3.0:
                sent['back'] = True
                node.lane_pub.publish(node.String(data='return'))
                print(f'    ⇠ [{elapsed:4.0f} s] 옆 차로에 들어가 3 초 달렸다 (옆 {off:.1f} m) — 복귀 요청')
            return
        # **다시 넣는다.** 옆 차로에 길가 구조물이 트랙으로 잡히면 옮기다 되돌린다
        # (2026-09-25 실측 — `차선 변경 막힘 — 뒤 lidar#10534 14.2 m`). 다음 자리에서는 열린다.
        if elapsed > 8.0 and elapsed - sent['at'] > 14.0 and sent['tries'] < 3:
            sent['at'], sent['tries'] = elapsed, sent['tries'] + 1
            node.lane_pub.publish(node.String(data=a.lane_side))
            print(f"    ⇠ [{elapsed:4.0f} s] {a.lane_side} 차로로 옮기라고 넣었다 "
                  f"({sent['tries']}번째)")

    return ('앞차 없이 **차로만 옮겼다가 돌아온다** — 방향지시등 · 옮김 · 복귀가 다 보인다',
            during)


# ── 우리가 모는 앞차 ─────────────────────────────────────────
LEAD_MODEL = '2021_Hyundai_G80'     # 밖에서 모는 두 번째 Ego — surround 모델이어야 한다(GV70 계열은 ego 전용)
LEAD_WHEELBASE_M = 3.010            # G80 축거 · 최대 조향 — eagleeye_scenario sim/world.py 의 GetVehicleSpec 실측
LEAD_MAX_STEER = math.radians(32.14)
LEAD_SEND_HZ = 100.0                # ControlVehicle 은 한 번을 잠깐만 반영한다 — 자차도 80 Hz 로 보낸다(command_pump)
ROUTE_SPACING = 0.5                 # 순찰 경로 점 간격 (m)
# 추적 컷 주변 차 — (첫 쌍 기준 앞 거리 m, 차로). 쌍마다 경로 차로와 한쪽 옆 차로를 막아 좌 · 우로 번갈아 빠지게 한다.
# 70 km/h 앞차가 40 km/h 주변 차를 8.4 m/s 로 따라잡으므로 첫 쌍을 만난 뒤 약 11 · 21 s 에 다음 쌍을 만난다.
TRAFFIC_PLAN = ((0.0, 0), (6.0, -1), (90.0, 0), (84.0, 1), (180.0, 0), (186.0, -1))
TRAFFIC_LEAD_IN_M = 300.0           # 주변 차를 띄울 때 첫 쌍을 자차 이만큼 앞에 둔다 — 띄우는 동안 자차가 다가간다
# 첫 쌍이 앞차 자리에서 이만큼 앞까지 오면 앞차를 띄운다 — 약 15 s 뒤(카운트다운 끝나고 10 s) 만난다. 115 m 일 때는
# 추적이 늦게 잡힌 판에서 우리 차가 붙기 전에 첫 칼치기가 왔다(2026-09-26 촬영).
TRAFFIC_FIRST_M = 160.0
APPROACH_KMH = 55.0                 # 우리 차가 붙기 전 앞차가 느린 차에 다가갈 때 늦출 속도 (km/h)
EGO_CLEAR_M = 6.0                   # 앞지른 느린 차가 우리 차보다 이만큼(중심, m) 뒤로 가야 앞차가 그 앞으로 끼어든다
CUTBACK_WAIT_SEC = 6.0              # 우리 차가 못 따라와도 이만큼 기다렸으면 끼어든다 (s)


class LeadDriver:
    """앞차를 **우리가 직접 몬다** — 두 번째 Ego(`multi_ego`)로 띄우고 ControlVehicle 로 조향 · 페달을 준다.

    내장 AI NPC 는 새 경로(SetVehicleRoute)를 **다음 링크 경계에서야** 받았다 — KIAPI 직선 한가운데의 902 m
    링크(A219AR140003) 안에서 칼치기 명령 여섯 번이 다 무시됐고, 42 m 링크에서 준 한 번만 1.5 s 만에
    먹었다(2026-09-26 실측). 팀원 `eagleeye_scenario` 가 SUSPECT 를 모는 방식(두 번째 Ego · gRPC ControlVehicle ·
    조향 rad 좌 + · 종방향은 스로틀만 먹는다 · velocity 는 km/h)을 따라, **순찰 경로를 옆으로 민 선**을 순수
    추종으로 따라가게 한다. 칼치기는 그 옆 거리를 `hop_sec` 동안 매끄럽게 옮기는 것이다 — 링크 경계를
    기다리지 않고, 폭은 MGeo 옆 차로 링크에서 잰 값 그대로다.
    """

    def __init__(self, stage, hop_sec=2.0):
        import threading

        self.st, self.hop_sec = stage, hop_sec
        self.vid = None
        self.lane = 0                   # 가는 차로 — 0 경로 차로 · +1 왼쪽 · −1 오른쪽
        self.kmh = 0.0
        self.burst = (0.0, 0.0)         # (더할 km/h, 끝나는 시각) — 칼치기 뒤 잠깐 내뺀다
        self.err = 0.0                  # 목표 선에서 벗어난 옆 거리 (m) — 잘 따라가는지 본다
        self._seg = (0.0, 0.0, 0.0, 0.0)    # 옆 거리 전이 (시작 진행 m, 끝 진행 m, 시작 옆 m, 끝 옆 m)
        self._prog = 0.0                # 경로를 따라 간 거리 (m) — 한 바퀴를 넘어도 이어진다
        self._idx = None
        self._v = 0.0
        self._pose = None
        self._cmd = (0.0, 0.0, 0.0)     # (스로틀, 브레이크, 조향 rad) — 보내는 쪽이 이것을 되풀이한다
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None

    # ── 띄우기 ──
    def spawn(self, ahead_m, kmh):
        """자차 앞 경로 위 `ahead_m` 에 앞차를 띄운다. 실제로 붙은 id, 못 띄우면 None."""
        from morai.actor import actor_set_pb2, actor_spawn_pb2
        from morai.common import type_pb2

        st = self.st
        pts, pose = st.plan(), st.ego()
        if pts is None or pose is None:
            return None
        x, y, heading = st.sl._point_ahead(pts, pose, ahead_m)
        st.sl._clear_spot(st.actor, (x, y), keep=(st.a.vehicle,))
        before = set(st.sl._states(st.actor))
        info = actor_spawn_pb2.ActorSpawnInfo(
            actor_info=st.sl._actor('suspect'),
            transform=type_pb2.Transform(location=type_pb2.Vector3(x=float(x), y=float(y), z=float(pose[3]) + 0.3),
                                         rotation=type_pb2.Vector3(x=0.0, y=0.0, z=float(heading))),
            model_name=LEAD_MODEL, label='SUSPECT', is_multi_object_one_mode=False)
        if hasattr(type_pb2, 'UintColor'):
            info.color.CopyFrom(type_pb2.UintColor(r=200, g=40, b=40, a=255))
        try:
            st.actor.SpawnVehicle(actor_spawn_pb2.VehicleSpawnParam(
                spawn_info=info, velocity=float(kmh), pause=False, multi_ego=True), timeout=60.0)
        except Exception as exc:                                # noqa: BLE001
            print(f'  앞차 스폰 응답 — {type(exc).__name__}: {str(exc)[:80]}')
        fresh = []
        for _ in range(15):                 # 응답과 상관없이 목록으로 본다 — 늦게 생기기도 한다
            fresh = sorted(set(st.sl._states(st.actor)) - before)
            if fresh:
                break
            time.sleep(0.2)
        if not fresh:
            print('  !! 앞차가 안 만들어졌다')
            return None
        vid = self.vid = fresh[0]
        for rpc, on in (('SetPause', False), ('SetPhysics', True)):
            st.sl._enable(st.actor, vid, rpc, on)
        try:
            st.actor.SetVehicleGear(actor_set_pb2.VehicleGear(
                actor_info=st.sl._actor(vid), gear=st.sl.GEAR_D), timeout=10.0)
        except Exception:                                       # noqa: BLE001
            pass
        st.lead, st.driver = vid, self
        st.placed.append(vid)
        st._hints.pop('lead', None)
        st._hints.pop('lead_drv', None)
        print(f'    앞차(두 번째 Ego · id {vid}) — 자차 앞 {ahead_m:g} m · {kmh:g} km/h 로 우리가 몬다')
        return vid

    def start(self, kmh):
        """모는 틱을 띄운다. 두 번째 Ego 는 스폰 초기 속도를 안 받아 선 채로 생긴다(2026-09-26 실측) — 출발할 때
        SetVelocity 로 한 번 밀어 준다. 안 먹어도 PI 가 끌어올린다(0 → 70 km/h 약 7 s)."""
        import threading
        from morai.actor import actor_set_pb2

        self.kmh = float(kmh)
        for _ in range(3):
            try:
                self.st.actor.SetVelocity(actor_set_pb2.SetVelocityParam(
                    actor_info=self.st.sl._actor(self.vid), velocity=float(kmh)), timeout=2.0)
            except Exception:                                   # noqa: BLE001
                break
            time.sleep(0.1)
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        self._thread = None

    def escape(self, add_kmh, secs):
        """잠깐 내뺀다 — `secs` 동안 목표 속도에 `add_kmh` 를 더한다."""
        self.burst = (float(add_kmh), time.monotonic() + float(secs))

    # ── 칼치기 ──
    def lane_offset(self, want):
        """지금 자리에서 `want` 차로(+1 왼쪽 · −1 오른쪽)의 경로 기준 옆 거리 (m). 그쪽에 차로가 없으면 None."""
        with self._lock:
            i = self._idx
        if i is None:
            return None
        return self.st.lane_offset_at(i, want)[0]

    def hop(self, side):
        """옆 차로로 칼치기한다 — 옮긴 차로 번호, 그쪽에 차로가 없으면 None."""
        want = self.lane + (1 if side == 'left' else -1)
        if want not in (-1, 0, 1):
            return None
        target = 0.0 if want == 0 else self.lane_offset(want)
        if target is None:
            return None
        with self._lock:
            p0 = self._prog + 1.0
            d0 = self._offset_at(p0)
            self._seg = (p0, p0 + max(10.0, self._v * self.hop_sec), d0, target)
            self.lane = want
        return want

    def _offset_at(self, prog):
        p0, p1, d0, d1 = self._seg
        if prog <= p0:
            return d0
        if prog >= p1:
            return d1
        u = (prog - p0) / (p1 - p0)
        return d0 + (d1 - d0) * u * u * (3.0 - 2.0 * u)

    # ── 모는 틱 ──
    def _run(self):
        from morai.actor import actor_control_pb2, actor_enum_pb2

        st = self.st
        info = st.sl._actor(self.vid)
        pts, n = st.points, len(st.points)
        period = 1.0 / LEAD_SEND_HZ
        integ, last, tick = 0.0, time.monotonic(), 0
        while not self._stop.is_set():
            t0 = time.monotonic()
            tick += 1
            if tick % 2 == 1:               # 상태는 두 번에 한 번(50 Hz) 읽고 명령을 새로 짠다
                try:
                    got = st.actor.GetActorState(info, timeout=0.2)
                    loc, rot, vel = got.transform.location, got.transform.rotation, got.velocity
                    x, y, yaw = float(loc.x), float(loc.y), math.radians(float(rot.z))
                    v = math.hypot(float(vel.x), float(vel.y)) / 3.6    # velocity 는 km/h (팀원 실측)
                    i, _ = st._nearest('lead_drv', x, y)
                except Exception:                               # noqa: BLE001
                    i = None
                if i is not None:
                    with self._lock:
                        if self._idx is not None:
                            d = (i - self._idx) % n
                            self._prog += (d - n if d > n // 2 else d) * ROUTE_SPACING
                        self._idx, self._v, self._pose = i, v, (x, y, yaw)
                        look = max(8.0, min(22.0, 0.8 * v + 4.0))
                        off_here, off_ahead = self._offset_at(self._prog), self._offset_at(self._prog + look)
                        want_kmh = self.kmh + (self.burst[0] if time.monotonic() < self.burst[1] else 0.0)
                    j = (i + int(round(look / ROUTE_SPACING))) % n
                    (ax, ay), (bx, by) = pts[j], pts[(j + 2) % n]
                    norm = math.hypot(bx - ax, by - ay) or 1.0
                    tx = ax - (by - ay) / norm * off_ahead
                    ty = ay + (bx - ax) / norm * off_ahead
                    alpha = (math.atan2(ty - y, tx - x) - yaw + math.pi) % (2.0 * math.pi) - math.pi
                    dist = max(1.0, math.hypot(tx - x, ty - y))
                    steer = max(-LEAD_MAX_STEER, min(LEAD_MAX_STEER,
                                                     math.atan2(2.0 * LEAD_WHEELBASE_M * math.sin(alpha), dist)))
                    (cx, cy), (ex, ey) = pts[i], pts[(i + 2) % n]
                    cn = math.hypot(ex - cx, ey - cy) or 1.0
                    self.err = ((x - cx) * -(ey - cy) + (y - cy) * (ex - cx)) / cn - off_here
                    now = time.monotonic()
                    dt, last = min(0.1, now - last), now
                    e = want_kmh / 3.6 - v
                    integ = max(-6.0, min(6.0, integ + e * dt))
                    u = 0.30 * e + 0.06 * integ + 0.12
                    thr = max(0.0, min(1.0, u))
                    brk = max(0.0, min(1.0, -0.4 * u)) if u < -0.15 else 0.0
                    self._cmd = (0.0 if brk > 0.0 else thr, brk, steer)
            thr, brk, steer = self._cmd
            try:
                st.actor.ControlVehicle(actor_control_pb2.VehicleCtrlCmd(
                    actor_info=info, long_cmd_type=actor_enum_pb2.LongCmdType.LONG_CMD_TYPE_THROTTLE,
                    throttle=float(thr), brake=float(brk), steer=float(steer)), timeout=0.2)
            except Exception:                                   # noqa: BLE001
                pass
            self._stop.wait(max(0.0, period - (time.monotonic() - t0)))


def _lane(lateral_m, half_m=1.75):
    return 0 if lateral_m is None or abs(lateral_m) <= half_m else (1 if lateral_m > 0 else -1)


def _cut_chase(stage, a):
    """앞차가 칼치기해도 똑같이 따라 칼치기하며 붙어 간다

    **런치에 `demo_chase:=true` 를 주고 띄운다** — 움직이는 가장 가까운 앞차를 곧장 TRACKING 으로
    잡는다. 추적 간격(4 m · 0.3 s)이 걸리고, 대상이 옆 차로로 가면 제어가 곧바로 그 차로로 옮긴다
    (driving/chase_lane.py). 추적 중에는 곡선 · 상한을 넓힌 속도 프로파일로 앞차 속도를 따라간다.

    **가장 긴 직선에서 시작하고 앞차를 chase_kmh 에 묶는다**(2026-09-25). 굽은 길에서는 자차 목표 속도가 13 m/s 안팎이라
    멀리서 바라만 봤고, NPC 는 속도 명령 없이는 늘 59 km/h 였다. TRACKING 이 걸리고 25 m 안으로 붙으면
    `hop_every` 초마다 우리 도로의 옆 차로로 칼치기한다.

    끝에 **비교 지표**를 찍는다 — 같은 컷을 인지 트랙(기존)과 카메라 융합(camera_fusion)으로 한 번씩 돌려 견준다.
    """
    stage.clear()
    pts = stage.plan()
    s0, run = _longest_straight(pts)
    stage.teleport_ego((s0 + 20.0) % (len(pts) * 0.5))
    print(f'    직선 {run:.0f} m (코스 {s0:.0f} m 부터) 초입으로 옮겼다 — 순찰 속도 회복을 기다린다 …', flush=True)
    stage.wait_cruising(timeout_s=45.0, min_mps=18.0)    # 순항 속도에 올라온 뒤 앞차를 띄운다 — 15 면 그새 앞차와 벌어졌다
    # **주변 차**(2026-09-26 사용자 — "npc 몇 개만 세워서 칼치기하는 거처럼만 보이면") — 세 차로에 느린 차를 둘씩
    # 깔아 둔다. 앞차는 시간마다 옮기지 않고, 제 차로 앞에 느린 차가 오면 빈 옆 차로로 빠져 앞지른 뒤 그 차 앞으로
    # 끼어든다(traffic_step). 쌍마다 막는 옆 차로를 바꿔 좌 · 우로 번갈아 칼치기하게 한다.
    # **주변 차를 앞차보다 먼저 띄운다.** 여섯 대를 띄우는 데 6 s 넘게 걸려, 앞차를 먼저 띄웠더니 우리 차가 붙기도
    # 전에 앞차가 첫 쌍을 만났고 사이에 낀 주변 차에 가려 대상을 놓쳤다(2026-09-26 실측). 첫 쌍이 앞차 자리에서
    # TRAFFIC_FIRST_M 앞까지 오면 그때 앞차를 띄운다 — 우리 차가 붙은 뒤(약 5 s)에 첫 칼치기가 온다.
    traffic = []
    e = stage.ego()
    if a.traffic > 0 and e is not None:
        s_ego = stage.along('ego_g', e[0], e[1]) * ROUTE_SPACING
        for ahead, lane in TRAFFIC_PLAN[:a.traffic]:
            tv = stage.put_traffic(s_ego + TRAFFIC_LEAD_IN_M + ahead, lane, a.traffic_kmh)
            if tv is not None:
                traffic.append((tv, lane))
        first = [tv for tv, _ in traffic[:2]]
        end = time.monotonic() + 25.0
        while first and time.monotonic() < end:
            pos, e = stage.sl._states(stage.actor), stage.ego()
            if e is not None:
                s_ego = stage.along('ego_g', e[0], e[1]) * ROUTE_SPACING
                gaps = [stage.along(f'npc{tv}', *pos[tv]) * ROUTE_SPACING - s_ego for tv in first if tv in pos]
                if gaps and min(gaps) <= a.lead + TRAFFIC_FIRST_M:
                    break
            time.sleep(0.2)
        print(f'    주변 차 {len(traffic)}대 — {a.traffic_kmh:g} km/h · 앞차가 사이를 칼치기해 빠져나간다', flush=True)
    # 앞차는 **우리가 몬다**(LeadDriver) — 내장 AI NPC 는 긴 링크 안에서 칼치기 명령을 무시했다(2026-09-26).
    drv = LeadDriver(stage, hop_sec=a.hop_sec)
    vid = drv.spawn(ahead_m=a.lead, kmh=a.chase_kmh)
    if vid is None:
        return '!! 앞차(두 번째 Ego)를 못 띄웠다 — 이 컷은 다시 돌린다'
    drv.start(a.chase_kmh)
    tr = {'next_ok': 0.0, 'passing': None, 'slow': False, 'side': 1}

    def traffic_step(st, elapsed):
        """앞차가 주변 차 사이를 빠져나간다 — 제 차로 앞 cut_ahead_m 안에 느린 차가 오면 빈 옆 차로로 빠지고,
        그 차를 cutback_m 앞지르면 그 앞으로 끼어든다(칼치기). 빠질 데가 없으면 속도를 맞춰 들이받지 않는다."""
        if elapsed < tr['next_ok']:
            return
        pos = st.sl._states(st.actor)
        lxy = pos.get(st.lead)
        if lxy is None:
            return
        ls = st.along('lead', *lxy) * ROUTE_SPACING
        rel = [(tv, lane, st.along(f'npc{tv}', *pos[tv]) * ROUTE_SPACING - ls)
               for tv, lane in traffic if tv in pos]
        here = drv.lane

        def free(m, back=-20.0, front=45.0):
            return all(not (lane == m and back < d < front) for _, lane, d in rel)

        if tr['passing'] is not None:
            passed, home = tr['passing']
            d = next((d for tv, _, d in rel if tv == passed), None)
            # **우리 차까지 그 차를 앞질렀을 때** 끼어든다 — 앞차만 앞지르고 끼어들면 뒤따르는 우리 차가 그 느린 차 옆에
            # 막혀 옆 차로에 남았다가 다음 쌍의 느린 차 뒤에서 섰다(2026-09-26 촬영 · AI 융합 확인). 오래 기다리면 그냥 간다.
            e = st.ego()
            ego_d = None
            if e is not None and d is not None:
                ego_d = (st.along('ego_g', e[0], e[1]) * ROUTE_SPACING - ls)     # 자차 − 앞차 (경로 위, 음수 = 뒤)
            ego_clear = ego_d is None or d is None or d <= ego_d - EGO_CLEAR_M
            waited = elapsed - tr.get('passing_at', elapsed) > CUTBACK_WAIT_SEC
            if ((d is None or d <= -a.cutback_m) and (ego_clear or waited)
                    and free(home, back=-a.cutback_m)):
                if drv.hop('left' if home > here else 'right') is not None:
                    tr.update(passing=None, next_ok=elapsed + a.hop_sec + 0.5)
                    print(f'    ⇠ [{elapsed:4.0f} s] 앞차가 앞지른 차 앞으로 끼어든다 (차로 {home:+d})', flush=True)
            return
        ahead = [(tv, d) for tv, lane, d in rel if lane == here and 0.0 < d < a.cut_ahead_m]
        if hops['at'] is None and not tr['slow']:
            # **우리 차가 아직 안 붙었으면** 느린 차에 가까워질 때 APPROACH_KMH 로만 늦춰 따라붙을 틈을 준다. 느린 차 뒤에
            # 서서 기다리게 했더니 26 m/s 로 다가온 우리 차가, 앞차가 빠진 뒤 드러난 그 느린 차 앞에서 긴급제동으로
            # 섰다(2026-09-26 촬영). 코앞(cut_ahead_m)이면 붙지 않았어도 아래에서 빠져나간다.
            closing = any(lane == here and 0.0 < d < a.cut_ahead_m + 45.0 for _, lane, d in rel)
            drv.kmh = min(a.chase_kmh, APPROACH_KMH) if closing else a.chase_kmh
        elif hops['at'] is not None and not tr['slow'] and drv.kmh != a.chase_kmh:
            drv.kmh = a.chase_kmh
        if not ahead:
            if tr['slow']:
                drv.kmh, tr['slow'] = a.chase_kmh, False
            return
        blocker = min(ahead, key=lambda b: b[1])[0]
        for m in ((here + 1, here - 1) if tr['side'] > 0 else (here - 1, here + 1)):
            if -1 <= m <= 1 and free(m) and drv.hop('left' if m > here else 'right') is not None:
                tr.update(passing=(blocker, here), passing_at=elapsed, next_ok=elapsed + a.hop_sec + 0.5,
                          side=-tr['side'])
                if tr['slow']:
                    drv.kmh, tr['slow'] = a.chase_kmh, False
                if a.chase_burst > 0.0:
                    drv.escape(a.chase_burst, a.hop_sec + 1.5)
                print(f"    ⇠ [{elapsed:4.0f} s] 앞 차를 피해 {'왼쪽' if m > here else '오른쪽'}으로 칼치기 (차로 {m:+d})",
                      flush=True)
                return
        if not tr['slow']:                  # 빠질 데가 없다 — 앞 차 속도로 맞춰 들이받지 않는다
            drv.kmh, tr['slow'] = max(10.0, a.traffic_kmh - 3.0), True

    hops = {'at': None, 'lane': 0, 'dir': 1}
    st_ = {'last': -1.0, 'ego': 0, 'lead': 0, 'ego_ch': [], 'lead_ch': [], 'ids': [], 'gaps': [], 'speeds': [],
           'near_mono': None, 'watch': None}

    def sample(st, watch, elapsed):
        """0.2 s 마다 — 시뮬 좌표(gRPC)로 두 차의 차로 · 차간을 잰다. ROS 자차 위치는 늦게 와 차간이 부풀었다."""
        if elapsed - st_['last'] < 0.2 or not st.lead:
            return None
        st_['last'] = elapsed
        e, l = st.ego(), st.actor_xy(st.lead)
        if e is None or l is None:
            return None
        for key, lat in (('ego', st.signed_lateral('ego_g', e[0], e[1])), ('lead', st.signed_lateral('lead', *l))):
            lane = _lane(lat)
            if lane != st_[key]:
                st_[key] = lane
                st_[key + '_ch'].append((elapsed, lane))
        gap = math.dist(e[:2], l)
        if hops['at'] is not None:
            st_['gaps'].append(gap - 4.7)
            if watch.poses:
                st_['speeds'].append(watch.poses[-1][3])
            tid = watch.states[-1][2] if watch.states and watch.states[-1][1] == 3 else 0
            if tid and (not st_['ids'] or st_['ids'][-1] != tid):
                st_['ids'].append(tid)
        return gap

    def during(st, watch, elapsed):
        gap = sample(st, watch, elapsed)
        if traffic and st_['last'] == elapsed:          # 주변 차가 있으면 앞차는 차 사이를 빠져나간다(0.2 s 마다)
            traffic_step(st, elapsed)
        # **추적이 걸리고 붙은 뒤에** 칼치기를 시작한다. 먼저 하면 대상으로 잡히기 전이라 우리 차가 앞차를
        # 느린 차로 보고 추월해 버린다(2026-09-25 실측).
        if hops['at'] is None:
            tracking = watch.states and watch.states[-1][1] == 3
            # 주변 차가 있으면 더 바짝(중심 18 m) 붙어야 앞차가 빠져나가기 시작한다 — 칼치기를 같이 따라 들어가게.
            if tracking and gap is not None and gap < (18.0 if traffic else 25.0):
                hops['at'] = elapsed - a.hop_every + 2.0     # 붙고 2 초 뒤 첫 칼치기
                st_['near_mono'], st_['watch'] = time.monotonic(), watch
                print(f'    ⇠ [{elapsed:4.0f} s] 추적이 걸렸고 붙었다 (중심 {gap:.0f} m) — 곧 칼치기를 시작한다')
            return
        if traffic:                                     # 시간마다 옮기는 칼치기는 주변 차가 없을 때만
            return
        if elapsed - hops['at'] < a.hop_every or not st.lead:
            return
        hops['at'] = elapsed
        # 경로 차로(0)에서는 번갈아 좌 · 우로 나가고, 옆 차로에서는 경로 차로로 돌아온다
        if hops['lane'] == 0:
            side = 'left' if hops['dir'] > 0 else 'right'
        else:
            side = 'right' if hops['lane'] > 0 else 'left'
        got = drv.hop(side)
        if got is None and hops['lane'] == 0:           # 그쪽에 차로가 없다 — 반대쪽으로
            side = 'right' if side == 'left' else 'left'
            got = drv.hop(side)
        if got is None:
            print(f'    ⇠ [{elapsed:4.0f} s] 앞차 칼치기 못함 — 옆 차로 없음')
            return
        if hops['lane'] == 0:
            hops['dir'] = -hops['dir']
        hops['lane'] = got
        if a.chase_burst > 0.0:                         # 칼치기하며 내뺀다 — 우리 차가 따라 속도를 올린다
            drv.escape(a.chase_burst, a.hop_sec + 1.5)
        print(f"    ⇠ [{elapsed:4.0f} s] 앞차 {'왼쪽' if side == 'left' else '오른쪽'} 칼치기 (차로 {got:+d})")

    def finish():
        """비교 지표 — 앞차 차로 변경마다 우리가 6 s 안에 같은 차로로 갔는지, 앞차 없이 우리만 옮긴 것은 몇 번인지."""
        lead_ch, ego_ch = st_['lead_ch'], st_['ego_ch']
        lags, used = [], set()
        for t, lane in lead_ch:
            hit = next((k for k, (te, le) in enumerate(ego_ch) if k not in used and le == lane and 0.0 <= te - t <= 6.0),
                       None)
            if hit is not None:
                used.add(hit)
                lags.append(ego_ch[hit][0] - t)
        wrong = len(ego_ch) - len(used)
        gaps, sp = sorted(st_['gaps']), st_['speeds']
        med = gaps[len(gaps) // 2] if gaps else float('nan')
        print('\n  ── 추적 비교 지표 ──')
        print(f"  대상 번호 {len(st_['ids'])}개 (바뀜 {max(0, len(st_['ids']) - 1)}회): {st_['ids'][:12]}")
        print(f'  앞차 차로 변경 {len(lead_ch)}회 · 따라 옮김 {len(lags)}회'
              + (f' (지연 평균 {sum(lags) / len(lags):.1f} s · 최대 {max(lags):.1f} s)' if lags else '')
              + f' · 앞차 없이 우리만 옮김 {wrong}회')
        if gaps:
            print(f'  차간(범퍼 추정, 붙은 뒤) 중앙 {med:.1f} m · 최소 {gaps[0]:.1f} · 최대 {gaps[-1]:.1f} m'
                  f' · 속도 평균 {sum(sp) / max(1, len(sp)):.1f} m/s (앞차 {a.chase_kmh / 3.6:.1f})')
        # 판정 — 붙은 뒤만 본다. 순간이동 직후의 과속 ABORT · RETURN 은 준비 단계다.
        w, t0 = st_['watch'], st_['near_mono']
        if w is None or t0 is None:
            print('  판정 미달 — 추적이 걸리고 25 m 안으로 붙지 못했다')
            return
        bad_states = sorted({scenarios.STATE_NAMES[x[1]] for x in w.states if x[0] >= t0 and x[1] in (5, 6)})
        hard, prev = 0, False
        for c in w.cmds:
            on = c[0] >= t0 and c[2] >= 0.8
            hard += on and not prev
            prev = on
        due = [(t, lane) for t, lane in lead_ch if t <= st_['last'] - 6.0]
        followed = sum(1 for t, lane in due if any(le == lane and 0.0 <= te - t <= 6.0 for te, le in ego_ch))
        checks = [('따라 옮김', not due or followed == len(due), f'{followed}/{len(due)}'),
                  ('헛 변경', wrong == 0, f'{wrong}회'),
                  ('차간', bool(gaps) and gaps[0] >= 2.0 and med <= 10.0, f'최소 {gaps[0]:.1f} · 중앙 {med:.1f} m' if gaps else '없음'),
                  ('급제동', hard == 0, f'{hard}회'),
                  ('ABORT·RETURN', not bad_states, ' · '.join(bad_states) or '없음')]
        ok = all(c[1] for c in checks)
        print(f"  판정 {'통과' if ok else '미달'} — " + ' · '.join(f"{n} {v}{'' if g else ' ✗'}" for n, g, v in checks))

    return (f'**앞차**(id {vid}, {a.chase_kmh:g} km/h) 가 칼치기하며 달린다 — 우리 차가 **똑같이 칼치기하며** 바짝 붙어 간다',
            during, finish)


CUTS = {
    '추월':     (_cut_overtake,     40, 0.0,  40.0),
    '급제동':   (_cut_brake,        40, 0.0, 250.0),
    '보행자':   (_cut_pedestrian,   40, 0.0, 250.0),
    '회피':     (_cut_avoid,        50, 0.0, 300.0),
    '차선변경': (_cut_lane_change,  55, 0.0, 250.0),
    '추적':     (_cut_chase,        45, 0.0,  25.0),
}


# 컷 동안만 거는 제어 노드 파라미터 — 컷이 끝나면 되돌린다(값, 되돌릴 값).
# 추월은 공격성 5 를 걸던 것을 뺐다 — 5 는 따라가는 시간이 2 초라 '바짝 붙어 몇 초 따라가다' 가 안 나온다.
# 속도차는 앞차를 느리게 묶어(overtake_ratio) 만든다(2026-09-25 사용자).
CUT_PARAMS = {}


def set_param(node, name, value):
    """/control_node 파라미터를 바꾼다 — 서비스를 직접 부른다(ros2 CLI 는 DDS 인덱스가 겹치면 못 붙는다)."""
    import rclpy
    from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
    from rcl_interfaces.srv import SetParameters

    cli = node.create_client(SetParameters, '/control_node/set_parameters')
    if not cli.wait_for_service(timeout_sec=5.0):
        print(f'  !! 파라미터 {name} 를 못 바꿨다 — 제어 노드 서비스가 없다')
        return False
    req = SetParameters.Request(parameters=[Parameter(name=name, value=ParameterValue(
        type=ParameterType.PARAMETER_INTEGER, integer_value=int(value)))])
    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=10.0)   # WSL /mnt/c rclpy 는 3 초로 모자랐다
    ok = fut.result() is not None and all(r.successful for r in fut.result().results)
    print(f'    파라미터 {name} = {value}' + ('' if ok else ' — 거부됨'))
    node.destroy_client(cli)
    return ok


# 순항 · 차로 복귀를 기다리지 않는 컷 — 자차를 스스로 옮겨 놓고 바로 시작한다
NO_WAIT = {'보행자', '추월', '추적'}


def countdown(secs, note):
    """녹화 버튼을 누를 틈을 준다."""
    print(f'\n  ── 화면에 보일 것 ──\n  {note}\n')
    for n in range(int(secs), 0, -1):
        print(f'  녹화 준비 {n} …', flush=True)
        time.sleep(1.0)
    print('  ▶ 지금부터 찍으세요\n', flush=True)


def run_cut(name, stage, args):
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from std_msgs.msg import String
    from eagleeye_msgs.msg import ControlCmd, FollowTarget, PatrolState

    setup, secs, ai_default, lead = CUTS[name]
    secs = args.seconds or secs
    # `--fake-ai` 를 안 주면 컷 기본값이다. 준비 함수도 이 값을 쓰므로 args 에 담아 준다 —
    # args.fake_ai 를 그대로 쓰면 None 이라 f-string 에서 터진다(2026-09-25).
    score = args.fake_ai if args.fake_ai is not None else ai_default
    args.score = score
    args.lead = args.lead_override if args.lead_override else lead
    print(f'\n{"=" * 68}\n● {name}')

    reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.VOLATILE)
    qos = {'state': reliable, 'follow': reliable, 'cmd': reliable, 'lane': reliable,
           'pose': qos_profile_sensor_data}
    msgs = (PatrolState, ControlCmd, FollowTarget, Odometry, String)
    watch = scenarios.Watch(scenarios._make_node(rclpy, msgs, qos), rclpy, msgs, qos)

    if name not in NO_WAIT and not stage.wait_cruising():
        # 그래도 찍는다 — 못 달리는 이유를 화면에서 보는 것도 시연의 일부다.
        print('  !! 순항까지 못 올라왔다 — 순찰을 시작했는지, 시뮬이 KEYBOARD 모드가 아닌지 볼 것')
    stage.plan()
    if name not in NO_WAIT:
        stage.reset_lane(watch.node)

    got = setup(stage, args)
    note, during, finish = (tuple(got) + (None, None))[:3] if isinstance(got, tuple) else (got, None, None)
    for pname, (value, _) in CUT_PARAMS.get(name, {}).items():
        set_param(watch.node, pname, value)
    if name not in NO_WAIT and stage.speed_mps < 8.0:               # 준비하는 사이 서 버렸다 — 다시 순항까지 기다린다
        print(f'  자차가 {stage.speed_mps:.0f} m/s 로 느리다 — 순항까지 기다린다')
        stage.wait_cruising()
    eta = args.lead / max(stage.speed_mps, 1.0)
    print(f'  사건까지 {eta:.0f} 초쯤 (카운트다운 {args.countdown:g} s 뒤로는 '
          f'{max(0.0, eta - args.countdown):.0f} 초) · 컷 길이 {secs:g} 초')
    countdown(args.countdown, note)

    swerve_state, weave_state, began = {}, {'at': time.monotonic()}, time.monotonic()
    last_seen, last_note = None, began
    with scenarios.fake_ai(score, args.ai_codes):
        while rclpy.ok() and time.monotonic() - began < secs:
            rclpy.spin_once(watch.node, timeout_sec=0.1)
            now = time.monotonic()
            stage.swerve_tick(now, swerve_state)
            stage.weave_tick(now, weave_state)
            if watch.poses:
                watch.lats.append(stage.off_route_m(*watch.poses[-1][1:3]))
            if during is not None:
                during(stage, watch, now - began)
            if watch.states and watch.states[-1][1] != last_seen:
                last_seen = watch.states[-1][1]
                print(f'    → [{now - began:4.0f} s] '
                      f'{scenarios.STATE_NAMES.get(last_seen, last_seen)}'
                      + (f' #{watch.states[-1][2]}' if watch.states[-1][2] else ''))
            if watch.lane_reqs and watch.lane_reqs[-1][0] > last_note:
                last_note = watch.lane_reqs[-1][0]
                print(f'    ⇢ [{now - began:4.0f} s] 차선 변경 {watch.lane_reqs[-1][1]}')
            if now - last_note > 2.5 and watch.poses and watch.cmds:
                last_note = now
                off = stage.off_route_m(*watch.poses[-1][1:3])
                sig = {0: '', 1: ' ◀좌', 2: ' 우▶', 3: ' 비상'}.get(watch.cmds[-1][4], '')
                # 앞차가 **실제로** 차로를 옮겼는지도 같이 본다 — 옮기라고 보낸 것과
                # 옮겨진 것은 다르다.
                lead = stage.actor_xy(stage.lead) if stage.lead else None
                off_lead = stage.off_route_m(*lead, who='lead') if lead else None
                near = f' · 앞차 옆 {off_lead:4.1f} m' if off_lead is not None else ''
                if lead:
                    near += f' · 앞차까지 {math.dist(watch.poses[-1][1:3], lead):4.0f} m'
                if off_lead is not None and off_lead > 6.0 and 'told' not in swerve_state:
                    swerve_state['told'] = True
                    print(f'    !! 앞차가 도로를 벗어났다 (옆 {off_lead:.0f} m) — '
                          '--swerve 를 낮출 것. 이 컷은 다시 찍어야 한다')
                print(f'    · [{now - began:4.0f} s] v {watch.poses[-1][3]:5.1f} m/s'
                      f' · brk {watch.cmds[-1][2]:.2f}'
                      + (f' · 옆 {off:4.1f} m' if off is not None else '') + sig + near)
    if finish is not None:
        finish()
    for pname, (_, restore) in CUT_PARAMS.get(name, {}).items():
        set_param(watch.node, pname, restore)
    watch.node.destroy_node()
    print(f'\n  ■ 컷 — 이동 {watch.distance():.0f} m · 최저 {min(watch.speeds() or [0]):.1f} m/s'
          f' · 최대 brk {watch.max_brake():.2f}'
          + (f' · 상태 {" → ".join(scenarios.STATE_NAMES.get(s, "?") for s in _seq(watch))}'
             if len(watch.seen_states) > 1 else ''))
    return True


def _seq(watch):
    out = []
    for _, st, _, _ in watch.states:
        if not out or out[-1] != st:
            out.append(st)
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument('name', nargs='?', help='컷 이름 (--list 로 목록)')
    p.add_argument('--list', action='store_true')
    p.add_argument('--all', action='store_true', help='전부 차례로 — 컷 사이에 엔터를 기다린다')
    p.add_argument('--lead', dest='lead_override', type=float, default=0.0,
                   help='사건이 일어날 자리까지 (m). 비우면 컷마다 정해진 값')
    p.add_argument('--countdown', type=float, default=5.0, help='녹화 준비 카운트다운 (초)')
    p.add_argument('--seconds', type=float, default=0.0, help='컷 길이 — 비우면 컷 기본값')
    p.add_argument('--fake-ai', dest='fake_ai', type=float, default=None, metavar='점수',
                   help='가짜 AI 점수 (0~1). 비우면 컷 기본값 — 추적만 켠다')
    p.add_argument('--ai-codes', dest='ai_codes', default='SWERVE,LANE_CROSS')
    p.add_argument('--block-offset', dest='block_offset', type=float, default=2.6,
                   help='회피 컷에서 선 차를 경로 옆으로 이만큼 비켜 세운다 (m, 왼쪽 +)')
    p.add_argument('--ped-trigger', dest='ped_trigger_m', type=float, default=30.0,
                   help='보행자 컷 — 자차가 횡단보도 이 거리(m) 안에 오면 사람이 건너기 시작한다')
    p.add_argument('--ped-speed', dest='ped_speed', type=float, default=4.0,
                   help='보행자 컷 — 걷는 속도 (km/h — MORAI 걷기 명령 단위)')
    p.add_argument('--ped-curb', dest='ped_curb_m', type=float, default=2.0,
                   help='보행자 컷 — 횡단보도 오른쪽 끝에서 이만큼 밖 인도에 세운다 (m)')
    p.add_argument('--ped-clear', dest='ped_clear_m', type=float, default=3.0,
                   help='보행자 컷 — 건너편 끝에서 이만큼 밖까지 걷고 선다 (m, 1.5 넘게)')
    p.add_argument('--cross-min-mps', dest='cross_min_mps', type=float, default=6.0,
                   help='보행자 컷 — 자차를 옮긴 뒤 이 속도가 붙으면 카운트다운 (m/s)')
    p.add_argument('--cross-runup', dest='cross_runup_m', type=float, default=150.0,
                   help='보행자 컷 — 자차를 횡단보도 이만큼 앞에 놓고 시작한다 (m)')
    p.add_argument('--cross-clear', dest='cross_clear_m', type=float, default=150.0,
                   help='보행자 컷 — 이 거리 안에 신호 횡단보도가 앞서 있으면 그 횡단보도는 쓰지 않는다 (m)')
    p.add_argument('--overtake-kmh', dest='overtake_kmh', type=float, default=45.0,
                   help='추월 컷 — 앞차를 이 속도(km/h)에 묶는다')
    p.add_argument('--chase-kmh', dest='chase_kmh', type=float, default=70.0,
                   help='추적 컷 — 앞차를 이 속도(km/h)에 묶는다')
    p.add_argument('--target-ratio', dest='target_ratio', type=int, default=52,
                   help='추적 컷 — 앞차 속도 = 링크 제한 × 이 %% (52 면 약 75 km/h)')
    p.add_argument('--hop-every', dest='hop_every', type=float, default=6.0,
                   help='추적 컷 — 앞차가 칼치기하는 간격 (초)')
    p.add_argument('--hop-sec', dest='hop_sec', type=float, default=2.0,
                   help='추적 컷 — 앞차가 옆 차로로 옮겨 가는 시간 (초). 짧을수록 급하게 꺾는다')
    p.add_argument('--chase-burst', dest='chase_burst', type=float, default=0.0,
                   help='추적 컷 — 칼치기하며 잠깐 더 내는 속도 (km/h). 0 이면 안 낸다')
    p.add_argument('--traffic', type=int, default=6,
                   help='추적 컷 — 앞차 앞에 깔 주변 차 수(최대 6, 둘씩 한 쌍). 0 이면 앞차가 hop_every 마다 칼치기한다')
    p.add_argument('--traffic-kmh', dest='traffic_kmh', type=float, default=40.0,
                   help='추적 컷 — 주변 차 속도 (km/h)')
    p.add_argument('--cut-ahead', dest='cut_ahead_m', type=float, default=35.0,
                   help='추적 컷 — 앞차가 제 차로 앞 이 거리(중심, m) 안에 느린 차가 오면 옆으로 빠진다')
    p.add_argument('--cutback', dest='cutback_m', type=float, default=20.0,
                   help='추적 컷 — 앞지른 차를 이만큼(중심, m) 앞서면 그 앞으로 끼어든다')
    p.add_argument('--weave', type=float, default=3.4,
                   help='추격 컷에서 앞차가 오갈 옆 차로 폭 (m)')
    p.add_argument('--weave-every', dest='weave_every', type=float, default=9.0,
                   help='추격 컷에서 앞차가 차로를 바꾸는 간격 (초)')
    p.add_argument('--swerve', type=float, default=0.8,
                   help='추격 · 추적 컷에서 앞차를 흔드는 세기. 0.7 은 거의 안 걸리고 0.9 는 도로 밖')
    p.add_argument('--endpoint', default='127.0.0.1:7789')
    p.add_argument('--map', dest='map_name', default=scenarios.DEFAULT_MAP)
    p.add_argument('--mgeo-dir', dest='mgeo_dir', default=None)
    p.add_argument('--vehicle', default='Ego')
    p.add_argument('--id', dest='lead_id', default='lead')
    p.add_argument('--lane-side', dest='lane_side', default='left')
    p.add_argument('--keep', action='store_true', help='끝나고 배우를 치우지 않는다')
    args = p.parse_args()

    if args.list or (not args.name and not args.all):
        print('시연 컷 — 스택이 떠 있는 상태에서 하나씩 찍는다\n')
        for k, (fn, secs, ai, lead) in CUTS.items():
            print(f'  {k:<8} {secs:>4.0f} s  {lead:>4.0f} m   '
                  f'{(fn.__doc__ or "").splitlines()[0].strip()}'
                  f'{"  (가짜 AI)" if ai else ""}')
        print('\n  python3 demo_cuts.py 추월')
        print('  python3 demo_cuts.py --all')
        return 0

    names = list(CUTS) if args.all else [args.name]
    bad = [n for n in names if n not in CUTS]
    if bad:
        print(f'모르는 컷: {", ".join(bad)} — --list 로 확인할 것')
        return 2

    import rclpy
    rclpy.init()
    stage = Stage(args)
    try:
        for i, n in enumerate(names):
            if i and sys.stdin.isatty():
                input('\n  다음 컷을 찍으려면 엔터 — 그만두려면 Ctrl-C ')
            try:
                run_cut(n, stage, args)
            except Exception as exc:                            # noqa: BLE001
                print(f'   !! {n} 중단 — {type(exc).__name__}: {exc}'[:200])
    finally:
        if not args.keep:
            gone = stage.clear()
            print(f'\n정리 — {"치웠다 " + " · ".join(gone) if gone else "치울 것 없음"}')
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())

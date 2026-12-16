# -*- coding: utf-8 -*-
"""센서 브리지 연결 판정 — 지금 상태를 보고 **무엇을 걸어야 하는지**만 정한다 (S15P21A205-197).

MORAI 화면에서 사람이 센서 5개를 Disconnect → Connect 하던 일을 gRPC 로 대신한다.
gRPC 호출은 `sim_bootstrap` 이 하고, 여기는 ROS · protobuf 없이 도는 판정뿐이다.

**무조건 다시 걸면 안 된다.** `SetVehicleNetwork` 는 차량의 제어 입력 경로까지 다시
세워서, 이미 붙어 있는데 부르면 스로틀이 먹지 않는다 — 전속 10 초에 부르지 않으면
88 km/h, 부르면 6.6 km/h 에서 더 오르지 않았다(2026-09-16 실측). 그래서 **지금 주소를
읽어 다를 때만** 건다.

    센서 주소 != 브리지 주소   RELINK   SetVehicleNetwork 3종 + LoadSensorFile
    주소는 맞는데 센서 없음     RELOAD   LoadSensorFile 만 — 제어를 건드리지 않는다
    주소도 맞고 센서도 옴       NONE     아무것도 안 한다
    제어 항목만 다름           (경고)   gRPC 로는 안 바뀐다 — A 화면에서 고쳐야 한다

RELOAD 가 따로 있는 이유는 **연결만으로는 센서가 발행되지 않기 때문**이다. 주소가
맞는데도 수신 0 인 상태가 있고, 그때는 `LoadSensorFile` 한 번으로 살아난다
(2026-09-16 실측 — 연결 31 소켓인데 수신 0, 파일 재적용 뒤 즉시 수신).

제어 두 항목(`/ctrl_cmd` 771 · `/ghost_ctrl_cmd` 2817)은 이 판정에서 제외한다.
`SetVehicleNetwork` 가 성공을 돌려주고도 값이 안 바뀐다 — 2026-09-18 에 두 방식으로
10 회 불렀고 전부 성공 응답에 되읽으면 그대로였다(`docs/서버2대-시뮬제어-분리.md` §1.11).
넣어 두면 영원히 RELINK 가 걸려 주행 중에 제어를 깎는다.
"""

from __future__ import annotations

import socket
from dataclasses import dataclass, field

# 제어 입력 경로. gRPC 로 주소가 안 바뀌는 두 항목이다(모듈 설명 참고).
CONTROL_PROTOCOLS = (771, 2817)

RELINK = 'relink'      # 주소부터 다시 건다 (제어 경로까지 다시 선다 — 주행 중 금지)
RELOAD = 'reload'      # 센서 발행만 되살린다
NONE = 'none'          # 손대지 않는다


@dataclass(frozen=True)
class NetRow:
    """차량 네트워크 설정 한 줄. `GetVehicleNetworkSetting` 응답을 그대로 옮긴 것."""

    protocol: int
    topic: str = ''
    bridge_ip: str = ''
    bridge_port: str = ''

    @property
    def is_control(self) -> bool:
        return self.protocol in CONTROL_PROTOCOLS

    def points_at(self, ip: str, port: str) -> bool:
        return self.bridge_ip == ip and str(self.bridge_port) == str(port)


@dataclass(frozen=True)
class Decision:
    """무엇을 할지와, 사람에게 무엇을 알릴지."""

    action: str = NONE
    reason: str = ''
    # gRPC 로 못 고치는 제어 항목. 비어 있지 않으면 A 화면에서 고쳐야 한다.
    control_stuck: tuple = ()

    @property
    def sets_network(self) -> bool:
        return self.action == RELINK


def decide(rows, bridge_ip, bridge_port, sensor_fresh) -> Decision:
    """지금 설정(`rows`)과 센서 수신 여부를 보고 조치를 정한다.

    `rows` 가 비면 설정을 못 읽은 것이다 — **그때는 아무것도 하지 않는다.** 못 읽은
    것을 "주소가 다르다" 로 읽으면 멀쩡히 달리는 차의 제어를 깎는다.
    """
    rows = list(rows or ())
    if not rows:
        return Decision(NONE, '네트워크 설정을 못 읽었다')

    port = str(bridge_port)
    stuck = tuple(sorted(r.protocol for r in rows
                         if r.is_control and not r.points_at(bridge_ip, port)))

    wrong = [r for r in rows if not r.is_control and not r.points_at(bridge_ip, port)]
    if wrong:
        seen = wrong[0]
        return Decision(
            RELINK,
            '센서 주소가 %s:%s 다 (항목 %d개) — %s:%s 로 바꾼다'
            % (seen.bridge_ip or '-', seen.bridge_port or '-', len(wrong), bridge_ip, port),
            stuck)

    if not sensor_fresh:
        return Decision(RELOAD, '주소는 맞는데 센서가 안 온다 — 센서 파일만 다시 건다', stuck)

    return Decision(NONE, '센서 %s:%s 연결 정상' % (bridge_ip, port), stuck)


def local_ip_for(endpoint, default='127.0.0.1'):
    """시뮬레이터에 닿는 **우리 쪽 주소**. 2대 구성에서 사람이 IP 를 적지 않아도 된다.

    브리지가 도는 기계는 이 프로세스가 도는 기계다. 그래서 시뮬레이터로 나가는
    소켓의 로컬 주소가 곧 MORAI 가 센서를 보내야 할 주소다. UDP 소켓은 `connect`
    해도 패킷을 보내지 않으므로 시뮬레이터에 영향이 없다.

    **WSL 안에서도 바깥 주소가 나온다** — 2026-09-18 실측: 시뮬레이터가
    `192.168.50.1` 일 때 WSL2 안에서 부른 값이 `192.168.50.2`(Windows 쪽 랜선 주소)
    였다. 172.x 가 나오는 구성이라면 그 주소로는 MORAI 가 못 붙으므로 파라미터로
    직접 준다. 찾지 못하면 `default` 다.
    """
    host = str(endpoint or '').rsplit(':', 1)[0].strip('[]')
    if not host:
        return default
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.settimeout(0.5)
        sock.connect((host, 7789))
        found = sock.getsockname()[0]
    except OSError:
        return default
    finally:
        sock.close()
    return found or default


def rows_from_setting(setting, item_kinds):
    """protobuf 응답 → `NetRow` 목록. 읽기만 한다.

    `item_kinds` 는 `actor_enum_pb2.NetworkItemType` 이다. 이 모듈이 protobuf 를
    import 하지 않도록 부르는 쪽에서 넘긴다 — 단위 테스트가 vendor 없이 돈다.
    """
    def name(value):
        return item_kinds.Name(value).replace('NETWORK_ITEM_TYPE_', '')

    rows = []
    for proto in getattr(setting, 'items', ()) or ():
        vals = {}
        for item in getattr(proto, 'items', ()) or ():
            try:
                vals[name(item.type)] = item.value
            except ValueError:            # 모르는 항목 종류는 건너뛴다
                continue
        rows.append(NetRow(protocol=int(getattr(proto, 'protocol', 0)),
                           topic=vals.get('MESSAGE_TOPIC', ''),
                           bridge_ip=vals.get('BRIDGE_IP', ''),
                           bridge_port=vals.get('BRIDGE_PORT', '')))
    return rows

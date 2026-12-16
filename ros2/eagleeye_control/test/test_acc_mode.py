# -*- coding: utf-8 -*-
"""모드별 벤더 ACC (2026-09-22 결정).

**차간은 모드가 정한다** — 순찰 15 m · THW 1.2 s, 추적 5 m · THW 0.45 s. 벤더 ACC 는 차량과
`ego_v·time_gap + 5 m` 를 두고 5 m 안이면 목표 속도를 0 으로 내려서, 추적 목표 갭에 닿는 순간
급제동한다. 그래서 추적 중에는 대상을 ACC 목록에서 뺀다 — 대상은 추종 제어가 맡고 AEB 가 최후
방어선이다. 여기서는 `_acc_tick` 의 판단만 본다(ROS 없이). 노드 인스턴스 대신 자리표를 쓴다.
"""

import unittest

from eagleeye_control.control_node import ControlNode
from eagleeye_control.driving.chase_lock import ChaseLock
from eagleeye_control.driving.lane_occupancy import Track


class Pos:
    def __init__(self, x, y):
        self.x, self.y = x, y


class Obj:
    def __init__(self, name, x=500.0, y=500.0):
        self.name = name
        self.position = Pos(x, y)


class Acc:
    def __init__(self):
        self.time_gap = 0.0


class Driver:
    def __init__(self):
        self.adaptive_cruise_control = Acc()


class Gate:
    def __init__(self, target_id):
        self.target_id = target_id


class Stub:
    """`_acc_tick` 이 건드리는 것만 가진 자리표."""

    def __init__(self, target_id=0, names=()):
        self.driver = Driver()
        self.gate = Gate(target_id)
        self.object_list = [Obj(n) for n in names]
        self.acc_time_gap = 0.8
        self.acc_chase_time_gap = 0.45
        self.chase_lock = ChaseLock()
        self.lane_tracks = []
        self.legacy_tracks, self.legacy_objects, self.legacy_at = [], [], None

    def _now(self):
        return 1.0

    tick = ControlNode._acc_tick
    _legacy_fresh = ControlNode._legacy_fresh
    _safety_tracks = ControlNode._safety_tracks
    _safety_objects = ControlNode._safety_objects


class AccModeTest(unittest.TestCase):

    def test_순찰이면_순찰_차두시간을_쓴다(self):
        node = Stub(target_id=7, names=('lidar#7',))
        node.tick(False)
        self.assertEqual(0.8, node.driver.adaptive_cruise_control.time_gap)

    def test_추적이면_추적_차두시간을_쓴다(self):
        node = Stub(target_id=7, names=('lidar#7',))
        node.tick(True)
        self.assertEqual(0.45, node.driver.adaptive_cruise_control.time_gap)

    def test_순찰이면_대상도_ACC_가_본다(self):
        node = Stub(target_id=7, names=('lidar#7', 'lidar#3'))
        self.assertEqual(['lidar#7', 'lidar#3'], [o.name for o in node.tick(False)])

    def test_추적이면_대상만_뺀다(self):
        node = Stub(target_id=7, names=('lidar#7', 'lidar#3'))
        self.assertEqual(['lidar#3'], [o.name for o in node.tick(True)])

    def test_번호가_겹쳐_보이는_이름은_빼지_않는다(self):
        """'#17' 이 '#7' 로 끝나지 않아야 한다 — endswith 만으로 가르므로."""
        node = Stub(target_id=7, names=('lidar#17', 'radar#7'))
        self.assertEqual(['lidar#17'], [o.name for o in node.tick(True)])

    def test_추적이면_대상_둘레의_새_번호와_중복도_뺀다(self):
        """번호가 바뀐 틱에 같은 앞차가 새 번호로 남아 ACC 가 급제동했다(2026-09-26) — 물체로 쥔 자리 둘레를 뺀다."""
        node = Stub(target_id=7)
        node.chase_lock.update(1.0, 7, [Track(100.0, 0.0, 20.0, 0.0, 7, 'radar', True)])
        node.lane_tracks = [Track(98.0, 0.0, 0.0, 0.0, 233, 'lidar', False)]
        node.object_list = [Obj('radar#41', 101.0, 0.5), Obj('lidar#233', 98.0, 0.0), Obj('radar#9', 160.0, 0.0)]
        self.assertEqual(['radar#9'], [o.name for o in node.tick(True)])

    def test_융합을_켜면_LiDAR_레이더_물체도_ACC_가_본다(self):
        """AI 카메라 융합 트랙은 전방 카메라뿐이다 — 옆 · 뒤의 LiDAR · 레이더 물체를 보태되 번호가 겹치지 않는다."""
        node = Stub(target_id=7, names=('camera_lidar_fused#7', 'camera_lidar_fused#3'))
        node.legacy_objects = [Obj('lidar#1000007', 60.0, 3.8)]
        node.legacy_at = 0.9
        self.assertEqual(['camera_lidar_fused#7', 'camera_lidar_fused#3', 'lidar#1000007'],
                         [o.name for o in node.tick(False)])
        # 추적 중 — 대상 #7 만 빠지고 LiDAR 의 #1000007 은 번호 끝이 달라 남는다
        self.assertEqual(['camera_lidar_fused#3', 'lidar#1000007'], [o.name for o in node.tick(True)])

    def test_대상이_없으면_목록을_그대로_준다(self):
        node = Stub(target_id=0, names=('lidar#3',))
        self.assertEqual(['lidar#3'], [o.name for o in node.tick(True)])


if __name__ == '__main__':
    unittest.main()

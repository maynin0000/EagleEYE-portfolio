"""판단 노드 지령 게이트 — 제어 노드가 지금 주행해도 되는지. ROS 없이 돈다.

제어 노드는 /decision/target 의 mode 가 PATROL · RETURN · FOLLOW 이고 그 지령이 timeout_sec 안에
도착했을 때만 주행한다. 나머지는 전부 제동이다.

  지령을 한 번도 못 받았다      '판단 지령 없음'      판단 노드가 안 떴다
  마지막 지령이 오래됐다        '판단 지령 끊김 N s'  판단 노드가 죽었거나 DDS 가 끊겼다
  mode 가 주행 모드가 아니다   '판단 HOLD' 등        판단 노드가 세웠다(ABORT · 경로 없음 ·
                                                   측위 끊김)

**경로 이탈·과속 판정은 여기 없다.** 판단 노드 몫이다. 제어 노드는 그 결과(mode)와
판단 노드가 살아 있는지(도착 시각)만 본다. 마지막 PATROL 을 믿고 계속 달리지 않는다.

시각은 부르는 쪽이 준다(time.monotonic). 헤더 시각은 판단 노드의 시계라 쓰지 않는다.
"""

# FollowTarget.mode (ICD §3.5). 메시지를 import 하지 않아 eagleeye_msgs 없이 테스트가
# 돈다. 값이 메시지 상수와 같은지는 test_decision_gate 가 본다.
MODE_PATROL = 0
MODE_FOLLOW = 1
MODE_RETURN = 3
MODE_NAMES = {0: 'PATROL', 1: 'FOLLOW', 2: 'HOLD', 3: 'RETURN'}
# 이 모드면 주행한다. RETURN 은 천천히 경로에 다시 붙고(control_node · return.*), FOLLOW 는 대상과의 갭으로
# 목표 속도 상한만 바꾼다(driving/follow.py · S15P21A205-98).
DRIVING_MODES = (MODE_PATROL, MODE_RETURN, MODE_FOLLOW)

# PatrolState.state (명세 §3.7-(1)). 판단 상태 전이를 로그에 찍을 때 쓴다.
STATE_ABORT = 6
STATE_NAMES = {0: 'PATROL', 1: 'OBSERVE', 2: 'REPORT', 3: 'TRACKING',
               4: 'HANDOVER', 5: 'RETURN', 6: 'ABORT'}


class DecisionGate:

    def __init__(self, timeout_sec=1.0):
        self.timeout_sec = float(timeout_sec)
        self.mode = None
        self.received_at = None
        # FOLLOW 대상 — 판단 노드가 준 번호 · 차간거리 · 속도. 다른 모드에서는 0 이다.
        self.target_id = 0
        self.desired_gap = 0.0
        self.desired_speed = 0.0

    def update(self, mode, now, target_id=0, desired_gap=0.0, desired_speed=0.0):
        """/decision/target 이 도착했다."""
        self.mode = int(mode)
        self.received_at = now
        self.target_id = int(target_id)
        self.desired_gap = float(desired_gap)
        self.desired_speed = float(desired_speed)

    def blocked(self, now):
        """주행하면 안 되는 이유. 주행해도 되면 None."""
        if self.received_at is None:
            return '판단 지령 없음'
        age = now - self.received_at
        if age > self.timeout_sec:
            return f'판단 지령 끊김 {age:.1f} s'
        if self.mode not in DRIVING_MODES:
            return f'판단 {MODE_NAMES.get(self.mode, self.mode)}'
        return None

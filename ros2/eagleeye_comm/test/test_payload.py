# -*- coding: utf-8 -*-
"""관제로 보낼 값 (S15P21A205-199).

여기서 지키는 것은 **백엔드 zod 스키마를 통과하는 payload** 다
(`backend/src/realtime/contracts.ts`). 스키마가 `.strict()` 라 모르는 키 하나에도 전부 거절된다 —
증상은 관제 화면이 비는 것뿐이라 찾기 어렵다.
"""

import datetime
import re
import unittest

from eagleeye_comm import payload
from eagleeye_comm.payload import (ERROR, IDLE, PATROLLING, RETURNING, STATE_ABORT, STATE_HANDOVER,
                                   STATE_OBSERVE, STATE_PATROL, STATE_REPORT, STATE_RETURN,
                                   STATE_TRACKING, TRACKING)

# zod `datetime({offset: true})` 가 받는 모양 — offset 이 없으면 거절된다.
ISO_OFFSET = re.compile(r'^\d{4}-\d{2}-\d{2}T\d{2}:\d{2}:\d{2}\.\d+[+-]\d{2}:\d{2}$')
UUID4 = re.compile(r'^[0-9a-f]{8}-[0-9a-f]{4}-4[0-9a-f]{3}-[89ab][0-9a-f]{3}-[0-9a-f]{12}$')


class EnvelopeTest(unittest.TestCase):

    def test_봉투는_uuid_와_offset_시각을_붙인다(self):
        got = payload.envelope('vehicle.heartbeat', {'vehicle_code': 'PV_001'})
        self.assertEqual({'type', 'message_id', 'sent_at', 'data'}, set(got))
        self.assertRegex(got['message_id'], UUID4)
        self.assertRegex(got['sent_at'], ISO_OFFSET)

    def test_message_id_는_메시지마다_다르다(self):
        """백엔드가 60 초 동안 message_id 로 중복을 거른다 — 같으면 뒤엣것이 사라진다."""
        ids = {payload.heartbeat('PV_001')['message_id'] for _ in range(50)}
        self.assertEqual(50, len(ids))

    def test_naive_시각도_offset_을_붙여_낸다(self):
        got = payload.now_iso(datetime.datetime(2026, 9, 18, 10, 30, 1, 250000))
        self.assertRegex(got, ISO_OFFSET)


class StatusTest(unittest.TestCase):

    def test_우리_일곱을_백엔드_다섯으로(self):
        self.assertEqual(PATROLLING, payload.operating_status(STATE_PATROL))
        self.assertEqual(PATROLLING, payload.operating_status(STATE_OBSERVE))
        self.assertEqual(PATROLLING, payload.operating_status(STATE_REPORT))
        self.assertEqual(TRACKING, payload.operating_status(STATE_TRACKING))
        self.assertEqual(TRACKING, payload.operating_status(STATE_HANDOVER))
        self.assertEqual(RETURNING, payload.operating_status(STATE_RETURN))
        self.assertEqual(ERROR, payload.operating_status(STATE_ABORT))

    def test_판단_상태가_없으면_IDLE(self):
        self.assertEqual(IDLE, payload.operating_status(None))

    def test_모르는_상태는_ERROR(self):
        """메시지에 상태가 늘었는데 여기를 안 고친 경우 — 순찰 중으로 보이면 안 된다."""
        self.assertEqual(ERROR, payload.operating_status(99))


class TrackLabelTest(unittest.TestCase):

    def test_숫자를_백엔드_문자열로(self):
        self.assertEqual('TRACK-17', payload.track_label(17))

    def test_대상이_없으면_None(self):
        """백엔드는 빈 문자열을 거절한다(min(1)). 0 은 '대상 없음' 이다."""
        for empty in (0, None, '', 'x'):
            self.assertIsNone(payload.track_label(empty))


class UnitTest(unittest.TestCase):

    def test_속도는_kph(self):
        self.assertAlmostEqual(36.0, payload.kph(10.0))

    def test_후진도_크기로_낸다(self):
        """백엔드가 nonnegative 라 음수를 보내면 메시지 전체가 거절된다."""
        self.assertAlmostEqual(7.2, payload.kph(-2.0))

    def test_속도를_모르면_None(self):
        self.assertIsNone(payload.kph(None))

    def test_위험_등급_경계는_판단_노드와_같다(self):
        self.assertEqual('LOW', payload.risk_level(24.9))
        self.assertEqual('MEDIUM', payload.risk_level(25.0))    # OBSERVE 임계
        self.assertEqual('MEDIUM', payload.risk_level(64.9))
        self.assertEqual('HIGH', payload.risk_level(65.0))      # REPORT 임계
        self.assertEqual('LOW', payload.risk_level(None))


class ReasonTest(unittest.TestCase):

    def test_방금_명령을_받았으면_COMMAND(self):
        got = payload.change_reason(STATE_PATROL, STATE_RETURN, since_command_sec=0.4)
        self.assertEqual(payload.REASON_COMMAND, got)

    def test_오래된_명령은_이유가_아니다(self):
        got = payload.change_reason(STATE_TRACKING, STATE_RETURN, since_command_sec=600.0)
        self.assertEqual(payload.REASON_TARGET_LOST, got)

    def test_스스로_쫓기_시작하면_AUTO_TRACKING(self):
        got = payload.change_reason(STATE_OBSERVE, STATE_TRACKING, since_command_sec=None)
        self.assertEqual(payload.REASON_AUTO_TRACKING, got)

    def test_ABORT_는_SAFETY_STOP(self):
        got = payload.change_reason(STATE_PATROL, STATE_ABORT, since_command_sec=None)
        self.assertEqual(payload.REASON_SAFETY_STOP, got)

    def test_쫓다가_복귀하면_TARGET_LOST(self):
        got = payload.change_reason(STATE_HANDOVER, STATE_PATROL, since_command_sec=None)
        self.assertEqual(payload.REASON_TARGET_LOST, got)


class TelemetryTest(unittest.TestCase):

    def test_필드가_계약_그대로다(self):
        got = payload.telemetry('PV_001', STATE_PATROL, 0, 12.5, x=108.2, y=1184.7,
                                heading_rad=1.52)
        self.assertEqual('vehicle.telemetry', got['type'])
        self.assertEqual({'vehicle_code', 'operating_status', 'target_track_id', 'speed_kph',
                          'x', 'y', 'heading_rad'}, set(got['data']))
        self.assertEqual(PATROLLING, got['data']['operating_status'])
        self.assertIsNone(got['data']['target_track_id'])
        self.assertAlmostEqual(45.0, got['data']['speed_kph'])

    def test_측위_전에는_좌표가_None(self):
        """0 을 보내면 관제 지도에서 차가 맵 밖(K-City 는 x −141~215 · y 956~1916)으로 튄다."""
        got = payload.telemetry('PV_001', None, 0, None)
        self.assertIsNone(got['data']['x'])
        self.assertIsNone(got['data']['y'])
        self.assertEqual(IDLE, got['data']['operating_status'])


class StatusChangedTest(unittest.TestCase):

    def test_TRACKING_이면_대상_번호가_찬다(self):
        got = payload.status_changed('PV_001', STATE_TRACKING, 17, payload.REASON_AUTO_TRACKING)
        self.assertEqual(TRACKING, got['data']['operating_status'])
        self.assertEqual('TRACK-17', got['data']['target_track_id'])

    def test_대상_없는_TRACKING_은_낮춰_보낸다(self):
        """백엔드 superRefine 이 대상 없는 TRACKING 을 거절한다 — 메시지 전체가 사라지는 대신
        PATROLLING 으로 낮춘다. 다음 telemetry 가 곧 고친다."""
        got = payload.status_changed('PV_001', STATE_TRACKING, 0, payload.REASON_TARGET_LOST)
        self.assertEqual(PATROLLING, got['data']['operating_status'])
        self.assertIsNone(got['data']['target_track_id'])

    def test_event_id_가_없으면_None(self):
        got = payload.status_changed('PV_001', STATE_PATROL, 0, payload.REASON_COMMAND, '')
        self.assertIsNone(got['data']['event_id'])


class TargetsTest(unittest.TestCase):

    def test_대상_한_대(self):
        entry = payload.target_entry(17, 74.2, speed_mps=18.9)
        got = payload.targets('PV_001', [entry])
        self.assertEqual('target.risk_updated', got['type'])
        self.assertEqual(1, len(got['data']['targets']))
        self.assertEqual('HIGH', got['data']['targets'][0]['risk_level'])
        self.assertAlmostEqual(68.04, got['data']['targets'][0]['speed_kph'])

    def test_번호_없는_트랙은_빠진다(self):
        self.assertIsNone(payload.target_entry(0, 30.0))
        got = payload.targets('PV_001', [None, payload.target_entry(0, 30.0)])
        self.assertEqual([], got['data']['targets'])

    def test_점수는_0_100_안으로_자른다(self):
        """백엔드가 min(0).max(100) 이라 벗어나면 메시지가 거절된다."""
        self.assertEqual(100.0, payload.target_entry(3, 140.0)['risk_score'])
        self.assertEqual(0.0, payload.target_entry(3, -5.0)['risk_score'])

    def test_안_주는_값은_키_자체가_없다(self):
        """`.strict()` 는 모르는 키를 거절하지만, optional 키는 없어도 된다."""
        entry = payload.target_entry(3, 10.0)
        self.assertEqual({'track_id', 'risk_score', 'risk_level'}, set(entry))


if __name__ == '__main__':
    unittest.main()


def _첫보고():
    return payload.change_reason(None, payload.STATE_PATROL, None)


class FirstReportTest(unittest.TestCase):
    """노드가 막 떴을 때 — ERROR 로 내면 관제에 '오류로 순찰 시작' 으로 보인다."""

    def test_첫_상태_보고는_ERROR_가_아니다(self):
        self.assertNotEqual(payload.REASON_ERROR, _첫보고())

    def test_첫_상태_보고는_COMMAND(self):
        self.assertEqual(payload.REASON_COMMAND, _첫보고())


def test_control_panel_stop_reports_idle():
    """관제가 세운 차는 IDLE 이다 — 순찰을 멈춰도 state 는 STATE_PATROL 이라 그대로 보내면
    PATROLLING 으로 나가고, STOP_PATROLLING 이 늘 STATE_NOT_CONFIRMED 로 실패한다(2026-09-22 실측)."""
    assert payload.operating_status(payload.STATE_PATROL) == payload.PATROLLING
    assert payload.operating_status(payload.STATE_PATROL, payload.HOLD_STOPPED) == payload.IDLE
    # 다른 이유로 선 것은 순찰 중이다 — 경로 생성 대기 · 신호 대기
    assert payload.operating_status(payload.STATE_PATROL, '경로 없음') == payload.PATROLLING


def test_stopped_status_flows_into_telemetry_and_status_changed():
    tele = payload.telemetry('PV_001', payload.STATE_PATROL, 0, 0.0,
                             hold_reason=payload.HOLD_STOPPED)
    assert tele['data']['operating_status'] == payload.IDLE
    changed = payload.status_changed('PV_001', payload.STATE_PATROL, 0, payload.REASON_COMMAND,
                                     hold_reason=payload.HOLD_STOPPED)
    assert changed['data']['operating_status'] == payload.IDLE


def test_control_panel_stop_is_a_command_not_an_error():
    """관제가 세운 차의 사유는 COMMAND 다 — ERROR 로 내면 화면에 '오류로 정지' 로 보인다(2026-09-22 실측)."""
    # 명령 창(5 s)을 놓쳐도 COMMAND
    assert payload.change_reason(payload.STATE_PATROL, payload.STATE_PATROL,
                                 since_command_sec=60.0,
                                 hold_reason=payload.HOLD_STOPPED) == payload.REASON_COMMAND
    # 다른 이유로 선 것은 종전 판정 그대로
    assert payload.change_reason(payload.STATE_TRACKING, payload.STATE_RETURN,
                                 since_command_sec=60.0,
                                 hold_reason='경로 없음') == payload.REASON_TARGET_LOST

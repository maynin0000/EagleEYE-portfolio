# -*- coding: utf-8 -*-
"""센서 원본 캡처 — **시나리오 노드와 다른 프로세스에서 돈다.**

시나리오 노드가 `python -m eagleeye_scenario.capture` 로 띄우고 SIGTERM 으로
내린다. 한 프로세스에 합치지 않은 이유는 패키지 README 가 웹과 주행을 나눈 것과
같다.

| | 노드 안 스레드 | 별도 프로세스 (채택) |
|---|---|---|
| 30 Hz 제어 루프 | 초당 2 MB I/O 가 같은 GIL | 영향 없음 |
| 장애 격리 | 캡처 예외가 주행을 끊는다 | 캡처만 죽는다 |

실측 — 48.7초 주행에 약 95 MB 가 남는다.
"""
from .udp_capture import UdpCapture, capture_summary

__all__ = ['UdpCapture', 'capture_summary']

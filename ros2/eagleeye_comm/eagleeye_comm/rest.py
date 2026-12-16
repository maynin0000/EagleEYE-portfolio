# -*- coding: utf-8 -*-
"""백엔드 내부 REST — 확답이 필요한 것만 이리로 간다 (S15P21A205-200).

명세 14 §8 — "확답이 필요한 관제 결정과 명령 결과는 REST 만 사용한다." Socket.IO 는
흘려보내는 상태(heartbeat · telemetry)고, **명령 결과처럼 잃으면 안 되는 것**은 REST 다.

**주행을 막지 않는다.** 한 번 실패하면 그걸로 끝낸다 — 재시도 루프를 돌리지 않는다.
백엔드가 제한 시간(시작 30 s · 복귀 90 s · 정지 30 s) 안에 결과를 못 받으면 스스로
timeout 처리하고, 우리는 다음 명령을 정상으로 받는다. 여기서 오래 붙들면 ROS 콜백이
막혀 관제 연동이 아니라 **주행이 상한다.**
"""

from __future__ import annotations

import json

# 한 번 호출에 쓸 시간(초). ROS 타이머 콜백에서 부르므로 짧게 둔다.
TIMEOUT_SEC = 5.0


def _load():
    try:
        import requests
    except ImportError:
        return None
    return requests


class BackendRest:
    """내부 토큰으로 백엔드에 POST 한다. 어떤 실패도 예외로 올리지 않는다."""

    def __init__(self, base_url, token, logger=None, timeout=TIMEOUT_SEC):
        self.base_url = str(base_url or '').rstrip('/')
        self.token = token
        self.logger = logger
        self.timeout = float(timeout)
        self.sent = 0
        self.failed = 0
        self.last_error = ''
        self._module = _load()

    @property
    def available(self):
        return self._module is not None and bool(self.base_url)

    def _warn(self, msg):
        if self.logger:
            self.logger.warn(msg)
        else:
            print(msg)

    def post(self, path, body):
        """성공하면 True. **실패해도 다시 시도하지 않는다**(모듈 설명)."""
        if self._module is None:
            self.last_error = 'requests 없음'
            self.failed += 1
            return False
        if not self.base_url:
            self.last_error = 'backend.url 이 비었다'
            self.failed += 1
            return False
        url = self.base_url + path
        try:
            res = self._module.post(
                url, data=json.dumps(body, ensure_ascii=False).encode('utf-8'),
                headers={'Content-Type': 'application/json',
                         'X-Internal-Token': self.token},
                timeout=self.timeout)
        except Exception as exc:                            # noqa: BLE001
            self.last_error = f'{type(exc).__name__}: {str(exc)[:80]}'
            self.failed += 1
            self._warn(f'[Gateway] REST 실패 {path} — {self.last_error}')
            return False
        if 200 <= res.status_code < 300:
            self.sent += 1
            return True
        # 409 는 "반대 결과로 뒤집으려 했다" 는 뜻이다(명세 14 §7.4). 우리 판정이 틀렸다는
        # 신호라 그대로 남긴다 — 덮어쓰기를 다시 시도하지 않는다.
        #
        # **오류 코드를 같이 남긴다**(2026-09-23). 백엔드는 한 상태 코드에 사유를 여럿 둔다 — 409 만 해도
        # NO_ACTIVE_SESSION · DUPLICATE_OPEN_EVENT · EVENT_ID_CONFLICT 셋이고, 400 도 스키마 · evidence ·
        # 크기로 갈린다(backend/src/lib/http.ts). 'HTTP 409' 만 찍으면 무엇을 고쳐야 할지 알 수 없다.
        self.last_error = f'HTTP {res.status_code}{_why(res)}'
        self.failed += 1
        self._warn(f'[Gateway] REST 거절 {path} — {self.last_error}')
        return False


def _why(res):
    """응답 본문에서 오류 코드 · 메시지를 뽑는다 — 없으면 빈 문자열."""
    try:
        data = res.json()
    except Exception:                                       # noqa: BLE001
        text = (getattr(res, 'text', '') or '')[:120]
        return f' {text}' if text else ''
    error = data.get('error') if isinstance(data, dict) else None
    if not isinstance(error, dict):
        return ''
    code = error.get('code') or ''
    message = error.get('message') or ''
    detail = ' · '.join(part for part in (code, message) if part)
    return f' ({detail})' if detail else ''

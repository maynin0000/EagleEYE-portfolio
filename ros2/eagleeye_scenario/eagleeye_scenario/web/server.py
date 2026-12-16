# -*- coding: utf-8 -*-
"""관리 페이지 HTTP 서버 — 표준 라이브러리만 쓴다.

`disturb_lab.py` 가 쓰는 것과 같은 방식이다. 빌드 도구도, 외부 의존성도 없이
`ros2 run` 한 줄로 뜨는 것이 목적이다. 프런트엔드는 `static/` 의 정적 파일 셋이고
모든 판단은 서버가 한다 — 브라우저는 클릭 좌표를 보내고 결과를 그리기만 한다.

포트는 8820 을 기본으로 쓴다. 팀의 다른 도구와 겹치지 않게 정한 값이다.
    8800  tools/morai-grpc-tester/app.py
    8810  tools/morai-grpc-tester/scenarios/disturb_lab.py
    8820  여기

단독 실행 (시뮬레이터·ROS 없이 화면만 확인)
    python -m eagleeye_scenario.web.server --dry-run
"""
from __future__ import annotations

import argparse
import json
import mimetypes
import os
import posixpath
import sys
import threading
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

from ..mgeo.graph import MGeoError
from ..runtime import batch as batchmod
from ..runtime import traffic as trafficmod
from ..runtime import config as cfgmod
from ..runtime import kinds as kindsmod
from ..runtime import patrol_courses as patrolmod
from ..runtime import signals as signalsmod
from ..runtime.app import ScenarioApp

STATIC_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'static')
DEFAULT_PORT = 8820


class Handler(BaseHTTPRequestHandler):
    server_version = 'EagleEyeScenario/0.1'
    app: ScenarioApp = None        # serve() 가 주입한다

    def log_message(self, fmt, *args):
        # 상태 폴링이 초당 몇 번씩 돈다. 접근 로그는 끈다.
        pass

    # ── 응답 도우미 ─────────────────────────────────────────
    def _send(self, body, content_type, status=200):
        if isinstance(body, str):
            body = body.encode('utf-8')
        self.send_response(status)
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionAbortedError):
            # 브라우저가 탭을 닫거나 새로고침하면 흔히 난다. 서버는 살아 있어야 한다.
            pass

    def _json(self, obj, status=200):
        self._send(json.dumps(obj, ensure_ascii=False),
                   'application/json; charset=utf-8', status)

    def _body(self):
        length = int(self.headers.get('Content-Length') or 0)
        if not length:
            return {}
        try:
            raw = self.rfile.read(length).decode('utf-8')
        except UnicodeDecodeError:
            # 브라우저는 항상 UTF-8 로 보낸다. 여기 걸리는 것은 curl 같은 도구를
            # 윈도우 콘솔(cp949)에서 쓴 경우다. 500 이 아니라 원인을 돌려준다.
            raise cfgmod.ConfigError('요청 본문이 UTF-8 이 아니다')
        try:
            return json.loads(raw)
        except ValueError:
            raise cfgmod.ConfigError('JSON 을 읽을 수 없다')

    def _static(self, path):
        rel = posixpath.normpath(path).lstrip('/')
        if rel in ('', '.'):
            rel = 'index.html'
        full = os.path.normpath(os.path.join(STATIC_DIR, rel))
        # STATIC_DIR 밖으로 나가는 경로는 거부한다
        if not full.startswith(STATIC_DIR) or not os.path.isfile(full):
            return self._json({'error': '없는 파일이다: %s' % rel}, 404)
        ctype = mimetypes.guess_type(full)[0] or 'application/octet-stream'
        if ctype.startswith('text/') or ctype in ('application/javascript',
                                                  'application/json'):
            ctype += '; charset=utf-8'
        with open(full, 'rb') as f:
            self._send(f.read(), ctype)

    # ── 라우팅 ──────────────────────────────────────────────
    def do_GET(self):                                      # noqa: N802
        parsed = urlparse(self.path)
        path = parsed.path
        app = self.app
        try:
            if path == '/api/bootstrap':
                return self._json({
                    'config': app.config_view(),
                    'route': app.route_view(),
                    'maps': app.available_maps(),
                    'presets': app.presets.list(),
                    'disturbance_types': cfgmod.DISTURBANCE_TYPES,
                    'zone_defaults': cfgmod.ZONE_DEFAULTS,
                    'modes': cfgmod.MODES,
                    'npc_kinds': cfgmod.NPC_KINDS,
                    'arrival_actions': cfgmod.ARRIVAL_ACTIONS,
                    # NPC 겉모습. 화면은 이 두 표로 드롭다운을 그린다 —
                    # 차종·색이 늘어도 UI 를 고치지 않는다.
                    'npc_models': cfgmod.NPC_MODELS,
                    # 동행 차량 최대 대수. 틱 예산이 정하는 값이라 화면이
                    # 그대로 안내한다 (`config.MAX_ESCORTS`).
                    'max_escorts': cfgmod.MAX_ESCORTS,
                    'npc_colors': cfgmod.NPC_COLORS,
                    'weather_types': cfgmod.WEATHER_TYPES,
                    # 대량 수집 — 유형 목록과 유형별 변동 요소. **화면은 이 값으로
                    # 그린다**, 그래서 유형을 늘려도 UI 를 고치지 않는다
                    # (`runtime/kinds.py` 머리말).
                    'collection_kinds': kindsmod.describe(),
                    'batch_defaults': batchmod.BATCH_DEFAULTS,
                    # 주변 트래픽을 못 놓은 까닭의 이름표. 화면이 그대로 쓴다 —
                    # 까닭이 늘어도 UI 를 고치지 않는다.
                    'traffic_skips': trafficmod.SKIP_LABELS,
                    # 신호등 색 버튼. 화면은 이 목록으로 그린다
                    # (`runtime/signals.SIGNAL_COLORS`).
                    'signal_colors': signalsmod.SIGNAL_COLORS,
                    # 차량 큐 — 트리거·동작·외부 신호 이름. 위의 표들과 같은
                    # 규약이다: 화면은 이것으로 그리므로 종류를 늘려도 UI 를
                    # 고치지 않는다 (`runtime/cues.py`).
                    'cue_triggers': cfgmod.CUE_TRIGGERS,
                    'cue_actions': cfgmod.CUE_ACTIONS,
                    'external_names': cfgmod.EXTERNAL_NAMES,
                    'link': app.control_link.view(),
                    'state': app.state(),
                })
            if path == '/api/map':
                name = (parse_qs(parsed.query).get('name') or [None])[0]
                return self._json(app.map_data(name))
            if path == '/api/state':
                return self._json(app.state())
            if path == '/api/route':
                return self._json(app.route_view())
            if path == '/api/presets':
                return self._json(app.presets.list())
            if path == '/api/batch':
                return self._json(app.batch.state())
            if path == '/api/signals':
                return self._json(app.signals_view())

            if path == '/api/signal/plan':
                return self._json(app.signal_plan_view())
            if path == '/api/cues':
                return self._json(app.cue_view())
            # PATROL 순찰 루트 — 코스 표 목록 (`runtime/patrol_courses.py`).
            if path == '/api/link':
                return self._json(app.control_link.view())
            if path == '/api/patrol-route/list':
                return self._json(app.patrol_courses.list(app.config['map']))
            if path.startswith('/api/'):
                return self._json({'error': '없는 API 다: %s' % path}, 404)
            return self._static(path)
        except Exception as exc:                           # noqa: BLE001
            return self._fail(exc)

    def do_POST(self):                                     # noqa: N802
        path = urlparse(self.path).path
        app = self.app
        try:
            body = self._body()

            if path == '/api/route':
                # 두 가지 모양을 받는다. `points` 는 경유 경로가 쓰는 점열이고
                # (앞이 출발 · 뒤가 도착 · 사이가 경유점), `start`/`goal` 은
                # 지금까지의 두 점 모양이다. **둘 다 받는 까닭**은 저장해 둔
                # 프리셋과 기존 화면이 그대로 돌아야 하기 때문이다.
                points = body.get('points')
                if points is not None:
                    if not isinstance(points, list):
                        raise cfgmod.ConfigError('points 는 좌표 목록이어야 한다')
                    return self._json(app.set_via_route(points))
                start, goal = body.get('start'), body.get('goal')
                if not start or not goal:
                    raise cfgmod.ConfigError('출발과 도착 좌표가 모두 필요하다')
                vias = body.get('vias')
                if vias:
                    return self._json(
                        app.set_via_route([start] + list(vias) + [goal]))
                return self._json(app.set_route(start, goal))

            if path == '/api/route/clear':
                app.clear_route()
                return self._json({'ok': True, 'route': None})

            if path == '/api/reachable':
                xy = body.get('point')
                if not xy:
                    raise cfgmod.ConfigError('좌표가 필요하다')
                return self._json({'links': app.reachable_links(xy)})

            if path == '/api/config':
                return self._json(app.update_config(body))

            if path == '/api/zones/add':
                return self._json({'zones': app.add_zone(body)})

            if path == '/api/zones/remove':
                return self._json({'zones': app.remove_zone(int(body.get('index', -1)))})

            if path == '/api/zones/clear':
                return self._json({'zones': app.clear_zones()})

            if path == '/api/npcs/add':
                return self._json({'npcs': app.add_npc(body)})

            # NPC 를 지우면 그 차를 몰던 큐가 사라지고 뒤의 큐는 번호가 밀린다
            # (`app._shift_cue_targets`). 그래서 **큐 목록도 같이 싣는다** —
            # 화면이 따로 다시 받지 않아도 두 목록이 어긋나지 않는다.
            if path == '/api/npcs/remove':
                npcs = app.remove_npc(int(body.get('index', -1)))
                return self._json({'npcs': npcs, 'cues': app.cue_view()})

            # 동행 차량 — **우리가 모는 주변 차량** (`runtime/escorts.py`).
            # NPC 와 다른 목록이라 다른 길을 쓴다. 큐는 NPC 만 가리키므로
            # 여기서는 같이 싣지 않는다.
            if path == '/api/escorts/add':
                return self._json({'escorts': app.add_escort(body)})

            if path == '/api/escorts/remove':
                return self._json({'escorts': app.remove_escort(
                    int(body.get('index', -1)))})

            if path == '/api/escorts/clear':
                return self._json({'escorts': app.clear_escorts()})

            if path == '/api/npcs/clear':
                return self._json({'npcs': app.clear_npcs(), 'cues': app.cue_view()})

            # ── 차량 큐 ──
            if path == '/api/cues/add':
                return self._json({'cues': app.add_cue(body)})

            if path == '/api/cues/remove':
                return self._json({'cues': app.remove_cue(int(body.get('index', -1)))})

            if path == '/api/cues/clear':
                return self._json({'cues': app.clear_cues()})

            # 외부 신호 — 시연 9~10단계의 진입점이다. 관리 페이지 버튼이 부르고,
            # 관제 연동은 같은 `app.fire_cue` 를 안에서 부른다(`runtime/control_link.py`
            # → `runtime/runner.fire_external`).
            if path == '/api/cue/fire':
                return self._json(app.fire_cue(body.get('name')))

            # 추적 카드의 「지금 SUSPECT 추적」 — 구간과 상관없이 판단 노드에 힌트를 한 번 보낸다.
            if path == '/api/track/now':
                return self._json(app.track_now())

            # 추적 카드의 「AI 의심 · 확정」 — 관제 표시 모의 AI 단계를 구간과 상관없이 올린다(demo_monitor:=true).
            if path == '/api/ai/stage':
                return self._json(app.ai_stage(body.get('stage')))

            # ── 신호등 ──
            # `pick` 은 지도에서 찍은 자리를 신호 하나로 옮긴다. 시뮬레이터가 없어도
            # 되므로 dry-run 에서도 어떤 신호를 집는지 확인할 수 있다.
            if path == '/api/signal/pick':
                return self._json(app.signal_at(body.get('position') or [0, 0]))

            if path == '/api/signal':
                return self._json(app.set_signal(
                    body.get('id'), body.get('color'),
                    sibling=bool(body.get('sibling'))))

            if path == '/api/signal/release':
                return self._json(app.release_signal(body.get('id')))

            # 켜 둔 동안만 신호 색을 읽는다 (`runtime/signals` 머리말).
            if path == '/api/signal/watch':
                return self._json(app.watch_signals(bool(body.get('on'))))

            # 신호 계획 — SUSPECT 근접으로 발동 (`runtime/signal_plan.py`).
            if path == '/api/signal/plan':
                if body.get('index') is not None:
                    return self._json(
                        app.remove_signal_plan(int(body['index'])))
                if 'plans' in body:
                    return self._json(app.set_signal_plan(body.get('plans')))
                if body.get('clear'):
                    return self._json(app.clear_signal_plan())
                return self._json(app.add_signal_plan(body))

            # ── 관제 연동 (S15P21A205-136 4단계) ── `enabled` · `preset` (`runtime/control_link.py`).
            if path == '/api/link':
                return self._json(app.control_link.configure(body))

            # ── PATROL 순찰 루트 (S15P21A205-136) ──
            # SUSPECT 경로(`/api/route`)와 상태를 나눈다 — 같은 경로 객체를 쓰면
            # 시나리오 저장·불러오기가 순찰 코스를 덮는다. 코스는 지금 화면의 맵에서 짠다.
            # `build` 는 그리기만 하고 아무 데도 남기지 않는다. `send` 는 달리는 판단에,
            # `save` 는 코스 표 파일에 — 둘 다 같은 번호가 있으면 409 로 되묻는다.
            if path.startswith('/api/patrol-route/'):
                courses, map_name = app.patrol_courses, app.config['map']
                action = path[len('/api/patrol-route/'):]
                if action == 'build':
                    points = body.get('points')
                    if not isinstance(points, list):
                        raise cfgmod.ConfigError('points 는 좌표 목록이어야 한다')
                    return self._json(courses.build(map_name, points))
                # 출발 위치 — `start` 는 찍은 점을 코스에 붙여 돌려주기만 한다. `place` 는 차를 지금 옮긴다.
                if action == 'start':
                    return self._json(courses.pick_start(map_name, body))
                if action in ('send', 'save', 'load', 'delete', 'place'):
                    return self._json(getattr(courses, action)(map_name, body))

            if path == '/api/presets/save':
                name = (body.get('name') or '').strip()
                if not name:
                    raise cfgmod.ConfigError('저장할 이름이 필요하다')
                return self._json({'presets': app.save_preset(name)})

            if path == '/api/presets/load':
                return self._json(app.load_preset(body.get('name') or ''))

            if path == '/api/presets/delete':
                return self._json({'presets': app.delete_preset(body.get('name') or '')})

            # ── 대량 수집 ──
            # `plan` 은 시뮬레이터 없이도 돈다. 후보가 없는 유형을 시작 버튼을
            # 누르기 **전에** 알아야 한다 (KIAPI 는 좌회전 후보가 0개다).
            if path == '/api/batch/plan':
                return self._json(app.batch.plan(body))

            # 미리보기 행 하나의 경로. 목록에서 run 을 눌렀을 때만 온다 —
            # 규모만큼 기하를 미리 실어 보내지 않는 까닭은 `batch.preview_route`.
            if path == '/api/batch/route':
                return self._json(app.batch.preview_route(
                    body.get('spec') or {}, int(body.get('run') or 0)))

            if path == '/api/batch/start':
                return self._json(app.batch.start(body))

            if path == '/api/batch/stop':
                return self._json(app.batch.stop())

            if path == '/api/scenario/start':
                return self._json(app.start())

            if path == '/api/scenario/stop':
                return self._json(app.stop())

            return self._json({'error': '없는 API 다: %s' % path}, 404)
        except Exception as exc:                           # noqa: BLE001
            return self._fail(exc)

    def _fail(self, exc):
        """실패를 화면에 그대로 돌려준다. 원인을 숨기면 진단이 불가능해진다."""
        if isinstance(exc, patrolmod.CourseExists):
            # 실패가 아니라 물음이다 — 화면이 확인받고 overwrite 로 다시 보낸다.
            return self._json({'error': str(exc), 'exists': exc.code}, 409)
        if isinstance(exc, (cfgmod.ConfigError, MGeoError)):
            status, text = 400, str(exc)
        else:
            status, text = 500, '%s: %s' % (type(exc).__name__, exc)
        try:
            self.app.log('error', text)
        except Exception:                                  # noqa: BLE001
            pass
        self._json({'error': text}, status)


def serve(app, port=DEFAULT_PORT, host='127.0.0.1', open_browser=True,
          background=False):
    """서버를 띄운다. background 면 스레드로 돌리고 (server, thread) 를 준다."""
    Handler.app = app
    httpd = ThreadingHTTPServer((host, port), Handler)
    httpd.daemon_threads = True
    url = 'http://%s:%d/' % (host, port)

    if open_browser:
        threading.Timer(0.4, lambda: webbrowser.open(url)).start()

    if background:
        thread = threading.Thread(target=httpd.serve_forever,
                                  name='scenario-web', daemon=True)
        thread.start()
        return httpd, thread, url

    print('관리 페이지 %s' % url)
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print('\n종료')
    finally:
        httpd.shutdown()
        httpd.server_close()
    return httpd, None, url


def main(argv=None):
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, 'reconfigure'):
            stream.reconfigure(encoding='utf-8', errors='replace')

    ap = argparse.ArgumentParser(description='이상주행 시나리오 관리 페이지')
    ap.add_argument('--port', type=int, default=DEFAULT_PORT)
    ap.add_argument('--host', default='127.0.0.1')
    ap.add_argument('--map', default='R_KR_PG_KIAPI')
    ap.add_argument('--mgeo-dir', default=None)
    ap.add_argument('--presets-dir', default=None)
    ap.add_argument('--dry-run', action='store_true',
                    help='시뮬레이터에 붙지 않는다. 지도·경로·설정만 확인할 때')
    ap.add_argument('--no-browser', action='store_true')
    args = ap.parse_args(argv)

    if not args.dry_run:
        ap.error('지금은 --dry-run 만 지원한다. 시뮬레이터 연동은 scenario_node 로 뜬다')

    app = ScenarioApp(mgeo_dir=args.mgeo_dir, presets_dir=args.presets_dir,
                      map_name=args.map)
    app.log('info', 'dry-run — 시뮬레이터에 붙지 않는다. 시작 버튼은 동작하지 않는다')
    serve(app, port=args.port, host=args.host, open_browser=not args.no_browser)
    return 0


if __name__ == '__main__':
    sys.exit(main())

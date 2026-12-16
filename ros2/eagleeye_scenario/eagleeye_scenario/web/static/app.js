'use strict';
/* 이상주행 시나리오 관리 페이지.
 *
 * 브라우저는 그리기와 클릭 수집만 한다. 스냅·경로 탐색·구간 호길이 계산은 전부
 * 서버가 한다 — 같은 판단을 두 곳에 두면 조용히 갈라진다. */

const $ = (id) => document.getElementById(id);

const S = {
  map: null,            // /api/map 응답 (링크 기하)
  route: null,          // 현재 경로
  config: null,
  types: {},            // 이상주행 유형 정의
  weather: {},
  presets: [],
  live: {},             // /api/state
  reachable: null,      // Set<링크 idx> — 출발점을 찍은 뒤 도달 가능한 도로
  mode: 'route',
  pending: [],          // 클릭으로 모으는 중인 좌표
  hover: null,
  batchSettings: {},    // 요소 이름 -> 사람이 맞춰 둔 설정 (유형을 바꿔도 남긴다)
  /* 지금 들고 있는 경로가 몇 번째인가. `/api/state` 의 route_rev 와 다르면
     경로가 바뀐 것이라 다시 받는다 — 대량 수집이 run 마다 갈아끼우는 경로를
     화면이 알아차리는 유일한 길이다. -1 은 아직 아무것도 못 받았다는 뜻. */
  routeRev: -1,
  routeBusy: false,     // 경로를 받아오는 중. 500ms 폴링이 응답보다 빠르다
  batchRunning: false,  // 대량 수집이 도는 중 — 경로·구간 편집을 막는다
  planSpec: null,       // 미리보기가 쓴 spec. run 경로를 받을 때 그대로 돌려보낸다
  preview: null,        // 지도에 겹쳐 그리는 중인 run 의 기하
  previewIndex: null,   // 그 run 의 번호. 다시 누르면 내린다
  previewCache: {},     // 번호 -> 받아 둔 기하. 같은 run 을 두 번 받지 않는다
  signals: {},          // /api/state 의 signals — 지금 색 · 붙들어 둔 것
  signalColors: [],     // 색 버튼 (서버가 준다)
  signalPick: null,     // 지도에서 고른 신호 {id, position, link}
  // 만들고 있는 계획의 묶음. [{id, cross}] — cross 면 교차 방향(녹->적)이다.
  // **첫 번째가 주 신호다** — 발동 지점을 그 신호가 맡은 정지선에서 잡는다.
  planDraft: [],
  signalPlans: [],      // 서버가 준 계획 목록 (발동 지점까지 채워져 있다)
  // 차량 큐 (`runtime/cues.py`). 종류 표는 서버가 준다 — 늘어도 UI 를 안 고친다.
  cues: [],
  cueTriggers: {},
  cueActions: {},
  externalNames: {},
  cueMark: '',          // 마지막으로 그린 진행. 바뀔 때만 목록을 다시 만든다
  // PATROL 순찰 루트 (`runtime/patrol_courses.py`). 초안은 **아무 데도 안 걸린 그림**이다 —
  // 보내거나 저장해야 판단에 닿는다. SUSPECT 경로(S.route)와 섞지 않는다.
  patrol: null,         // /api/patrol-route/build · load 응답 (chain · points · meters)
  patrolInfo: null,     // /api/patrol-route/list 응답 (코스 표 · 보낼 수 있는지)
  patrolAsk: null,      // 덮어쓰기 확인을 기다리는 동작 {action, body}
  patrolPickStart: false, // 다음 클릭을 출발 위치로 받는다 (점을 모으지 않는다)
  patrolBusy: false,    // 코스를 짜는 중 — 응답이 오기 전에 찍은 점이 꼬이지 않게 더 받지 않는다
};

/* 신호 색 비트. 서버(`sim/world.py`)와 같은 값이다. */
const TL = { RED: 1, YELLOW: 4, GREEN: 16, LEFT: 32 };

const view = { scale: 1, x: 0, y: 0, ready: false };

/* ── 통신 ─────────────────────────────────────────────── */
async function api(path, body) {
  const opt = body === undefined
    ? {}
    : { method: 'POST', headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(body) };
  const res = await fetch(path, opt);
  const text = await res.text();
  let data = {};
  try { data = text ? JSON.parse(text) : {}; } catch (e) { data = { error: text }; }
  if (!res.ok) {
    // 409 는 실패가 아니라 물음이다(같은 번호 덮어쓰기) — 부른 쪽이 보고 되묻는다.
    const err = new Error(data.error || ('HTTP ' + res.status));
    err.status = res.status;
    err.data = data;
    throw err;
  }
  return data;
}

function fail(err) {
  console.error(err);
  setHint('오류 — ' + err.message, true);
}

/* ── 카드 접기 ─────────────────────────────────────────
 *
 * 카드가 열 개라 다 펴 두면 오른쪽 패널을 계속 스크롤해야 한다. 제목을 누르면
 * 그 카드가 접히고, **무엇을 접어 뒀는지는 브라우저가 기억한다** — 새로고침이
 * 잦은 화면이라(설정을 불러오거나 노드를 다시 띄울 때) 기억하지 않으면 매번
 * 다시 접어야 한다.
 *
 * 서버에 두지 않는 까닭은 이것이 **보는 사람의 취향**이기 때문이다. 설정에
 * 넣으면 프리셋에 딸려 저장돼, 남이 만든 시나리오를 불러오면 내가 접어 둔
 * 것까지 바뀐다.
 */
const FOLD_KEY = 'eagleeye.folded';

/** 접어 둔 카드 목록. **처음 온 사람은 `null` 이다** — 빈 목록과 다르다.
 *
 * 빈 목록은 "다 펴 두기로 한 것" 이고 `null` 은 "아직 아무것도 정하지 않은 것" 이다.
 * 이 둘을 같이 보면, 카드를 전부 편 사람이 새로고침할 때마다 다시 접힌다. */
function foldedSet() {
  let saved = null;
  try {
    saved = localStorage.getItem(FOLD_KEY);
  } catch (e) {
    return new Set();          // 사생활 보호 모드 등 — 기억은 없어도 화면은 돈다
  }
  if (saved === null) return null;
  try {
    return new Set(JSON.parse(saved));
  } catch (e) {
    return new Set();
  }
}

function saveFolds() {
  const ids = [...document.querySelectorAll('.card.folded')].map((c) => c.id);
  try { localStorage.setItem(FOLD_KEY, JSON.stringify(ids)); } catch (e) { /* 무시 */ }
}

function initFolds() {
  const folded = foldedSet();
  document.querySelectorAll('.card').forEach((card) => {
    const head = card.querySelector('h2');
    if (!head) return;
    // **처음에는 다 접어 둔다.** 열 개를 펴 놓고 시작하면 쓰려는 카드를 찾는
    // 것부터가 스크롤이다. 한 번 접거나 편 뒤로는 그 기억을 따른다.
    if (folded === null ? true : (card.id && folded.has(card.id))) {
      card.classList.add('folded');
    }
    // 키보드로도 접는다. 제목은 원래 누를 수 있는 것이 아니므로 역할을 밝힌다.
    head.setAttribute('role', 'button');
    head.setAttribute('tabindex', '0');
    head.setAttribute('aria-expanded', String(!card.classList.contains('folded')));
    const toggle = () => {
      card.classList.toggle('folded');
      head.setAttribute('aria-expanded', String(!card.classList.contains('folded')));
      saveFolds();
    };
    head.onclick = toggle;
    head.onkeydown = (e) => {
      if (e.key === 'Enter' || e.key === ' ') { e.preventDefault(); toggle(); }
    };
  });
}

/** 알림이 뜬 카드의 제목 옆에 표를 낸다.
 *
 * **접고 펴는 것은 사람만 한다.** 전에는 알림이 뜨면 그 카드를 저절로 폈는데,
 * 알림은 "떴다" 가 아니라 "떠 있다" 라서(0.5초마다 다시 그린다) 접어도 다음
 * 틱에 도로 펴졌다 — `신호 제어` 모드가 아닐 때 신호등 카드가 늘 그랬다.
 *
 * 그렇다고 그냥 두면 접기가 알림을 삼킨다. 그래서 펴는 대신 **표만 낸다** —
 * 접힌 채로도 "저 카드에 볼 것이 있다" 가 보이고, 펴는 것은 사람이 정한다.
 *
 * 알림은 카드마다 여럿일 수 있으므로(대량 수집은 진행 알림과 확인 상자) 카드
 * 단위로 훑는다. 카드 열 개짜리라 폴링마다 훑어도 싸다.
 */
function refreshNoteMarks() {
  document.querySelectorAll('.card').forEach((card) => {
    const shown = [...card.querySelectorAll('.note, .confirm')]
      .filter((el) => !el.hidden);
    const head = card.querySelector('h2');
    // 확인을 기다리는 것(`.confirm`)과 경고(`.note`)는 급한 정도가 다르다.
    card.classList.toggle('has-note', shown.length > 0);
    card.classList.toggle('note-ask', shown.some((el) => el.classList.contains('confirm')));
    if (!head) return;
    if (shown.length) head.setAttribute('title', '알림이 있다 — 눌러서 편다');
    else head.removeAttribute('title');
  });
}

/* ── 좌표 변환 ────────────────────────────────────────── */
const canvas = $('map');
const ctx = canvas.getContext('2d');

function toScreen(x, y) {
  return [(x - view.x) * view.scale, (view.y - y) * view.scale];
}
function toWorld(px, py) {
  return [px / view.scale + view.x, view.y - py / view.scale];
}

function resize() {
  const dpr = window.devicePixelRatio || 1;
  const r = canvas.parentElement.getBoundingClientRect();
  canvas.width = Math.round(r.width * dpr);
  canvas.height = Math.round(r.height * dpr);
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  draw();
}

function fitBounds(minx, miny, maxx, maxy, pad) {
  const r = canvas.parentElement.getBoundingClientRect();
  const sx = (r.width - pad * 2) / Math.max(1, maxx - minx);
  const sy = (r.height - pad * 2) / Math.max(1, maxy - miny);
  view.scale = Math.min(sx, sy);
  view.x = minx - pad / view.scale;
  view.y = maxy + pad / view.scale;
  view.ready = true;
  draw();
}

function fit() {
  if (!S.map) return;
  const [minx, miny, maxx, maxy] = S.map.bounds;
  fitBounds(minx, miny, maxx, maxy, 36);
}

/* 점 묶음들이 다 들어오게 맞춘다. 미리보기가 쓴다 — 배치 run 은 200~400 m 라
   맵 전체에 맞춘 화면에서는 어디를 도는지 보이지 않는다. 전체로 돌아가려면
   `맞춤` 을 누르면 된다. */
function fitPoints(groups, pad) {
  let minx = Infinity, miny = Infinity, maxx = -Infinity, maxy = -Infinity;
  for (const pts of groups) {
    for (const p of (pts || [])) {
      if (p[0] < minx) minx = p[0];
      if (p[0] > maxx) maxx = p[0];
      if (p[1] < miny) miny = p[1];
      if (p[1] > maxy) maxy = p[1];
    }
  }
  if (minx === Infinity) return;
  fitBounds(minx, miny, maxx, maxy, pad === undefined ? 80 : pad);
}

/* ── 그리기 ───────────────────────────────────────────── */
function draw() {
  const r = canvas.parentElement.getBoundingClientRect();
  ctx.clearRect(0, 0, r.width, r.height);
  if (!S.map) return;

  // 도로. **차선 변경 연결선은 따로 그린다** — 차로와 차로를 잇는 점 2개짜리
  // 자동 생성 선이라 지나다니는 길이 아니다. 도로와 같은 굵기로 그리면 상암처럼
  // 그것이 링크의 45%인 지도에서는 길이 부챗살로 갈라진 것처럼 보인다.
  for (const link of S.map.links) {
    if (link.lc) continue;
    const reachable = !S.reachable || S.reachable.has(link.i);
    ctx.strokeStyle = reachable ? '#39424f' : '#242a33';
    ctx.lineWidth = 1.4;
    strokePoly(link.p);
  }
  ctx.strokeStyle = '#232a33';
  ctx.lineWidth = 0.6;
  ctx.setLineDash([2, 6]);
  for (const link of S.map.links) {
    if (link.lc) strokePoly(link.p);
  }
  ctx.setLineDash([]);

  // 순찰 루트 초안 — 판단이 돌 **순환 코스**다. SUSPECT 경로(파랑) 아래에 굵고 옅게 깐다:
  // 두 길이 겹치는 곳에서도 SUSPECT 가 어디로 가는지는 가려지지 않아야 한다.
  if (S.patrol && S.patrol.points && S.patrol.points.length > 1) {
    ctx.strokeStyle = PATROL_COLOR;
    ctx.lineWidth = 6;
    ctx.lineJoin = 'round';
    ctx.globalAlpha = .45;
    strokePoly(S.patrol.points);
    ctx.globalAlpha = 1;
    const st = S.patrol.start;
    if (st) {
      // 출발 위치와 진행 방향 — 짧은 선으로 어느 쪽을 보고 서는지 보인다.
      const [sx, sy] = toScreen(st.position[0], st.position[1]);
      const rad = st.heading_deg * Math.PI / 180;
      ctx.strokeStyle = st.straight ? PATROL_COLOR : '#e0a33a';
      ctx.lineWidth = 3;
      ctx.beginPath(); ctx.moveTo(sx, sy);
      ctx.lineTo(sx + Math.cos(rad) * 22, sy - Math.sin(rad) * 22); ctx.stroke();
      marker(st.position, st.straight ? PATROL_COLOR : '#e0a33a', '출발');
    } else {
      marker(S.patrol.points[0], PATROL_COLOR, '순찰');
    }
  }

  // 경로
  if (S.route && S.route.points.length > 1) {
    ctx.strokeStyle = '#4da3ff';
    ctx.lineWidth = 3;
    ctx.lineJoin = 'round';
    strokePoly(S.route.points);

    // 주입 구간 — 경로 위에 덧칠한다
    for (const z of (S.route.zones || [])) {
      if (z.s_start === null || z.s_start === undefined) continue;
      const active = S.live.active_zone === z.index;
      ctx.strokeStyle = z.off_route ? '#e2615a' : (active ? '#ffd166' : '#e0a33a');
      ctx.lineWidth = active ? 8 : 6;
      ctx.globalAlpha = .75;
      strokeSegment(S.route.points, z.position, z.position_end);
      ctx.globalAlpha = 1;
    }

    // 차선 변경 구간 — 경유점을 옆 차선에 찍어 생긴 전이다. 경로 위에
    // 덧칠한다. 어디서 차선을 바꾸는지가 눈에 보여야 찍은 대로 됐는지 안다.
    for (const c of (S.route.lane_changes || [])) {
      ctx.strokeStyle = '#4ec9d6';
      ctx.lineWidth = 7;
      ctx.globalAlpha = .7;
      strokeSegment(S.route.points, c.position, c.position_end);
      ctx.globalAlpha = 1;
    }

    // SUSPECT 전용 경로 — 옆 차선 주행처럼 두 차가 다른 길을 탈 때만 온다.
    // 점선으로 그린다. 실선으로 그리면 나란한 두 경로 중 어느 쪽이 PATROL 이
    // 따라가는 길인지 화면에서 구분되지 않는다.
    if (S.route.suspect_points && S.route.suspect_points.length > 1) {
      ctx.strokeStyle = '#e2615a';
      ctx.lineWidth = 2.5;
      ctx.setLineDash([7, 5]);
      strokePoly(S.route.suspect_points);
      ctx.setLineDash([]);
    }

    // 경유점 — 출발·도착 **사이**의 것만 온다. 찍는 중이면 아래의 노란 점이
    // 같은 자리를 덮으므로 그때는 그리지 않는다.
    if (!S.pending.length) {
      for (const v of (S.route.vias || [])) {
        marker(v.position, '#e0a33a', String(v.order));
      }
    }
    marker(S.route.start.position, '#49c17a', '출발');
    marker(S.route.goal.position, '#e2615a', '도착');
  }

  // 신호등 — 읽은 색으로 칠한다. 색을 모르거나 안 읽고 있으면 회색이다.
  const sig = S.signals || {};
  const colors = sig.colors || {};
  const held = sig.held || {};
  // **오래된 색은 흐리게 그린다.** 읽기를 끄면 색이 마지막 값에서 얼어붙는데,
  // 그것을 지금 색으로 읽으면 "녹색으로 고정했는데 적색으로 보인다" 가 된다
  // (2026-09-24 Sangam). 흐린 네모는 "이 색을 믿지 말라" 는 뜻이다.
  const stale = signalsAreStale(sig);
  for (const s of S.map.signals) {
    const [px, py] = toScreen(s.p[0], s.p[1]);
    const lit = signalTint(colors[s.i]);
    const big = S.mode === 'signal';
    const r = big ? 3 : 1.5;
    // **색만 흐려진다.** 아래 테두리는 그대로다 — 붙들고 있다는 사실은 색을
    // 읽고 있든 아니든 참이고, 색이 미심쩍을 때 오히려 그것만이 근거다.
    ctx.fillStyle = lit;
    if (stale) ctx.globalAlpha = 0.3;
    ctx.fillRect(px - r, py - r, r * 2, r * 2);
    if (stale) ctx.globalAlpha = 1;
    // 붙들어 둔 신호는 테두리를 둘러 사람이 건 것임을 알린다.
    if (held[s.i]) {
      ctx.strokeStyle = '#e0a33a';
      ctx.lineWidth = 1;
      ctx.strokeRect(px - r - 2, py - r - 2, (r + 2) * 2, (r + 2) * 2);
    }
    if (S.signalPick && S.signalPick.id === s.i) {
      ctx.strokeStyle = '#49c17a';
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.arc(px, py, 8, 0, Math.PI * 2);
      ctx.stroke();
    }
  }

  // NPC — 경로와 무관하게 놓인다
  for (const n of (S.npcs || [])) {
    /* 도착점을 든 차는 **갈 길을 그린다.** 종류로 가르지 않는다 — 대기 차량도
       도착점을 들고 있고, 큐가 출발시키면 주행 차량과 똑같이 간다.

       **실선과 점선이 다른 것을 뜻한다.** 실선은 밟을 링크가 정해져 그대로
       시뮬레이터로 나가는 길이고(`n.fixed`), 점선은 길을 못 찾아 도착점만 준
       차라 시뮬레이터가 제 경로를 짠다 — 그 차는 run 마다 다른 길로 갈 수
       있다 (`app._route_npc`). */
    if (n.goal) {
      /* 선도 **그 차의 색**이다. 아래 마커와 같은 규약이라, 차가 여러 대일 때
         어느 선이 어느 차의 것인지 눈으로 짚을 수 있다. */
      ctx.strokeStyle = n.color_hex || '#7b6fd6';
      ctx.lineWidth = n.fixed ? 2 : 1.5;
      if (!n.fixed) ctx.setLineDash([5, 4]);
      if (n.path && n.path.length > 1) {
        strokePoly(n.path);
      } else {
        // 길을 못 찾았다. 직선으로라도 어디로 갈 차인지는 보여 준다.
        ctx.beginPath();
        const a = toScreen(n.start[0], n.start[1]);
        const b = toScreen(n.goal[0], n.goal[1]);
        ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke();
      }
      ctx.setLineDash([]);
      /* 찍어 둔 경유점. **지나갈 곳을 표시해 둬야** 그 차가 왜 저 길로 가는지
         지도만 보고 읽을 수 있다 (`config.NPC_DEFAULTS` 의 vias). */
      for (const v of (n.vias || [])) marker(v, n.color_hex || '#7b6fd6', '·');
      marker(n.goal, n.color_hex || '#7b6fd6',
             n.on_arrival === 'DESTROY' ? '소' : '정');
    }
    /* 마커는 **그 차의 색**이다. 지도에 선 차와 화면의 차가 같은 색이어야
       "N3 이 어느 차인가" 를 눈으로 짚을 수 있다. 정지/주행은 위의 점선과
       도착 마커가 가른다. */
    marker(n.start, n.color_hex || (n.kind === 'STOPPED' ? '#9aa4b2' : '#7b6fd6'),
           'N' + (n.index + 1));
  }

  /* 동행 차량. **실선으로 굵게 그린다** — NPC 와 달리 이 길은 짚어 본 것이
     아니라 우리가 그 점열을 따라 모는 길이라, 화면의 선이 곧 그 차가 갈 길이다
     (`runtime/escorts.py`). */
  for (const e of (S.escorts || [])) {
    ctx.strokeStyle = e.color_hex || '#49c17a';
    ctx.lineWidth = 2.5;
    if (e.path && e.path.length > 1) strokePoly(e.path);
    for (const v of (e.vias || [])) marker(v, e.color_hex || '#49c17a', '·');
    marker(e.goal, e.color_hex || '#49c17a', '정');
    marker(e.start, e.color_hex || '#49c17a', 'E' + (e.index + 1));
  }

  // 찍는 중인 점. 경유 모드는 찍은 차례를 잇는 선을 같이 그린다 — 점만 있으면
  // 어느 것이 몇 번째인지 번호를 하나하나 읽어야 한다.
  if (multiVia() && S.pending.length > 1) {
    ctx.strokeStyle = '#ffd166';
    ctx.lineWidth = 1;
    ctx.setLineDash([3, 4]);
    strokePoly(S.pending);
    ctx.setLineDash([]);
  }
  S.pending.forEach((p, i) => marker(p, '#ffd166', String(i + 1)));

  // 미리보기 — 아직 시작하지 않은 run 이다. 보라색으로 따로 둔다: 지금 걸린
  // 경로(파랑)와 섞이면 무엇이 실제로 돌 것인지 화면에서 가릴 수 없다.
  drawPreview();

  // 차량
  const v = S.live.vehicles;
  if (v) {
    if (v.suspect) vehicle(v.suspect, '#e2615a', 'SUSPECT');
    if (v.patrol) vehicle(v.patrol, '#4da3ff', 'PATROL');
  }
}

const PREVIEW_COLOR = '#b58cf0';
const PATROL_COLOR = '#5fd4a0';

/* 고른 미리보기 run 을 겹쳐 그린다. 서버 상태와 무관한 **그림일 뿐이다** —
   `이대로 수집 시작` 을 눌러야 실제로 도는 경로가 된다. */
function drawPreview() {
  const p = S.preview;
  if (!p || !p.points || p.points.length < 2) return;

  // 주입 구간을 굵은 후광으로 아래에 깐다. 배치의 구간은 경로 전체를 덮으므로
  // (`runtime/kinds.py:_zones`) 위에 덧칠하면 경로 색이 통째로 가려진다.
  for (const z of (p.zones || [])) {
    ctx.strokeStyle = '#e0a33a';
    ctx.lineWidth = 9;
    ctx.globalAlpha = .3;
    strokeSegment(p.points, z.start, z.end);
    ctx.globalAlpha = 1;
  }

  ctx.strokeStyle = PREVIEW_COLOR;
  ctx.lineWidth = 3;
  ctx.lineJoin = 'round';
  strokePoly(p.points);

  if (p.suspect_points && p.suspect_points.length > 1) {
    ctx.lineWidth = 2.5;
    ctx.setLineDash([7, 5]);
    strokePoly(p.suspect_points);
    ctx.setLineDash([]);
  }

  marker(p.points[0], PREVIEW_COLOR, '출발');
  marker(p.points[p.points.length - 1], PREVIEW_COLOR, '도착');

  /* 주변 트래픽 자리. 대수만 적어 두면 **어디에 서는지 모른다** — 앞에 한 대와
     옆에 세 대는 같은 3대가 아니다. 지금 걸린 NPC(보라 N1…)와 섞이지 않게
     미리보기 색을 그대로 쓴다. */
  (p.npcs || []).forEach((n, i) => {
    marker(n.start, PREVIEW_COLOR, 'n' + (i + 1));
  });
}

function strokePoly(points) {
  ctx.beginPath();
  for (let i = 0; i < points.length; i++) {
    const [px, py] = toScreen(points[i][0], points[i][1]);
    if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
  }
  ctx.stroke();
}

function strokeSegment(pts, a, b) {
  if (!a || !b || !pts) return;
  // 경로 점열에서 a~b 사이만 골라 그린다 (직선으로 이으면 굽은 길에서 벗어난다)
  let ia = nearestIndex(pts, a), ib = nearestIndex(pts, b);
  if (ia > ib) { const t = ia; ia = ib; ib = t; }
  if (ib - ia < 1) {
    const [px, py] = toScreen(a[0], a[1]);
    ctx.beginPath(); ctx.arc(px, py, 5, 0, 6.283); ctx.stroke();
    return;
  }
  strokePoly(pts.slice(ia, ib + 1));
}

function nearestIndex(points, p) {
  let best = 0, bd = Infinity;
  for (let i = 0; i < points.length; i++) {
    const dx = points[i][0] - p[0], dy = points[i][1] - p[1];
    const d = dx * dx + dy * dy;
    if (d < bd) { bd = d; best = i; }
  }
  return best;
}

function marker(p, color, label) {
  if (!p) return;
  const [px, py] = toScreen(p[0], p[1]);
  ctx.fillStyle = color;
  ctx.beginPath(); ctx.arc(px, py, 6, 0, 6.283); ctx.fill();
  /* 글씨는 바탕에 따라 뒤집는다. NPC 마커는 사람이 고른 차 색이라 검정까지
     온다 (`config.NPC_COLORS`) — 거기에 검은 글씨를 쓰면 번호가 안 보인다. */
  ctx.fillStyle = isDarkColor(color) ? '#e8edf4' : '#0b0f14';
  ctx.font = 'bold 9px system-ui';
  ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
  ctx.fillText(label.slice(0, 2), px, py + .5);
}

/** `#rrggbb` 가 어두운가. 마커 글씨 색을 뒤집는 데 쓴다. */
function isDarkColor(color) {
  const hex = String(color || '').replace('#', '');
  if (hex.length !== 6) return false;
  const r = parseInt(hex.slice(0, 2), 16);
  const g = parseInt(hex.slice(2, 4), 16);
  const b = parseInt(hex.slice(4, 6), 16);
  return (r * 299 + g * 587 + b * 114) / 1000 < 140;
}

function vehicle(v, color, label) {
  const [px, py] = toScreen(v.x, v.y);
  const rad = (-(v.yaw || 0)) * Math.PI / 180;
  ctx.save();
  ctx.translate(px, py);
  ctx.rotate(rad);
  ctx.fillStyle = color;
  ctx.beginPath();
  ctx.moveTo(9, 0); ctx.lineTo(-6, 5); ctx.lineTo(-6, -5);
  ctx.closePath(); ctx.fill();
  ctx.restore();
  ctx.fillStyle = color;
  ctx.font = '10px system-ui';
  ctx.textAlign = 'left'; ctx.textBaseline = 'middle';
  ctx.fillText(label + '  ' + (v.speed_kmh || 0).toFixed(0) + ' km/h', px + 12, py);
}

/* ── 마우스 ───────────────────────────────────────────── */
let drag = null;

canvas.addEventListener('mousedown', (e) => {
  drag = { x: e.offsetX, y: e.offsetY, vx: view.x, vy: view.y, moved: false };
  canvas.classList.add('panning');
});

canvas.addEventListener('mousemove', (e) => {
  if (drag) {
    const dx = e.offsetX - drag.x, dy = e.offsetY - drag.y;
    if (Math.abs(dx) > 3 || Math.abs(dy) > 3) drag.moved = true;
    view.x = drag.vx - dx / view.scale;
    view.y = drag.vy + dy / view.scale;
    draw();
  }
  const w = toWorld(e.offsetX, e.offsetY);
  $('coord').textContent = w[0].toFixed(1) + ', ' + w[1].toFixed(1);
});

let suppressClick = false;

window.addEventListener('mouseup', () => {
  // click 은 mouseup 다음에 온다. 여기서 drag 를 지워 버리면 click 핸들러가
  // "끌었는지" 를 알 수 없어 지도를 이동할 때마다 점이 찍힌다.
  suppressClick = !!(drag && drag.moved);
  drag = null;
  canvas.classList.remove('panning');
});

canvas.addEventListener('click', (e) => {
  if (suppressClick) { suppressClick = false; return; }
  if (S.mode === 'pan' || !S.map) return;
  // 배치 중에 찍은 것은 다음 run 이 시작되는 순간 덮인다. 받지 않는다.
  if (S.batchRunning) { updateHint(); return; }
  if (S.mode === 'patrol' && S.patrolBusy) return;
  const w = toWorld(e.offsetX, e.offsetY);
  const p = [+w[0].toFixed(2), +w[1].toFixed(2)];
  // 출발 위치 찍기 — 모드와 무관하게 이 한 번만 받는다. 점을 모으는 모드의 점이 되지 않는다.
  if (S.patrolPickStart) return void pickPatrolStart(p);
  // 신호 제어는 점을 모으지 않는다. 한 번 누르면 그 자리의 신호를 고른다.
  if (S.mode === 'signal') return void pickSignal(p);
  // 점을 여러 개 찍는 모드에서 **같은 자리를 두 번 찍은 것은 버린다.** 끝내려고
  // 더블클릭한 것이 대부분이고, 그대로 보내면 길이 0 인 leg 이 된다. 순환로에서는
  // 그것이 "한 바퀴 돌아 제자리로" 로 풀려 경로에 한 랩이 통째로 붙는다.
  const last = S.pending[S.pending.length - 1];
  if (multiVia() && last
      && Math.hypot(p[0] - last[0], p[1] - last[1]) < 3.0) return;
  S.pending.push(p);
  if (S.mode === 'route' && S.pending.length === 1) showReachable(S.pending[0]);
  // 여러 점을 찍는 모드는 **마지막으로 찍은 점**에서 갈 수 있는 곳을 칠한다.
  // 옆 차선은 링크가 이어지지 않아 여기 안 나오지만, 그건 서버가 따로 이어 준다.
  if (multiVia()) showReachable(S.pending[S.pending.length - 1]);
  // 순찰 루트는 경유 경로와 같다 — **두 번째 점부터** 짠다. 첫 점만으로는 짜지 않고 새 초안을 시작만 한다.
  if (S.mode === 'patrol') {
    if (S.pending.length >= 2) postPatrol();
    else { S.patrol = null; hidePatrolAsk(); renderPatrol(); updateHint(); }
  }
  else if (S.mode === 'via' && S.pending.length >= 2) postVia();
  else if (S.pending.length >= clicksNeeded()) commitPending();
  else updateHint();
  viaButtons();
  draw();
});

document.addEventListener('keydown', (e) => {
  if (e.key !== 'Escape' || !multiVia() || !S.pending.length) return;
  const tag = (document.activeElement || {}).tagName;
  if (tag === 'INPUT' || tag === 'SELECT' || tag === 'TEXTAREA') return;
  undoVia();
});

/* 더블클릭 — 찍기를 끝낸다 (경유 경로 · 주행 NPC). 두 번째 클릭은 위에서 이미
   버려졌으므로 (같은 자리다) 여기서는 끝내기만 한다. */
canvas.addEventListener('dblclick', () => {
  if (multiVia()) endVia();
});

canvas.addEventListener('wheel', (e) => {
  e.preventDefault();
  const before = toWorld(e.offsetX, e.offsetY);
  const k = e.deltaY < 0 ? 1.15 : 1 / 1.15;
  view.scale = Math.max(0.05, Math.min(40, view.scale * k));
  const after = toWorld(e.offsetX, e.offsetY);
  view.x += before[0] - after[0];
  view.y += before[1] - after[1];
  draw();
}, { passive: false });

async function showReachable(p) {
  try {
    const out = await api('/api/reachable', { point: p });
    S.reachable = new Set(out.links);
    draw();
  } catch (e) { /* 표시용이라 실패해도 그냥 둔다 */ }
}

/** 이 모드에서 점을 몇 개 찍어야 하는가. 정지 NPC 만 한 개다.
 *
 * 경유 모드와 **주행 NPC** 는 끝이 정해져 있지 않다. 사람이 `경로 완성` 을
 * 누르거나 더블클릭할 때 끝난다. 둘의 차이는 서버에 언제 보내는가다 —
 * 경유 모드는 찍을 때마다 보내 미리 그려 주고(`postVia`), NPC 는 끝낼 때
 * 한 번 보낸다 (`commitPending`). NPC 는 여러 대를 놓는 동안 지도에 이미
 * 놓은 차들이 그려져 있어, 찍는 중인 점과 섞이면 오히려 읽기 어렵다. */
function clicksNeeded() {
  if (multiVia()) return Infinity;
  if (S.mode === 'npc' && $('npcKind').value === 'STOPPED') return 1;
  return 2;
}

/** 지금 **주행 NPC 의 길을 찍는 중**인가. 정지 차량은 한 점이라 아니다. */
function npcVia() {
  return S.mode === 'npc' && $('npcKind').value !== 'STOPPED';
}

/** 점을 여러 개 찍어 길을 만드는 모드인가 — 경유 경로 · 주행 NPC · 동행 차량.
 *
 * **세 곳이 같은 조작을 쓴다.** 갈 길을 순서대로 찍고 더블클릭으로 끝낸다.
 * 모드마다 조건을 따로 적으면 하나를 늘릴 때마다 대여섯 군데를 고치게 된다. */
function multiVia() {
  return S.mode === 'via' || S.mode === 'escort' || S.mode === 'patrol' || npcVia();
}

/* 지금까지 찍은 점으로 경로를 다시 만든다. 점을 찍을 때마다 부른다 — 어디까지
 * 되는지 바로 보이지 않으면 다 찍고 나서야 "길이 없다" 를 듣게 된다.
 *
 * **실패하면 방금 찍은 점만 버린다.** 앞서 만들어 둔 경로는 서버에 그대로
 * 남아 있으므로 화면도 그대로 두는 것이 맞다. */
async function postVia() {
  let ok = true;
  try {
    useRoute(await api('/api/route', { points: S.pending }));
  } catch (e) {
    S.pending.pop();
    fail(e);
    ok = false;
  }
  viaButtons();
  // **실패했으면 안내를 덮지 않는다.** `fail` 이 까닭을 같은 자리에 쓰는데
  // 곧바로 `updateHint` 를 부르면 그 자리가 평소 안내로 덮인다 — 화면에는
  // 찍은 점이 사라진 것만 보이고 왜인지는 아무 데도 안 남는다.
  if (ok) updateHint();
  draw();
}

/** 방금 찍은 점을 버린다. 남은 점이 두 개 미만이면 경로도 지운다.
 *
 * **주행 NPC 는 서버에 건 것이 없다.** 아직 차를 놓지 않았으므로 화면에서
 * 점만 빼면 되고, 경로를 지우러 가면 SUSPECT 경로가 날아간다. */
async function undoVia() {
  if (!S.pending.length) return;
  S.pending.pop();
  if (S.mode === 'patrol') {
    // 남은 점으로 다시 짠다. 다 지웠으면 초안도 내린다 — 서버에 건 것은 없다.
    if (S.pending.length >= 2) return postPatrol();
    S.patrol = null;
    S.reachable = null;
    renderPatrol();
    viaButtons();
    updateHint();
    draw();
    return;
  }
  if (npcVia() || S.mode === 'escort') {
    S.reachable = null;
    viaButtons();
    updateHint();
    draw();
    return;
  }
  if (S.pending.length >= 2) return postVia();
  let ok = true;
  try { await api('/api/route/clear', {}); await fetchRoute(); }
  catch (e) { fail(e); ok = false; }
  viaButtons();
  if (ok) updateHint();
  draw();
}

/** 점을 여러 개 찍는 모드에서만 보인다 — 경유 경로와 주행 NPC 다. */
function viaButtons() {
  const on = multiVia();
  $('endVia').hidden = !on;
  $('undoVia').hidden = !on;
  $('endVia').textContent = S.mode === 'escort' ? '차량 놓기'
    : npcVia() ? 'NPC 놓기' : S.mode === 'patrol' ? '코스 완성' : '경로 완성';
  $('endVia').disabled = S.pending.length < 2;
  $('undoVia').disabled = !S.pending.length;
}

/** 찍기를 끝낸다.
 *
 * 경유 모드는 찍을 때마다 보냈으므로 경로가 **이미 서버에 걸려 있고**,
 * 여기서는 찍던 점만 치운다. 주행 NPC 는 아직 아무것도 안 보냈으므로 여기가
 * 차를 놓는 자리다 (`commitPending`). */
function endVia() {
  // 순찰 루트는 찍을 때마다 짰으므로 초안이 이미 있다. 찍던 점만 치운다.
  if (S.mode === 'patrol') {
    S.pending = [];
    S.reachable = null;
    viaButtons();
    updateHint();
    draw();
    return;
  }
  if (S.pending.length < 2) return;
  if (npcVia() || S.mode === 'escort') return void commitPending();
  S.pending = [];
  S.reachable = null;
  viaButtons();
  updateHint();
  draw();
}

async function commitPending() {
  const marks = S.pending;
  const [a, b] = marks;
  S.pending = [];
  S.reachable = null;
  try {
    if (S.mode === 'npc') {
      const kind = $('npcKind').value;
      const out = await api('/api/npcs/add', {
        kind,
        start: a,
        // 대기 차량도 도착점을 든다. 출발만 큐가 미룰 뿐 같은 차다.
        goal: kind === 'STOPPED' ? null : marks[marks.length - 1],
        // 사이에 찍은 점이 **그 차가 반드시 지날 곳**이다. 서버가 이것으로
        // 밟을 링크를 정하고, 그 목록이 그대로 시뮬레이터로 나간다
        // (`runtime/app._route_npc`). 비면 지금까지와 같은 두 점 경로다.
        vias: kind === 'STOPPED' ? [] : marks.slice(1, -1),
        on_arrival: $('npcAction').value,
        model: $('npcModel').value,
        color: $('npcColor').value,
        // 빈 칸은 null 로 보낸다 — "안 고름" 이고, 서버가 내장 AI 에
        // 맡긴다 (`config.NPC_DEFAULTS` 의 speed_kmh).
        speed_kmh: numOrNull($('npcSpeed').value),
      });
      renderNpcs(out.npcs);
    } else if (S.mode === 'escort') {
      /* 동행 차량. NPC 와 보내는 모양은 같고 **손잡이가 다르다** — 도착 동작이
         없고(도착하면 그 자리에 선다), 속도는 상한이 아니라 목표다
         (`runtime/escorts.py`). */
      const out = await api('/api/escorts/add', {
        start: a,
        vias: marks.slice(1, -1),
        goal: marks[marks.length - 1],
        model: $('escortModel').value,
        color: $('escortColor').value,
        // 비우면 서버가 SUSPECT 목표 속도를 쓴다 (`config.ESCORT_DEFAULTS`).
        max_velocity_kmh: numOrNull($('escortSpeed').value),
      });
      renderEscorts(out.escorts);
    } else if (S.mode === 'route') {
      useRoute(await api('/api/route', { start: a, goal: b }));
    } else {
      await api('/api/zones/add', {
        start: a, end: b,
        type: $('zoneType').value,
        magnitude: numOrNull($('zoneMag').value),
        duration: numOrNull($('zoneDur').value),
        interval: numOrNull($('zoneInt').value),
      });
      // 구간 목록도 경로에 실려 온다 (`route_view`). 한 번만 받는다.
      await fetchRoute();
    }
  } catch (e) { fail(e); }
  viaButtons();
  updateHint();
  draw();
}

function numOrNull(v) { return v === '' || v === null ? null : Number(v); }

/* ── 관제 연동 ────────────────────────────────────────────
 *
 * 판단은 서버가 한다(`runtime/control_link.py`) — 여기서는 켜고 끄고, 세션이 시작되면
 * 불러올 설정을 고르고, 지금 상태를 보인다. 상태는 0.5초 폴링(`/api/state` 의 link)에
 * 실려 온다. */
function renderLink(link) {
  if (!link) return;
  S.link = link;
  const status = !link.enabled ? '꺼짐'
    : !link.connected ? '붙는 중 — ' + link.url
    : !link.authed ? '인증 중'
    : '연결됨 · ' + link.vehicle_code;
  $('linkStatus').textContent = status;
  const s = link.session;
  $('linkSession').textContent = !link.enabled ? ''
    : s ? '세션 ' + String(s.session_id).slice(0, 8) + ' · ' + s.session_status
        + (s.route_code ? ' · ' + s.route_code : '')
        + (link.last_event ? '  (마지막 이벤트 ' + link.last_event + ')' : '')
    : '진행 중인 세션 없음 — 관제에서 순찰을 시작하면 ' + link.start_on + ' 때 시나리오를 띄운다';
  // 경고 칸에는 **켠 뒤에 난 오류만** 띄운다. 준비가 안 된 것(모듈 · 계정)까지 띄우면 연동을 안 쓰는
  // 사람에게도 카드 제목 옆에 빨간 점이 늘 켜진다 — 그것은 아래 안내 줄이 말한다.
  const note = $('linkNote');
  note.hidden = !(link.enabled && link.last_error);
  note.textContent = link.last_error || '';
  $('linkToggle').textContent = link.enabled ? '관제 연동 끄기' : '관제 연동 켜기';
  $('linkToggle').disabled = !link.enabled && (!link.available || !link.credentials);
  $('linkEnv').textContent = !link.available
    ? 'python-socketio 가 없어 켤 수 없다 — pip3 install "python-socketio[client]" 뒤 노드를 다시 띄운다'
    : !link.credentials
      ? '운용자 계정이 없어 켤 수 없다 — 노드를 띄우는 셸에서 EAGLEEYE_OPERATOR_ID · EAGLEEYE_OPERATOR_PASSWORD 를 export 한다'
      : '계정 ' + link.login_id + ' · ' + link.url;
  renderLinkPresets();
}

/** 설정 드롭다운. 설정 목록이 바뀔 때마다 다시 채우되 고른 것은 서버 값을 따른다. */
function renderLinkPresets() {
  const sel = $('linkPreset');
  if (document.activeElement === sel) return;      // 고르는 중에 폴링이 목록을 갈지 않게
  const want = (S.link && S.link.preset) || '';
  const names = (S.presets || []).map((p) => p.name);
  const opts = ['<option value="">(지금 화면 설정)</option>'].concat(
    names.map((n) => '<option value="' + escapeHtml(n) + '">' + escapeHtml(n) + '</option>'));
  const html = opts.join('');
  if (sel.dataset.html !== html) { sel.innerHTML = html; sel.dataset.html = html; }
  sel.value = names.includes(want) ? want : '';
}

async function setLink(patch) {
  try { renderLink(await api('/api/link', patch)); } catch (e) { fail(e); }
}

/* ── 순찰 루트 (PATROL) ──────────────────────────────────
 *
 * 판단은 전부 서버가 한다(`runtime/patrol_courses.py`) — 찍은 점을 링크 chain 으로
 * 잇고, 판단 노드가 받을 때와 **같은 규칙**으로 거른다. 여기서는 초안을 그리고,
 * 보내기 · 저장 · 덮어쓰기 확인만 한다. */

/* 지금까지 찍은 점으로 코스를 다시 짠다. 찍을 때마다 부른다 — 어디서 막히는지
 * 바로 보여야 한다. **실패하면 방금 찍은 점만 버린다** (`postVia` 와 같은 규약). */
async function postPatrol() {
  let ok = true;
  S.patrolBusy = true;
  updateHint();
  try {
    S.patrol = await api('/api/patrol-route/build', { points: S.pending });
  } catch (e) {
    S.pending.pop();
    fail(e);
    ok = false;
  }
  S.patrolBusy = false;
  hidePatrolAsk();
  renderPatrol();
  viaButtons();
  if (ok) updateHint();
  draw();
}

function renderPatrol() {
  const box = $('patrolDraft');
  const p = S.patrol;
  const info = S.patrolInfo || {};
  if (!p) {
    box.className = 'draft dim';
    box.textContent = '초안 없음 — `순찰 루트` 모드에서 지도를 찍는다';
  } else {
    box.className = 'draft';
    const from = p.route_code ? '<b>' + escapeHtml(p.route_code) + '</b> 불러옴 · ' : '초안 · ';
    // 판단이 받는 상한(MAX_SEAM_TURN_DEG 120°)보다 한참 아래여도 90° 가 넘으면 짚어 둔다 —
    // 차가 그 자리에서 크게 감속한다.
    const turn = p.max_turn_deg > 90
      ? ' · <span class="warn">최대 꺾임 ' + p.max_turn_deg.toFixed(0) + '°</span>'
      : ' · 최대 꺾임 ' + p.max_turn_deg.toFixed(0) + '°';
    box.innerHTML = from + '링크 <b>' + p.links + '</b> · <b>'
      + (p.meters / 1000).toFixed(2) + ' km</b> 순환' + turn
      + (p.notes || []).map((n) => '<br>· ' + escapeHtml(n)).join('');
  }
  const st = p && p.start;
  $('patrolStart').textContent = !p ? ''
    : st ? '출발 ' + st.start_m.toFixed(0) + ' m 지점 (' + st.position[0].toFixed(1) + ', '
        + st.position[1].toFixed(1) + ') ' + st.heading_deg.toFixed(0) + '°'
        + (st.straight ? '' : '  — 커브(' + st.turn_deg.toFixed(0) + '°)다. 직선을 고르는 편이 낫다')
    : '출발 위치 없음 — PATROL 은 MORAI 가 둔 자리에서 출발한다';
  $('patrolPickStart').disabled = !p;
  $('patrolPickStart').textContent = S.patrolPickStart ? '코스 선 위를 누른다 (다시 누르면 그만)' : '출발 위치 찍기';
  $('patrolPlace').disabled = !st || info.can_place === false;
  $('patrolPlace').title = info.can_place === false ? '시뮬레이터에 붙어 있지 않다 — 차를 옮길 수 없다' : '';
  const code = $('patrolCode').value.trim();
  $('patrolSend').disabled = !p || !code || info.can_send === false;
  $('patrolSave').disabled = !p || !code || info.can_save === false;
  $('patrolSend').title = info.can_send === false
    ? 'ROS 없이 떠 있다 — scenario_node 로 띄워야 판단에 보낸다' : '';
  $('patrolSave').title = info.can_save === false
    ? '코스 표 폴더를 못 찾았다 — EAGLEEYE_COURSES_DIR 로 지정한다' : '';
}

async function pickPatrolStart(p) {
  S.patrolPickStart = false;
  if (!S.patrol) { renderPatrol(); return; }
  try {
    S.patrol.start = await api('/api/patrol-route/start', { chain: S.patrol.chain, point: p });
    updateHint();
  } catch (e) { fail(e); }
  renderPatrol();
  draw();
}

async function loadPatrolList() {
  try { renderPatrolList(await api('/api/patrol-route/list')); }
  catch (e) { fail(e); }
}

function renderPatrolList(info) {
  S.patrolInfo = info;
  renderPatrolRouteSelect();
  $('patrolFile').textContent = info.file
    ? '코스 표 ' + info.file + (info.file_exists ? '' : '  (아직 없다 — 저장하면 만든다)')
    : '코스 표 폴더를 못 찾았다 — 저장할 수 없다';
  const box = $('patrolList');
  box.innerHTML = '';
  const rows = (info.courses || []).map((c) => Object.assign({ inTable: true }, c));
  // 보냈지만 표에 없는 번호 — 판단은 들고 있지만 재기동하면 사라진다.
  for (const code of (info.sent_only || [])) rows.push({ route_code: code, sent: true, inTable: false });
  if (!rows.length) box.innerHTML = '<div class="doc">이 맵의 코스 표가 비었다.</div>';
  rows.forEach((c) => {
    const div = document.createElement('div');
    div.className = 'zone' + (c.inTable ? ' pick' : '');
    const tags = (c.sent ? ' · 이번에 보냄' : '') + (c.inTable ? '' : ' · 표에 없음');
    div.innerHTML = '<b>' + escapeHtml(c.route_code) + '</b> '
      + (c.name ? escapeHtml(c.name) + ' ' : '')
      + '<span class="mono dim">' + (c.links ? '링크 ' + c.links : '') + tags + '</span>';
    if (c.inTable) {
      div.title = '눌러서 불러온다';
      div.onclick = () => loadPatrolCourse(c.route_code);
      const x = document.createElement('button');
      x.className = 'x';
      x.textContent = '✕';
      x.title = '코스 표에서 지운다';
      x.onclick = (ev) => {
        ev.stopPropagation();
        askPatrol('코스 표에서 ' + c.route_code + ' 를 지운다. 판단은 재기동할 때까지 들고 있다.',
          'delete', { route_code: c.route_code }, '지우기');
      };
      div.appendChild(x);
    }
    box.appendChild(div);
  });
  renderPatrol();
}

async function loadPatrolCourse(code) {
  try {
    S.patrol = await api('/api/patrol-route/load', { route_code: code });
    $('patrolCode').value = S.patrol.route_code;
    $('patrolName').value = S.patrol.name || '';
    S.pending = []; S.reachable = null;
    hidePatrolAsk();
    viaButtons(); renderPatrol(); updateHint();
    fitPoints([S.patrol.points]);
    draw();
  } catch (e) { fail(e); }
}

/** 보내기 · 저장. 같은 번호가 있으면 서버가 409 로 되묻고, 여기서 확인받는다. */
function patrolAction(action) {
  if (!S.patrol) return;
  patrolCall(action, {
    route_code: $('patrolCode').value.trim(),
    name: $('patrolName').value.trim(),
    chain: S.patrol.chain,
    // 출발 위치는 저장할 때만 쓴다 — 판단은 받지 않는다(코스 표에만 적힌다).
    start_m: S.patrol.start ? S.patrol.start.start_m : null,
  });
}

async function patrolCall(action, body) {
  try {
    const out = await api('/api/patrol-route/' + action, body);
    // 목록은 다시 받는다 — 보낸 표시(sent_only)까지 서버가 들고 있다.
    await loadPatrolList();
    const done = { send: '판단에 보냈다', save: '코스 표에 적었다', delete: '코스 표에서 지웠다' };
    setHint((out.sent || out.saved || out.deleted) + ' — ' + done[action]);
  } catch (e) {
    if (e.status === 409 && e.data && e.data.exists) {
      const what = action === 'send'
        ? '보내면 판단이 그 번호를 새 코스로 바꾼다. 지금 그 번호를 돌고 있으면 곧바로 갈아탄다.'
        : '저장하면 코스 표의 그 번호를 덮는다 (주석 메모도 새로 적는다).';
      askPatrol(e.message + '\n' + what, action, body, '덮어쓰기');
      return;
    }
    fail(e);
  }
}

/* 덮어쓰기 · 지우기 확인. `confirm()` 창 대신 카드 안에 띄운다 — 다른 확인(대량 수집
 * 시작)과 같은 모양이라 접힌 카드에도 표가 난다 (`refreshNoteMarks`). */
function askPatrol(text, action, body, yes) {
  S.patrolAsk = { action, body };
  $('patrolAskText').textContent = text;
  $('patrolYes').textContent = yes || '덮어쓰기';
  $('patrolAsk').hidden = false;
  refreshNoteMarks();
}

function hidePatrolAsk() {
  S.patrolAsk = null;
  $('patrolAsk').hidden = true;
  refreshNoteMarks();
}

/* ── 신호등 ───────────────────────────────────────────────
 *
 * 판단은 전부 서버가 한다(`runtime/signals.py`) — 여기서는 고른 신호와 버튼을
 * 그리고, 읽은 색을 지도에 칠한다. */

/** 색 비트 -> 지도에 칠할 색. 모르면 회색이다. */
function signalTint(bits) {
  if (bits === undefined || bits === null) return '#6d7887';
  if (bits & TL.RED) return '#e2615a';
  if (bits & TL.YELLOW) return '#e0a33a';
  if (bits & (TL.GREEN | TL.LEFT)) return '#49c17a';
  return '#6d7887';
}

/* 이 색을 지금 색으로 믿어도 되나. 읽고 있지 않거나 읽은 지 오래됐으면 아니다.
   서버가 `holding` 으로 "붙들기만 도는 중" 을 알려준다 (`runtime/signals.view`). */
const SIGNAL_STALE_SEC = 3;
function signalsAreStale(sig) {
  if (!sig || !sig.connected) return true;
  if (!sig.watching) return true;
  return sig.age === null || sig.age === undefined || sig.age > SIGNAL_STALE_SEC;
}

/** 20 -> '황+녹'. 서버 `signals.color_name` · 제어 노드 상태 줄과 같은 표기다. */
function signalName(bits) {
  if (bits === undefined || bits === null) return '없음';
  const lit = [[TL.RED, '적'], [TL.YELLOW, '황'], [TL.GREEN, '녹'], [TL.LEFT, '좌']]
    .filter((p) => bits & p[0]).map((p) => p[1]);
  return lit.join('+') || String(bits);
}

/* 색을 읽는 것은 주행 루프와 같은 gRPC 연결을 쓴다. 그래서 이 모드를 켠 동안만
   읽는다 (`runtime/signals.py` 머리말). */
async function watchSignals(on) {
  try { S.signals = await api('/api/signal/watch', { on: !!on }); }
  catch (e) { fail(e); }
  renderSignals();
}

/** 지도에서 신호를 고른다. 가장 가까운 차량 신호는 서버가 고른다. */
async function pickSignal(p) {
  try {
    S.signalPick = await api('/api/signal/pick', { position: p });
    // **묶음 크기를 같이 알린다.** 신호 하나만 걸면 그 접근로의 머리 하나만
    // 바뀌고 나머지는 주기대로 적색이 된다 (`runtime/signals.py` 머리말).
    const n = (S.signalPick.group || []).length;
    setHint('신호 ' + S.signalPick.id + ' 를 골랐다'
      + (n > 1 ? ' (연동 ' + n + '개가 같이 바뀐다)' : '')
      + ' — 오른쪽 `신호등` 카드에서 색을 정한다');
  } catch (e) { S.signalPick = null; fail(e); }
  renderSignals();
  draw();
}

async function setSignal(color) {
  if (!S.signalPick) return;
  try { S.signals = await api('/api/signal', { id: S.signalPick.id, color }); }
  catch (e) { fail(e); }
  renderSignals();
  draw();
}

async function releaseSignal(id) {
  try { S.signals = await api('/api/signal/release', { id: id || null }); }
  catch (e) { fail(e); }
  renderSignals();
  draw();
}

function renderSignals() {
  const sig = S.signals || {};
  const colors = sig.colors || {};
  const held = sig.held || {};
  const pick = S.signalPick;

  $('signalPicked').textContent = pick
    ? pick.id + ((pick.group || []).length > 1 ? '  +' + (pick.group.length - 1) : '')
    : '없음';
  $('signalColor').textContent = pick ? signalName(colors[pick.id]) : '—';

  // 못 하는 상황이면 그 까닭을 여기 적는다. 버튼만 비활성으로 두면 왜인지 모른다.
  let text = '';
  if (!sig.connected) text = '시뮬레이터에 연결되지 않았다 — 색을 읽지도 바꾸지도 못한다';
  else if (!sig.watching && sig.holding) {
    // **붙들기는 돌고 있다.** 색만 안 읽는다 — 이 구분이 없으면 "고정했는데
    // 풀렸나" 로 읽힌다 (`runtime/signals.py` 머리말).
    text = '붙들기는 돌고 있다. 색은 읽지 않는 중이라 지도의 네모가 '
      + (sig.age === null || sig.age === undefined ? '오래된 값' : sig.age + '초 전 값')
      + '이다 — `신호 제어` 모드를 켜면 다시 읽는다';
  } else if (!sig.watching) text = '`신호 제어` 모드를 켜면 색을 1초마다 읽는다';
  else if (sig.error) text = sig.error;
  else if (sig.age !== null && sig.age !== undefined && sig.age > SIGNAL_STALE_SEC) {
    text = '색을 읽은 지 ' + sig.age + '초 됐다 — 시뮬레이터 응답이 늦다';
  }
  else if (pick && (sig.missing || []).indexOf(pick.id) >= 0) {
    text = '시뮬레이터가 모르는 신호다 — 맵 판본이 다르다';
  }
  $('signalNote').hidden = !text;
  $('signalNote').textContent = text;
  refreshNoteMarks();

  const box = $('signalButtons');
  box.innerHTML = '';
  for (const c of (S.signalColors || [])) {
    const b = document.createElement('button');
    b.textContent = c.label;
    b.className = 'ghost';
    b.disabled = !pick || !sig.connected;
    if (pick && held[pick.id] && held[pick.id].color === c.value) b.classList.add('held');
    b.onclick = () => setSignal(c.value);
    box.appendChild(b);
  }
  const auto = document.createElement('button');
  auto.textContent = '자동';
  auto.className = 'ghost';
  auto.disabled = !pick || !held[pick.id];
  auto.onclick = () => releaseSignal(pick.id);
  box.appendChild(auto);

  // 붙들어 둔 것을 **묶음 한 줄로 접는다.** 묶음이 4개짜리면 6개만 걸어도
  // 24줄이 된다. 사람이 고른 신호(`lead`)가 줄의 이름이다.
  const groups = {};
  for (const id of Object.keys(held)) {
    const lead = held[id].lead || id;
    (groups[lead] = groups[lead] || []).push(id);
  }
  const list = $('signalHeld');
  list.innerHTML = '';
  for (const lead of Object.keys(groups).sort()) {
    const members = groups[lead].sort();
    const row = document.createElement('div');
    row.className = 'zone';
    const dot = document.createElement('span');
    dot.className = 'sig-dot';
    dot.style.background = signalTint(held[lead].color);
    const label = document.createElement('span');
    label.className = 'grow';
    // 되돌아간 것과 다시 건 횟수는 **묶음 안의 어느 신호든** 모아 보여 준다 —
    // 한 머리만 덮여도 그 접근로는 반쯤 풀린 것이다.
    const off = members.filter((id) => colors[id] !== undefined
                                    && colors[id] !== held[id].color);
    const again = members.reduce((n, id) => n + ((sig.reasserts || {})[id] || 0), 0);
    label.textContent = lead + '  ' + signalName(held[lead].color)
      + (members.length > 1 ? '  · 연동 ' + members.length : '')
      + (off.length ? '  (지금 ' + signalName(colors[off[0]]) + ' 인 것 '
                    + off.length + '개)' : '')
      + (again ? '  · 다시 건 ' + again + '회' : '');
    const x = document.createElement('button');
    x.className = 'x';
    x.textContent = '자동';
    x.onclick = () => releaseSignal(lead);
    row.append(dot, label, x);
    list.appendChild(row);
  }
}

/* 계획 묶음에서 한 신호가 낼 색. 주행 방향은 적->녹, 교차 방향은 그 반대다.
   교차 방향을 녹색으로 두는 것이 이 계획의 목적이다 — 신호 대기 동안 교차로를
   지나가는 NPC 가 있어야 장면이 산다 (`runtime/signal_plan.py`). */
function planColors(entry) {
  return entry.cross ? { red: TL.GREEN, green: TL.RED }
                     : { red: TL.RED, green: TL.GREEN };
}

function takeSignalIntoDraft() {
  const pick = S.signalPick;
  if (!pick) return setHint('먼저 지도에서 신호를 고른다', true);
  if (S.planDraft.some((e) => e.id === pick.id)) {
    return setHint('이미 묶음에 있는 신호다', true);
  }
  // 첫 번째는 주행 방향, 그다음부터는 교차 방향으로 둔다. 가장 흔한 쓰임이고
  // 줄을 눌러 바꿀 수 있다.
  S.planDraft.push({ id: pick.id, cross: S.planDraft.length > 0 });
  renderPlanDraft();
}

function renderPlanDraft() {
  const box = $('planDraft');
  box.innerHTML = '';
  if (!S.planDraft.length) {
    box.innerHTML = '<div class="doc">묶음 비어 있음. 신호를 골라 담는다.</div>';
    applyEditLock();
    return;
  }
  S.planDraft.forEach((entry, i) => {
    const c = planColors(entry);
    const div = document.createElement('div');
    div.className = 'zone';
    const dot = document.createElement('span');
    dot.className = 'sig-dot';
    dot.style.background = signalTint(c.red);
    const label = document.createElement('span');
    label.className = 'grow';
    // **방향과 주 신호는 다른 것이다.** 주 신호는 발동 지점의 기준(첫 줄)이고,
    // 방향은 그 신호가 낼 색이다. 첫 줄을 교차로 바꿔도 기준은 그대로다.
    label.innerHTML = '<b>' + (entry.cross ? '교차' : '주행') + '</b> '
      + (i === 0 ? '<span class="dim">주</span> ' : '')
      + '<span class="mono dim">' + entry.id + ' · '
      + signalName(c.red) + ' → ' + signalName(c.green) + '</span>';
    // 줄을 누르면 방향이 바뀐다. 첫 줄은 주 신호라 발동 지점의 기준이지만
    // 방향까지 주행으로 고정할 이유는 없다.
    div.onclick = () => { entry.cross = !entry.cross; renderPlanDraft(); };
    const x = document.createElement('button');
    x.className = 'x';
    x.textContent = '✕';
    x.onclick = (ev) => {
      ev.stopPropagation();
      S.planDraft.splice(i, 1);
      renderPlanDraft();
    };
    div.append(dot, label, x);
    box.appendChild(div);
  });
  applyEditLock();
}

async function addSignalPlan() {
  if (!S.planDraft.length) return;
  const body = {
    lights: S.planDraft.map((e) => Object.assign({ id: e.id }, planColors(e))),
    lead_m: Number($('planLead').value),
    hold_sec: Number($('planHold').value),
    max_wait_sec: Number($('planWait').value),
    timer: $('planTimer').checked,
    from_stop: $('planFromStop').checked,
  };
  try {
    S.signalPlans = await api('/api/signal/plan', body);
    S.planDraft = [];
    renderPlanDraft();
    renderSignalPlans();
  } catch (e) { fail(e); }
}

function renderSignalPlans() {
  const box = $('signalPlans');
  box.innerHTML = '';
  const plans = S.signalPlans || [];
  if (!plans.length) {
    box.innerHTML = '<div class="doc">계획 없음. 신호는 교차로 주기대로 돈다.</div>';
    return;
  }
  plans.forEach((plan) => {
    const div = document.createElement('div');
    div.className = 'zone' + (plan.off_route ? ' off' : '');
    const ids = plan.lights.map((l) => l.id).join(' · ');
    // 발동 지점을 못 찾은 계획은 **지우지 않고 그렇다고 적는다.** 경로를 다시
    // 찍으면 살아날 수 있다.
    const where = plan.off_route
      ? '<span class="dim">경로 위에 정지선이 없다 — 발동하지 않는다</span>'
      : '<span class="mono dim">' + plan.s_trigger.toFixed(0) + ' m 발동 (정지선 '
        + plan.s_stop_line.toFixed(0) + ' m) · '
        + (plan.timer
            ? (plan.from_stop ? '정지' : '발동') + ' 뒤 ' + plan.hold_sec + '초'
            : '타이머 끔')
        + '</span>';
    div.innerHTML = '<b>' + ids + '</b>' + where;
    const x = document.createElement('button');
    x.className = 'x';
    x.textContent = '✕';
    x.onclick = async () => {
      try {
        S.signalPlans = await api('/api/signal/plan', { index: plan.index });
        renderSignalPlans();
      } catch (e) { fail(e); }
    };
    div.appendChild(x);
    box.appendChild(div);
  });
  // 큐가 계획을 번호로 가리킨다. 목록이 바뀌면 드롭다운도 같이 바뀌어야 한다.
  renderCuePlans();
  applyEditLock();
}

/* ── 화면 갱신 ────────────────────────────────────────── */
function setHint(text, bad) {
  const el = $('hint');
  el.textContent = text;
  el.className = bad ? 'bad-text' : 'dim';
  el.style.color = bad ? 'var(--bad)' : '';
}

function updateHint() {
  if (S.batchRunning) {
    return setHint('대량 수집 중 — 지도는 지금 도는 run 의 경로와 주입 구간을'
      + ' 보여 준다. 편집은 멈춘 뒤에');
  }
  if (S.mode === 'pan') return setHint('지도 이동 전용. 클릭해도 아무 일도 없다');
  if (S.mode === 'signal') {
    return setHint(S.signalPick
      ? '신호 ' + S.signalPick.id + ' 선택됨 — 색은 오른쪽 `신호등` 카드에서 정한다'
      : '정지선 근처를 눌러 신호를 고른다  (네모가 지금 색이다)');
  }
  if (S.mode === 'via') {
    if (S.pending.length === 0) return setHint('지도를 눌러 출발점을 찍는다');
    if (S.pending.length === 1) return setHint('다음 점을 찍는다  (옆 차선을 찍으면 그 차선으로 바꾼다)');
    return setHint('경유점 ' + (S.pending.length - 2) + '개  ·  계속 찍거나'
      + ' 더블클릭 / `경로 완성` 으로 끝낸다  (Esc 로 마지막 점 취소)');
  }
  if (S.mode === 'npc') {
    if ($('npcKind').value === 'STOPPED') {
      return setHint('지도를 눌러 정지 차량을 놓는다  (도로에 붙는다)');
    }
    const what = $('npcKind').value === 'WAITING' ? '대기 차량' : '주행 NPC';
    if (S.pending.length === 0) return setHint(what + ' 의 출발점을 찍는다');
    if (S.pending.length === 1) {
      return setHint('갈 길을 순서대로 찍는다  ·  마지막 점이 도착점이다'
        + '  (도착하면 ' + $('npcAction').selectedOptions[0].text + ')');
    }
    return setHint('경유점 ' + (S.pending.length - 2) + '개  ·  계속 찍거나'
      + ' 더블클릭 / `NPC 놓기` 로 끝낸다  (Esc 로 마지막 점 취소)');
  }
  if (S.mode === 'patrol') {
    if (S.patrolBusy) return setHint('코스를 짜는 중');
    if (S.pending.length === 0) {
      return setHint(S.patrol
        ? '초안이 있다 — 새로 찍으면 새 코스를 짠다  ·  오른쪽 `순찰 루트` 카드에서 보내거나 저장한다'
        : '달릴 순서대로 찍는다  ·  두 번째 점부터 코스를 짜고, 마지막 점에서 첫 점으로 닫는다');
    }
    if (S.pending.length === 1) {
      return setHint('다음 점을 찍는다  ·  두 번째 점부터 코스를 짠다  (옆 차로가 아니라 같은 차로를 따라 찍는다)');
    }
    return setHint('점 ' + S.pending.length + '개  ·  마지막 점에서 첫 점으로 돌아와 닫는다'
      + '  ·  계속 찍거나 더블클릭 / `코스 완성`  (Esc 로 마지막 점 취소)');
  }
  if (S.mode === 'escort') {
    if ((S.escorts || []).length >= (S.maxEscorts || 5)) {
      return setHint('동행 차량은 ' + (S.maxEscorts || 5) + '대까지다  ·  한 대를'
        + ' 지우고 다시 놓는다', true);
    }
    if (S.pending.length === 0) return setHint('동행 차량의 출발점을 찍는다');
    if (S.pending.length === 1) {
      return setHint('갈 길을 순서대로 찍는다  ·  마지막 점이 도착점이다'
        + '  (도착하면 그 자리에 선다)');
    }
    return setHint('경유점 ' + (S.pending.length - 2) + '개  ·  계속 찍거나'
      + ' 더블클릭 / `차량 놓기` 로 끝낸다  (Esc 로 마지막 점 취소)');
  }
  const what = S.mode === 'route' ? ['출발점', '도착점'] : ['구간 시작', '구간 종료'];
  if (S.pending.length === 0) setHint('지도를 눌러 ' + what[0] + '을 찍는다');
  else setHint(what[1] + '을 찍는다  (같은 곳을 다시 찍으면 한 지점 주입)');
}

function renderRoute() {
  const el = $('routeInfo');
  if (!S.route) {
    el.textContent = '경로 없음';
    el.className = 'strip dim';
    renderZones([]);
    return;
  }
  const r = S.route;
  const snap = Math.max(r.start.snap_distance, r.goal.snap_distance);
  const bits = [
    '경로 ' + r.length.toFixed(0) + ' m',
    '링크 ' + r.links.length + '개',
    '점 ' + r.point_count,
    '출발 ' + r.start.link,
    '도착 ' + r.goal.link,
  ];
  if ((r.vias || []).length) bits.splice(3, 0, '경유 ' + r.vias.length + '개');
  if ((r.lane_changes || []).length) {
    bits.splice(4, 0, '차선 변경 ' + r.lane_changes.length + '회');
  }
  el.textContent = bits.join('  ·  ')
    + (snap > 2 ? '   (클릭 지점에서 ' + snap.toFixed(1) + ' m 떨어진 차로에 붙였다)' : '');
  el.className = 'strip' + (snap > 2 ? ' ' : ' dim');
  renderZones(r.zones || []);
  /* NPC 는 **경로가 있을 때만** 여기서 갈아끼운다. 경로가 없는 가지에서 비우면
     사람이 지도에 찍어 둔 NPC 가 사라진다 — 구간과 달리 NPC 는 경로에 매이지
     않는다 (`runtime/app.py` 의 NPC 절). */
  if (r.npcs) renderNpcs(r.npcs);
}

function renderNpcs(npcs) {
  S.npcs = npcs || [];
  const box = $('npcs');
  box.innerHTML = '';
  if (!S.npcs.length) {
    box.innerHTML = '<div class="doc">NPC 없음. 도로에 PATROL 과 SUSPECT 뿐이다.</div>';
    // **여기서도 대상 드롭다운을 다시 채운다.** 빼면 NPC 를 모두 지운 뒤에도
    // 지난 차들이 골라지는 채로 남아, 없는 차에 큐를 걸게 된다.
    renderCueTargets();
    applyEditLock();
    draw();
    return;
  }
  S.npcs.forEach((n) => {
    const div = document.createElement('div');
    div.className = 'zone';
    const where = '(' + n.start[0].toFixed(0) + ', ' + n.start[1].toFixed(0) + ')';
    // 도착점을 든 차는 전부 적는다 — 주행과 **대기** 둘 다다.
    //
    // 거리는 **도로를 따라간 길이**다 (`app._npc_path`). 좌표만으로는 그 차가
    // 제 시간에 도착할지 가늠할 수 없는데, 교차 NPC 는 SUSPECT 가 서 있는
    // 동안 교차로를 지나야 한다. 길을 못 찾았으면 그렇다고 적는다 — 그 차는
    // 놓여는 있어도 목적지까지 갈 길이 없다.
    const far = n.goal
      ? (n.path_m ? ' · 길 ' + n.path_m.toFixed(0) + ' m'
                  : ' · <b>길 없음</b>')
      : '';
    const tail = n.goal
      ? ' → (' + n.goal[0].toFixed(0) + ', ' + n.goal[1].toFixed(0) + ') · '
        + n.action_label
      : '';
    /* 대량 수집이 놓은 NPC 는 자리를, 속도를 건 NPC 는 그 속도를 들고
       온다. 좌표만 적으면 배치가 도는 동안 "앞차인지 옆차인지" 를 못 가리고,
       손으로 놓은 차도 제 속도로 달릴지 60 으로 달릴지가 목록에 안 보인다. */
    const marks = [n.slot, n.speed_kmh ? n.speed_kmh.toFixed(0) + ' km/h' : null]
      .filter(Boolean);
    const badge = marks.length
      ? ' <span class="mono dim">' + escapeHtml(marks.join(' ')) + '</span>'
      : '';
    /* 겉모습은 **색 점 + 차종**으로 적는다. 지도 마커도 같은 색이라 목록의 N1 과
       지도의 N1 이 눈으로 이어진다. */
    const looks = ' <span class="dim">'
      + '<span class="swatch" style="background:' + escapeHtml(n.color_hex || '#888')
      + '"></span>' + escapeHtml(n.model_label || '') + '</span>';
    div.innerHTML =
      '<b>N' + (n.index + 1) + ' ' + n.label + '</b>' + badge + looks
      + '<span class="mono dim">' + where + tail + far + '</span>';
    const x = document.createElement('button');
    x.className = 'x';
    x.textContent = '✕';
    x.onclick = async () => {
      try {
        // NPC 를 지우면 그 차를 몰던 큐가 사라지고 뒤의 큐는 번호가 밀린다
        // (`app._shift_cue_targets`). 응답이 둘 다 싣고 오므로 같이 그린다 —
        // 따로 받으면 두 목록이 한 세대 어긋나 보인다.
        const out = await api('/api/npcs/remove', { index: n.index });
        renderNpcs(out.npcs);
        renderCues(out.cues);
      } catch (e) { fail(e); }
    };
    div.appendChild(x);
    box.appendChild(div);
  });
  renderCueTargets();
  applyEditLock();
  draw();
}

/* 동행 차량 목록. NPC 와 따로 그리는 까닭은 **적을 것이 다르기 때문**이다 —
   도착 동작도 자리(slot)도 없고, 속도는 상한이 아니라 목표다. 큐 대상도
   아니므로 드롭다운을 다시 채우지 않는다 (`runtime/escorts.py`). */
function renderEscorts(escorts) {
  S.escorts = escorts || [];
  const box = $('escorts');
  box.innerHTML = '';
  if (!S.escorts.length) {
    box.innerHTML = '<div class="doc">동행 차량 없음.</div>';
    applyEditLock();
    draw();
    return;
  }
  S.escorts.forEach((e) => {
    const div = document.createElement('div');
    div.className = 'zone';
    const where = '(' + e.start[0].toFixed(0) + ', ' + e.start[1].toFixed(0) + ')'
      + ' → (' + e.goal[0].toFixed(0) + ', ' + e.goal[1].toFixed(0) + ')';
    /* 길이를 적는다. 이 차들은 **우리가 그 점열을 따라 몰기 때문에** 길이가
       곧 주행 거리이고, SUSPECT 경로보다 짧으면 run 중간에 서 버린다. */
    const far = e.path_m ? ' · 길 ' + e.path_m.toFixed(0) + ' m' : '';
    const pace = e.max_velocity_kmh
      ? e.max_velocity_kmh.toFixed(0) + ' km/h' : 'SUSPECT 속도';
    const vias = (e.vias || []).length ? ' · 경유 ' + e.vias.length + '개' : '';
    const looks = ' <span class="dim">'
      + '<span class="swatch" style="background:' + escapeHtml(e.color_hex || '#888')
      + '"></span>' + escapeHtml(e.model_label || '') + '</span>';
    div.innerHTML =
      '<b>E' + (e.index + 1) + '</b> <span class="mono dim">' + escapeHtml(pace)
      + '</span>' + looks
      + '<span class="mono dim">' + where + vias + far + '</span>';
    const x = document.createElement('button');
    x.className = 'x';
    x.textContent = '✕';
    x.onclick = async () => {
      try {
        renderEscorts((await api('/api/escorts/remove',
                                 { index: e.index })).escorts);
      } catch (err) { fail(err); }
    };
    div.appendChild(x);
    box.appendChild(div);
  });
  applyEditLock();
  draw();
}

/* ── 차량 큐 ──────────────────────────────────────────────
 *
 * 판정은 전부 서버가 한다(`runtime/cues.py`) — 여기서는 대상·조건·동작을 고르고
 * 목록과 진행을 그린다. 트리거·동작·외부 신호의 **종류는 서버가 보낸 표로**
 * 그리므로(`/api/bootstrap`) 종류가 늘어도 이 파일을 고치지 않는다. */

/** 대상 NPC 드롭다운. NPC 목록이 바뀔 때마다 다시 채운다. */
function renderCueTargets() {
  const sel = $('cueTarget');
  const keep = sel.value;
  sel.innerHTML = (S.npcs || []).map((n) =>
    '<option value="' + n.index + '">N' + (n.index + 1) + ' ' + n.label
    + '</option>').join('');
  if (!S.npcs || !S.npcs.length) {
    sel.innerHTML = '<option value="">NPC 를 먼저 놓는다</option>';
  } else if (keep !== '' && sel.querySelector('option[value="' + keep + '"]')) {
    sel.value = keep;
  }
}

/** 신호 계획 드롭다운. `AFTER_SIGNAL` 트리거가 쓴다. */
function renderCuePlans() {
  const sel = $('cuePlan');
  const keep = sel.value;
  const plans = S.signalPlans || [];
  sel.innerHTML = plans.length
    ? plans.map((p) => '<option value="' + p.index + '">계획 ' + (p.index + 1)
        + ' · ' + escapeHtml(p.lights.map((l) => l.id).join(' ')) + '</option>').join('')
    : '<option value="">신호 계획을 먼저 만든다</option>';
  if (keep !== '' && sel.querySelector('option[value="' + keep + '"]')) sel.value = keep;
}

/** 주입 구간 이름표 — '구간 2 · 사행 (지나는 순서 1번째)'. 서버 `app.zone_label` 과 같은 규칙이다.
 *  저장값은 찍은 순서의 번호지만 사람은 SUSPECT 가 지나는 순서로 생각한다. */
function cueZoneLabel(z, zones) {
  const order = zones.filter((q) => q.s_start != null)
    .slice().sort((a, b) => a.s_start - b.s_start).map((q) => q.index);
  const rank = order.indexOf(z.index);
  return '구간 ' + (z.index + 1) + ' · ' + z.label
    + (rank >= 0 ? ' (지나는 순서 ' + (rank + 1) + '번째)' : ' (경로 밖)');
}

/** 주입 구간 드롭다운. `AFTER_ZONE` 트리거가 쓴다 — **지나는 순서로** 늘어놓는다. */
function renderCueZones() {
  const sel = $('cueZone');
  const keep = sel.value;
  const zones = S.zones || [];
  const sorted = zones.slice().sort((a, b) =>
    (a.s_start == null ? Infinity : a.s_start) - (b.s_start == null ? Infinity : b.s_start));
  sel.innerHTML = zones.length
    ? sorted.map((z) => '<option value="' + z.index + '">' + escapeHtml(cueZoneLabel(z, zones))
        + '</option>').join('')
    : '<option value="">주입 구간을 먼저 찍는다</option>';
  if (keep !== '' && sel.querySelector('option[value="' + keep + '"]')) sel.value = keep;
}

/** 이 동작이 대상 NPC 없이 SUSPECT 에 거는 것인가 (`config.CUE_ACTIONS_NO_TARGET`). */
function cueActionNoTarget(key) { return ['TRACK_SUSPECT', 'AI_SUSPECT', 'AI_CONFIRM'].includes(key); }

/** 트리거에 따라 보일 칸이 갈린다. 서버의 `field` 가 어느 칸인지 알려준다. */
function renderCueTrigger() {
  const key = $('cueTrigger').value;
  const spec = (S.cueTriggers || {})[key] || {};
  $('cueTriggerDoc').textContent = spec.doc || '';
  $('cueSField').hidden = spec.field !== 's';
  $('cuePlanField').hidden = spec.field !== 'plan';
  $('cueNameField').hidden = spec.field !== 'name';
  $('cueZoneField').hidden = spec.field !== 'zone';
}

/** 동작에 따라 속도 칸을 보인다. `SPEED` 는 필수, `GO` 는 선택이다. SUSPECT 추적은 대상 NPC 를 고르지 않는다. */
function renderCueAction() {
  const key = $('cueAction').value;
  $('cueActionDoc').textContent = ((S.cueActions || {})[key] || {}).doc || '';
  $('cueSpeedField').hidden = !(key === 'SPEED' || key === 'GO');
  $('cueSpeed').required = key === 'SPEED';
  $('cueTargetField').hidden = cueActionNoTarget(key);
  applyEditLock();
}

function renderCues(cues) {
  if (cues) S.cues = cues;
  const box = $('cues');
  box.innerHTML = '';
  const list = S.cues || [];
  if (!list.length) {
    box.innerHTML = '<div class="doc">큐 없음. NPC 는 시나리오가 뜰 때 한꺼번에'
      + ' 출발한다.</div>';
    applyEditLock();
    return;
  }
  list.forEach((c) => {
    const div = document.createElement('div');
    // 대상이 사라진 큐는 **지우지 않고 그렇다고 적는다** — 구간이 경로에서
    // 벗어났을 때와 같은 처리다.
    div.className = 'zone' + (c.target_missing ? ' off' : '');
    let when = c.trigger_label;
    if (c.trigger === 'AT_S') when += ' ' + Number(c.s).toFixed(0) + ' m';
    else if (c.trigger === 'AFTER_SIGNAL') when += ' ' + (c.plan + 1);
    else if (c.trigger === 'EXTERNAL') when += ' · ' + c.name_label;
    else if (c.trigger === 'AFTER_ZONE') when += ' · ' + c.zone_label;
    if (c.delay_sec) when += ' +' + c.delay_sec + '초';
    const pace = c.speed_kmh ? ' ' + Number(c.speed_kmh).toFixed(0) + ' km/h' : '';
    // 주행 중이면 어디까지 왔는지 덧붙인다 (`runner.snapshot` 의 cue_state).
    const live = (S.live.cue_state || []).find((s) => s.index === c.index);
    const mark = !live || live.state === 'ARMED' ? ''
      : (live.state === 'WAITING'
          ? ' <span class="mono">대기 ' + (live.remain || 0) + '초</span>'
          : ' <span class="mono">발동함</span>');
    div.innerHTML = '<b>Q' + (c.index + 1) + ' ' + escapeHtml(c.target_label)
      + ' · ' + escapeHtml(c.action_label + pace) + '</b>' + mark
      + '<span class="mono dim">' + escapeHtml(when) + '</span>';
    const x = document.createElement('button');
    x.className = 'x';
    x.textContent = '✕';
    x.onclick = async () => {
      try { renderCues((await api('/api/cues/remove', { index: c.index })).cues); }
      catch (e) { fail(e); }
    };
    div.appendChild(x);
    box.appendChild(div);
  });
  applyEditLock();
}

/* ── 추적 카드 ─────────────────────────────────────────────
 * 판단 노드가 지금 누구를 쫓는지(`runtime/tracking_view.py`). 0.5초 폴링마다 통째로 다시 그린다 — 누를
 * 것이 버튼 하나뿐이고 그 버튼은 다시 만들지 않는다. */
function renderTracking(t, status) {
  t = t || {};
  $('trackState').textContent = t.label || '판단 노드 신호 없음';
  const pill = $('trackPill');
  // 제어 노드가 죽으면 판단은 멀쩡히 순찰을 내는데 차가 선다 — 판단 상태보다 먼저 보인다(`tracking_view.CONTROL_STALE_SEC`).
  const ctl = t.control || {};
  if (!t.connected) { pill.className = 'pill bad'; pill.textContent = '신호 없음'; }
  else if (!ctl.alive) { pill.className = 'pill bad'; pill.textContent = '제어 신호 없음'; }
  else if (t.chasing) { pill.className = 'pill warn'; pill.textContent = '추적 발동'; }
  else if (t.following) { pill.className = 'pill run'; pill.textContent = '대상 있음'; }
  else { pill.className = 'pill ok'; pill.textContent = '추적 아님'; }
  const reason = $('trackReason');
  reason.hidden = !t.reason;
  reason.textContent = t.reason || '';

  $('trackControl').innerHTML = ctl.alive
    ? '<div class="dim">제어 노드 지령 받는 중</div>'
    : '<div class="bad"><b>제어 노드 신호 없음</b> — '
      + (ctl.age_sec == null ? '한 번도 못 받았다' : ctl.age_sec.toFixed(0) + '초째 /control/cmd 가 없다')
      + '. 판단이 순찰을 내도 차가 안 움직인다 — 스택 터미널에서 control_node 가 죽었는지 본다</div>';

  const lines = [];
  const g = t.target;
  if (!g) {
    lines.push('<div class="dim">쫓는 차 없음</div>');
  } else {
    lines.push('<div><b class="mono">' + escapeHtml(g.track_id) + '</b> · 위험도 ' + g.risk
      + (t.chase_sec != null ? ' · 추적 ' + t.chase_sec.toFixed(0) + '초째' : '') + '</div>');
    if (g.truth) {
      // 참값 대상(S15P21A205-238) — 판단 · 제어가 SUSPECT 참값을 대상 자체로 쫓는다. 인지 트랙과 짝지을 것이 없다.
      lines.push(g.seen
        ? '<div class="dim">속도 ' + g.speed_kmh + ' km/h'
          + (g.gap_m != null ? ' · PATROL 과 ' + g.gap_m + ' m' : '') + '</div>'
          + '<div class="ok">SUSPECT 참값을 대상으로 쫓는다</div>'
        : '<div class="dim">SUSPECT 참값 없음 (주행 중이 아니다)</div>');
    } else if (!g.seen) {
      lines.push('<div class="warn">인지 트랙에 이 번호가 지금 안 보인다</div>');
    } else {
      lines.push('<div class="dim">속도 ' + g.speed_kmh + ' km/h'
        + (g.gap_m != null ? ' · PATROL 과 ' + g.gap_m + ' m' : '') + '</div>');
      if (g.match === true) {
        lines.push('<div class="ok">SUSPECT 와 ' + g.suspect_m + ' m — 같은 차</div>');
      } else if (g.match === false) {
        lines.push('<div class="bad">SUSPECT 와 ' + g.suspect_m + ' m — 다른 차를 쫓고 있다</div>');
      } else {
        lines.push('<div class="dim">SUSPECT 참값 없음 (주행 중이 아니다)</div>');
      }
    }
  }
  $('trackTarget').innerHTML = lines.join('');

  const cues = t.cues || [];
  $('trackCues').innerHTML = cues.length
    ? cues.map((c) => {
        const mark = c.state === 'FIRED' ? '<span class="ok">보냄</span>'
          : c.state === 'WAITING' ? '<span class="warn">대기 ' + (c.remain || 0) + '초</span>'
            : '<span class="dim">기다림</span>';
        return '<div>Q' + (c.index + 1) + ' ' + escapeHtml(c.action_label || '') + ' · ' + escapeHtml(c.label)
          + ' — ' + mark + '</div>';
      }).join('')
    : '<div class="dim">SUSPECT 추적 큐 없음 — 차량 큐에서 동작 「SUSPECT 추적」을 건다</div>';

  // 관제 표시 모의 AI(demo_monitor) — 꺼져 있으면 null.
  const d = t.demo;
  $('trackDemo').innerHTML = d
    ? '<div>단계 <b class="' + (d.stage === 'CONFIRMED' ? 'bad' : d.stage === 'SUSPECT' ? 'warn' : 'ok') + '">'
      + escapeHtml(d.stage_label) + '</b> · SUSPECT ' + escapeHtml(d.suspect || '번호 전')
      + ' · 점수 ' + (d.score != null ? d.score : '-') + (d.suspect && !d.suspect_visible ? ' (화면 밖)' : '')
      + '</div><div class="dim">관제 목록 ' + d.visible + '대</div>'
    : '<div class="dim">모의 AI 꺼짐 — 스택을 demo_monitor:=true 로 띄우고 시작한다</div>';
  $('aiSuspect').disabled = !d || status !== 'RUNNING' || d.stage !== 'NORMAL';
  $('aiConfirm').disabled = !d || status !== 'RUNNING' || d.stage === 'CONFIRMED';

  const h = t.hint;
  let hint = '';
  if (h) {
    const from = h.source === 'manual' ? '버튼' : (h.zone != null ? '구간 ' + (h.zone + 1) + ' 뒤' : '큐');
    hint = '<div>힌트 보냄 ' + (h.sent_t != null ? h.sent_t + ' s' : '') + ' (' + escapeHtml(from) + ')</div>';
    const r = h.result;
    if (!r) hint += '<div class="dim">판단 노드 응답 기다림 — 오래가면 demo_hint:=true 로 떴는지 본다</div>';
    else if (r.ok) hint += '<div class="ok">→ ' + (r.track_id === 900000 ? 'SUSPECT 참값' : 'TRACK-' + r.track_id) + ' 지목'
      + (r.distance_m != null ? ' (' + r.distance_m + ' m)' : '') + ' · ' + escapeHtml(r.state || '')
      + (r.reason ? ' · ' + escapeHtml(r.reason) : '') + '</div>';
    else hint += '<div class="bad">실패 — ' + escapeHtml(r.reason || '이유 없음') + '</div>';
  }
  $('trackHint').innerHTML = hint;
  $('trackNow').disabled = status !== 'RUNNING';
}

/** 외부 신호 버튼. 주행 중에만 눌린다 (`runner.fire_external` 이 아니면 버린다). */
function renderExternalButtons() {
  const box = $('externalButtons');
  box.innerHTML = '';
  Object.entries(S.externalNames || {}).forEach(([key, spec]) => {
    const b = document.createElement('button');
    b.className = 'ghost';
    b.textContent = spec.label;
    b.title = spec.doc || '';
    b.dataset.external = key;
    b.onclick = async () => {
      try { await api('/api/cue/fire', { name: key }); } catch (e) { fail(e); }
    };
    box.appendChild(b);
  });
  applyExternalLock();
}

function applyExternalLock() {
  const running = S.live.status === 'RUNNING';
  document.querySelectorAll('#externalButtons button')
    .forEach((el) => { el.disabled = !running; });
}

function renderZones(zones) {
  // 큐가 구간을 번호로 가리킨다(`AFTER_ZONE`). 목록이 바뀌면 드롭다운도 같이 바뀌어야 한다.
  S.zones = zones || [];
  renderCueZones();
  const box = $('zones');
  box.innerHTML = '';
  if (!zones || !zones.length) {
    box.innerHTML = '<div class="doc">구간 없음. 정상 주행으로 돈다.</div>';
    return;
  }
  zones.forEach((z) => {
    const div = document.createElement('div');
    div.className = 'zone' + (z.off_route ? ' off' : '')
      + (S.live.active_zone === z.index ? ' active' : '');
    const len = (z.s_end - z.s_start) || 0;
    div.innerHTML =
      '<b>' + z.label + '</b>'
      + '<span class="mono dim">' + z.s_start.toFixed(0) + '~' + z.s_end.toFixed(0)
      + ' m · ' + len.toFixed(0) + ' m · ' + z.interval + '초</span>'
      + (z.off_route ? '<span class="dim">경로 밖</span>' : '');
    const x = document.createElement('button');
    x.className = 'x';
    x.textContent = '✕';
    x.onclick = async () => {
      try { await api('/api/zones/remove', { index: z.index });
            await fetchRoute(); } catch (e) { fail(e); }
    };
    div.appendChild(x);
    box.appendChild(div);
  });
  applyEditLock();
}

function renderPresets(list) {
  S.presets = list || [];
  renderLinkPresets();
  const box = $('presets');
  box.innerHTML = '';
  if (!S.presets.length) {
    box.innerHTML = '<div class="doc">저장된 설정 없음</div>';
    return;
  }
  S.presets.forEach((p) => {
    const div = document.createElement('div');
    div.className = 'preset';
    div.innerHTML = '<b>' + p.name + '</b><span class="dim mono">' + p.saved + '</span>';
    const load = document.createElement('button');
    load.textContent = '불러오기';
    load.onclick = async () => {
      try { applyConfig(await api('/api/presets/load', { name: p.name }));
            S.route = await api('/api/route'); renderRoute(); draw(); }
      catch (e) { fail(e); }
    };
    const del = document.createElement('button');
    del.textContent = '삭제';
    del.onclick = async () => {
      try { renderPresets((await api('/api/presets/delete', { name: p.name })).presets); }
      catch (e) { fail(e); }
    };
    const sp = document.createElement('span');
    sp.className = 'grow';
    div.appendChild(sp); div.appendChild(load); div.appendChild(del);
    box.appendChild(div);
  });
}

function applyConfig(cfg) {
  S.config = cfg;
  $('mode').value = cfg.mode;
  renderMode(cfg.mode);
  renderPatrolRouteSelect();
  $('mapName').value = cfg.map;
  $('seed').value = cfg.seed;
  $('weather').value = cfg.environment.weather;
  $('hour').value = cfg.environment.hour;
  $('hourVal').textContent = cfg.environment.hour;
  $('gap').value = cfg.patrol.gap_m;
  $('gapVal').textContent = cfg.patrol.gap_m;
  $('patSpeed').value = cfg.patrol.max_speed_kmh;
  $('patVal').textContent = cfg.patrol.max_speed_kmh;
  $('susSpeed').value = cfg.suspect.max_velocity_kmh;
  $('susVal').textContent = cfg.suspect.max_velocity_kmh;
  $('susAvoid').value = cfg.suspect.avoid ? '1' : '0';
  $('patAvoid').value = cfg.patrol.avoid ? '1' : '0';
  $('avoidStart').value = cfg.avoid_start_m;
  $('avoidVal').textContent = cfg.avoid_start_m;
  renderZones(cfg.zones || []);
  renderNpcs(cfg.npcs || []);
  renderEscorts(cfg.escorts || []);
  S.signalPlans = cfg.signal_plan || [];
  renderSignalPlans();
  renderCues(cfg.cues || []);
}

function renderMode(mode) {
  const spec = (S.modes || {})[mode];
  if (!spec) return;
  $('modeDoc').textContent = spec.patrol + ' — ' + spec.doc;
  // 시연 모드에서는 PATROL 을 다른 스택이 몬다. 여기서 간격을 정해도 쓰이지 않는다.
  const collect = mode === 'COLLECT';
  ['gap', 'patSpeed', 'patAvoid'].forEach((id) => { $(id).disabled = !collect; });
  // 순찰 경로는 실제 시연에서만 쓴다 — 수집은 PATROL 을 SUSPECT 경로 시작점에 놓는다.
  $('patrolRouteField').hidden = collect;
  $('patrolRouteDoc').hidden = collect;
}

/** 시나리오 카드의 순찰 경로 드롭다운. 코스 표 목록(`/api/patrol-route/list`)으로 채운다. */
function renderPatrolRouteSelect() {
  const sel = $('patrolRoute');
  if (document.activeElement === sel) return;
  const want = (S.config && S.config.patrol_route) || '';
  const courses = (S.patrolInfo && S.patrolInfo.courses) || [];
  const opts = ['<option value="">(옮기지 않음)</option>'].concat(courses.map((c) =>
    '<option value="' + escapeHtml(c.route_code) + '">' + escapeHtml(c.route_code) + ' '
    + escapeHtml(c.name || '') + (c.start_m === null || c.start_m === undefined
      ? ' — 출발 위치 없음' : ' — 출발 ' + c.start_m.toFixed(0) + ' m') + '</option>'));
  // 설정에 있는데 표에 없는 번호도 보인다 — 조용히 사라지면 저장된 프리셋이 바뀐 줄 모른다.
  if (want && !courses.some((c) => c.route_code === want)) {
    opts.push('<option value="' + escapeHtml(want) + '">' + escapeHtml(want) + ' — 코스 표에 없다</option>');
  }
  sel.innerHTML = opts.join('');
  sel.value = want;
}

/* 경로가 바뀌었으면 다시 받는다.
 *
 * 대량 수집은 run 마다 서버의 경로와 주입 구간을 갈아끼우는데(`runtime/batch.py`)
 * 브라우저는 그 사실을 알 길이 없었다. 그래서 배치 중에는 차량만 움직이고 경로는
 * 배치를 시작하기 전 상태(보통 비어 있음)로 남아 있었다. 세대 번호가 바뀐
 * 순간에만 받으므로, 같은 run 이 도는 동안에는 점열이 오가지 않는다. */
async function syncRoute(rev) {
  if (rev === undefined || rev === null || rev === S.routeRev) return;
  if (S.routeBusy) return;     // 폴링이 응답보다 빠르다. 다음 번에 다시 본다
  try { await fetchRoute(rev); }
  catch (e) { /* 폴링이라 다음 차례에 다시 시도한다 — 세대를 그대로 둔다 */ }
}

/* 경로를 서버에서 다시 받아 화면에 앉힌다.
 *
 * `rev` 는 이 요청을 부르게 만든 세대다. 경로가 비어 있으면 응답(`null`)이 스스로
 * 세대를 말하지 못하므로 이 값으로 받친다 — 받치지 않으면 경로가 없는 동안 폴링이
 * 매번 다르다고 판단해 0.5초마다 `/api/route` 를 계속 부른다. */
async function fetchRoute(rev) {
  S.routeBusy = true;
  try {
    const route = await api('/api/route');
    S.route = (route && route.points) ? route : null;
    // **응답이 스스로 말하는 세대를 기억한다.** 상태에 실렸던 값을 쓰면 두 요청
    // 사이에 run 이 바뀐 경우 한 세대를 건너뛰어, 지난 run 의 경로가 남는다.
    S.routeRev = S.route ? S.route.rev
      : (rev === undefined ? S.routeRev : rev);
    renderRoute();
    draw();
  } finally {
    S.routeBusy = false;
  }
}

/* 경로를 **돌려주는** API(경로 지정)의 응답을 앉힌다. 세대까지 같이 기억한다 —
   안 그러면 폴링이 곧바로 같은 경로를 한 번 더 받아 온다. */
function useRoute(route) {
  S.route = (route && route.points) ? route : null;
  if (S.route) S.routeRev = S.route.rev;
  renderRoute();
}

function renderState(st) {
  S.live = st || {};
  const pill = $('status');
  pill.textContent = st.status;
  pill.className = 'pill ' + ({
    RUNNING: 'run', READY: 'ok', FAILED: 'bad', STARTING: 'warn', STOPPING: 'warn',
  }[st.status] || '');

  const conn = $('conn');
  conn.textContent = st.connected ? '시뮬레이터 연결됨' : 'dry-run';
  conn.className = 'pill ' + (st.connected ? 'ok' : 'warn');

  $('elapsed').textContent = st.status === 'RUNNING'
    ? st.elapsed.toFixed(0) + '초' : '';

  const note = $('runNote');
  if (st.message) { note.hidden = false; note.textContent = st.message; }
  else note.hidden = true;

  $('start').disabled = !st.connected || st.status === 'RUNNING' || st.status === 'STARTING';
  $('stop').disabled = st.status !== 'RUNNING' && st.status !== 'FAILED';

  renderBatchState(st.batch);
  renderLink(st.link);
  renderTracking(st.tracking, st.status);
  S.signals = st.signals || {};
  renderSignals();
  // 큐는 **진행이 바뀔 때만** 다시 그린다. 0.5초마다 목록을 통째로 새로
  // 만들면 지우기 버튼을 누르려던 손 밑에서 줄이 갈린다.
  const cueMark = JSON.stringify(st.cue_state || []);
  if (cueMark !== S.cueMark) { S.cueMark = cueMark; renderCues(); }
  applyExternalLock();
  syncRoute(st.route_rev);

  const log = $('log');
  log.innerHTML = (st.events || []).map((e) =>
    '<div><span class="t">' + e.at + '</span><span class="' + e.kind + '">'
    + escapeHtml(e.text) + '</span></div>').join('');

  // 알림이 붙고 떨어지는 자리가 여럿이다. 다시 그린 끝에서 한 번에 훑는다.
  refreshNoteMarks();
}

function escapeHtml(s) {
  return String(s).replace(/[&<>]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;' }[c]));
}

/* -- 대량 수집 ---------------------------------------------
 *
 * 요소 표는 **서버가 보낸 정의로 그린다** (`/api/bootstrap` 의 collection_kinds).
 * 유형이 늘어도 이 파일을 고치지 않는다 - 그것이 유형 레지스트리의 목적이다. */
function renderBatchKind() {
  const key = $('batchKind').value;
  const kind = (S.kinds || {})[key];
  if (!kind) return;
  /* 유형을 바꿔도 사람이 맞춰 둔 요소 값은 남긴다. 표를 지우기 전에 화면에
     있는 것을 기억에 덮어쓴다 — 새 유형에 없는 요소도 기억에는 남으므로,
     유형을 되돌리면 맞춰 두었던 값이 그대로 돌아온다. */
  Object.assign(S.batchSettings, readBatchFactors());
  $('batchKindDoc').textContent = kind.doc || '';
  const box = $('batchFactors');
  box.innerHTML = '';
  kind.factors.forEach((name) => {
    const spec = kind.factor_specs[name];
    if (spec) box.appendChild(factorRow(name, spec, settingFor(name, spec)));
  });
}

/* 기억해 둔 설정을 스펙에 비춰 걸러 낸다. 요소 표는 한 곳에서 오므로
   (runtime/factors.py) 같은 이름이면 스펙도 같지만, 맞지 않는 값을 그대로
   돌려주면 시작할 때 서버가 거절한다. 그럴 때는 유형의 기본값으로 받친다. */
function settingFor(name, spec) {
  const base = spec.default_setting || { mode: 'vary' };
  const kept = S.batchSettings[name];
  if (!kept) return base;
  const mode = kept.mode === 'fixed' ? 'fixed' : 'vary';
  const fallback = base.mode === mode ? base : {};
  const out = { mode };
  if (spec.kind === 'catalog') {
    if (mode === 'fixed' && kept.value !== null && kept.value !== undefined) {
      out.value = kept.value;
    }
    return out;
  }
  if (spec.kind === 'choice') {
    const ok = (v) => spec.choices.indexOf(v) >= 0;
    if (mode === 'fixed') {
      out.value = ok(kept.value) ? kept.value : fallback.value;
    } else {
      const picked = (kept.choices || []).filter(ok);
      /* 아무것도 안 고른 것은 '전체' 라는 뜻이다 - 그대로 비워 둔다. */
      if (picked.length) out.choices = picked;
    }
    return out;
  }
  const inRange = (v) => typeof v === 'number' && isFinite(v)
    && v >= spec.lo && v <= spec.hi;
  if (mode === 'fixed') {
    out.value = inRange(kept.value) ? kept.value : fallback.value;
  } else {
    const rng = kept.range || [];
    if (inRange(rng[0]) && inRange(rng[1]) && rng[0] <= rng[1]) {
      out.range = [rng[0], rng[1]];
    } else if (fallback.range) {
      out.range = fallback.range.slice();
    }
  }
  return out;
}

function factorRow(name, spec, setting) {
  const row = document.createElement('div');
  row.className = 'factor';
  row.dataset.factor = name;

  const label = document.createElement('span');
  label.className = 'name';
  label.textContent = spec.label + (spec.unit ? ' [' + spec.unit + ']' : '');
  label.title = spec.doc || '';

  const mode = document.createElement('select');
  mode.className = 'mode-sel';
  mode.innerHTML = '<option value="vary">변동</option>'
                 + '<option value="fixed">고정</option>';
  setting = setting || spec.default_setting || {};
  mode.value = setting.mode || 'vary';

  const vals = document.createElement('div');
  vals.className = 'vals';

  const paint = () => {
    vals.innerHTML = '';
    row.classList.toggle('fixed', mode.value === 'fixed');
    if (spec.kind === 'catalog') {
      if (mode.value === 'fixed') {
        const v = (setting.value !== undefined && setting.value !== null)
          ? setting.value : 0;
        vals.appendChild(numInput('value', v, 0, null, 1, '후보 번호'));
      } else {
        const note = document.createElement('span');
        note.className = 'note-inline';
        note.textContent = '조건을 만족하는 구간 전체에서 뽑는다';
        vals.appendChild(note);
      }
      return;
    }
    if (spec.kind === 'choice') {
      if (mode.value === 'fixed') {
        vals.appendChild(choiceSelect(spec, setting.value, false));
      } else {
        const sel = choiceSelect(spec, setting.choices || null, true);
        sel.title = '여러 개를 고르면 그중에서 뽑는다. 아무것도 안 고르면 전체';
        vals.appendChild(sel);
      }
      return;
    }
    const step = spec.step || (spec.kind === 'int_range' ? 1 : 0.5);
    if (mode.value === 'fixed') {
      /* 비울 수 있는 요소는 **빈 칸이 뜻이다** (`factors.py` 의 nullable) -
         이상주행의 크기·지속·간격을 비우면 주입 유형의 기본값을 쓴다. 여기서
         멋대로 숫자를 채우면 유형마다 다른 기본값이 한 값으로 눌린다. */
      const empty = spec.nullable ? null : (spec.default || [spec.lo])[0];
      const v = (setting.value !== undefined && setting.value !== null)
        ? setting.value : empty;
      vals.appendChild(numInput('value', v, spec.lo, spec.hi, step,
                                spec.nullable ? spec.null_hint : undefined));
    } else {
      const rng = setting.range || spec.default || [spec.lo, spec.hi];
      vals.appendChild(numInput('lo', rng[0], spec.lo, spec.hi, step));
      const tilde = document.createElement('span');
      tilde.className = 'tilde';
      tilde.textContent = '~';
      vals.appendChild(tilde);
      vals.appendChild(numInput('hi', rng[1], spec.lo, spec.hi, step));
    }
  };
  mode.onchange = paint;
  paint();

  row.appendChild(label);
  row.appendChild(mode);
  row.appendChild(vals);
  return row;
}

function numInput(role, value, lo, hi, step, placeholder) {
  const el = document.createElement('input');
  el.type = 'number';
  el.dataset.role = role;
  if (lo !== undefined && lo !== null) el.min = lo;
  if (hi !== undefined && hi !== null) el.max = hi;
  el.step = step || 1;
  if (value !== undefined && value !== null) el.value = value;
  if (placeholder) el.placeholder = placeholder;
  return el;
}

function choiceSelect(spec, value, multiple) {
  const sel = document.createElement('select');
  sel.dataset.role = multiple ? 'choices' : 'value';
  if (multiple) {
    sel.multiple = true;
    sel.size = Math.min(4, spec.choices.length);
  }
  sel.innerHTML = spec.choices.map((c) => {
    const text = (spec.labels || {})[c] || c;
    return '<option value="' + c + '">' + escapeHtml(text) + '</option>';
  }).join('');
  if (multiple && Array.isArray(value)) {
    Array.from(sel.options).forEach((o) => { o.selected = value.indexOf(o.value) >= 0; });
  } else if (!multiple && value) {
    sel.value = value;
  }
  return sel;
}

/* 화면에서 요소 표를 읽는다. 서버가 다시 검증하므로 모양만 맞춘다. */
function readBatchFactors() {
  const factors = {};
  document.querySelectorAll('#batchFactors .factor').forEach((row) => {
    const name = row.dataset.factor;
    const mode = row.querySelector('.mode-sel').value;
    const get = (role) => row.querySelector('[data-role="' + role + '"]');
    if (mode === 'fixed') {
      const el = get('value');
      if (!el) { factors[name] = { mode: 'fixed' }; return; }
      factors[name] = {
        mode: 'fixed',
        value: el.tagName === 'SELECT' ? el.value : numOrNull(el.value),
      };
      return;
    }
    const lo = get('lo');
    const hi = get('hi');
    const ch = get('choices');
    if (lo && hi) {
      factors[name] = { mode: 'vary', range: [Number(lo.value), Number(hi.value)] };
    } else if (ch) {
      const picked = Array.from(ch.selectedOptions).map((o) => o.value);
      factors[name] = picked.length ? { mode: 'vary', choices: picked } : { mode: 'vary' };
    } else {
      factors[name] = { mode: 'vary' };
    }
  });
  return factors;
}

function batchSpec() {
  return {
    kind: $('batchKind').value,
    count: Number($('batchCount').value),
    seed: Number($('batchSeed').value),
    capture: $('batchCapture').value === '1',
    require_full_distance: $('batchRequireFull').value === '1',
    factors: readBatchFactors(),
  };
}

/* 시작 전 확인 — 규모만큼 미리 돌려 본 결과를 보여 주고 한 번 더 묻는다.

   예전에는 '미리보기' 버튼이 따로 있었고 누르지 않아도 시작할 수 있었다. 그래서
   1000 m 를 고정해 놓고 20회를 돌린 뒤에야 실제로는 132~276 m 만 달렸다는 것을
   알게 됐다 (S15P21A205-201). 이제 시작 버튼이 먼저 이 확인을 띄운다. */
function renderConfirm(plan) {
  const est = plan.estimate || {};
  const d = plan.drive;
  const out = [];
  out.push('<h3>' + escapeHtml(plan.spec.count + '세트 · ' + plan.map) + '</h3>');
  out.push('<div class="line">위치 후보 <b>' + plan.candidates + '개</b>'
    + ' · 예상 <b>' + Math.round((est.total_s || 0) / 60) + '분</b>'
    + ' · ' + (est.disk_mb ? '센서 약 <b>' + (est.disk_mb / 1024).toFixed(1) + ' GB</b>'
                           : '센서 캡처 끔 (GT 만)') + '</div>');

  if (d) {
    /* 핵심 한 줄 — 요청한 주행 거리를 몇 번이나 채우는가. */
    const all = d.full === d.checked;
    const want = d.requested_varies ? '요청한 거리' : Math.round(d.requested_m) + ' m';
    out.push('<div class="line' + (all ? '' : ' warn') + '">'
      + '<b>' + d.checked + '회 중 ' + d.full + '회</b>가 ' + escapeHtml(want)
      + ' 를 채운다' + (d.short ? ' · 미달 <b>' + d.short + '회</b>' : '')
      + (d.estimated ? ' (앞 ' + d.checked + '회 표본으로 추정)' : '') + '</div>');
    /* 맵 전체 달성률을 나란히 둔다 — 이것이 없으면 "5회 중 3회" 가 뽑기 탓인지
       맵 한계인지 가릴 수 없다. 실제로 KIAPI 는 400 m 를 31곳 중 25곳에서
       채울 수 있고, 5회가 3회였던 것은 그 5번의 뽑기가 그랬을 뿐이었다. */
    /* 후보를 이미 걸러 냈으면 미달이 없다. "몇 곳 중 몇 곳을 쓰는가" 가
       그때 사람이 봐야 할 수다 — 장소가 얼마나 줄었는지가 대가이기 때문이다. */
    const cat = plan.catalog || {};
    if (cat.filtered) {
      out.push('<div class="line">요청한 거리를 채우는 위치만 쓴다 — <b>'
        + cat.kept + '/' + cat.total + '곳</b>'
        /* 거리가 변동이면 **가장 먼 거리**로 걸렀다. 그 기준을 밝히지 않으면
           "380 m 짜리 run 도 되는 자리를 왜 버렸나" 를 알 수 없다. */
        + (cat.varied && cat.at_m
            ? ' (가장 먼 ' + Math.round(cat.at_m) + ' m 기준)' : '')
        + ' · 위치는 run 마다 다시 뽑는다</div>');
    } else if (cat.why === 'varies') {
      out.push('<div class="line">주행 거리 말고 다른 요소도 run 마다 달라 위치를'
        + ' 거르지 못한다 — 어느 후보가 되는지가 하나로 정해지지 않는다</div>');
    }
    if (d.places) {
      const pl = d.places;
      out.push('<div class="line">이 조건에서 '
        /* 거리가 변동이면 이 수는 범위의 최댓값으로 본 것이다. */
        + escapeHtml(pl.at_m && d.requested_varies
            ? '가장 먼 ' + Math.round(pl.at_m) + ' m' : want)
        + ' 를 채울 수 있는 위치 후보 '
        + (pl.sampled
            /* 표본일 때 "23/40곳" 만 적으면 전체가 40곳인 줄 읽힌다. */
            ? '<b>약 ' + Math.round(pl.ratio * 100) + '%</b> ('
              + pl.total + '곳 중 ' + pl.checked + '곳을 추려 보니 ' + pl.full + '곳)'
            : '<b>' + pl.full + '/' + pl.total + '곳</b>')
        + ' · 위치는 run 마다 다시 뽑는다</div>');
    }
    if (d.short) {
      out.push('<div class="line">미달 run 의 실제 거리 '
        + Math.round(d.short_min_m) + ' ~ ' + Math.round(d.short_max_m)
        + ' m · 평균 ' + Math.round(d.short_avg_m) + ' m</div>');
      out.push('<div class="line">'
        + (d.reasons || []).map((r) => escapeHtml(r.label) + ' ' + r.count + '회')
            .join(' · ') + '</div>');
      out.push('<div class="line">짧은 run 도 그대로 수집하고 요청·실제 거리를'
        + ' 기록에 남긴다</div>');
    }
  }
  /* 주변 트래픽 — **건 대수와 실제로 서는 대수를 나란히 둔다.** 맵에 옆 차선이
     없거나 길이 run 보다 먼저 끝나면 그만큼 덜 선다 (`runtime/traffic.py`).
     그것을 시작 전에 알아야 "8대를 걸었는데 왜 4대인가" 를 30분 뒤에 묻지 않는다. */
  const withNpcs = (plan.preview || [])
    .map((r) => (r.intent || {}).npcs).filter(Boolean);
  if (withNpcs.length) {
    const want = withNpcs[0].requested;
    const placed = withNpcs.reduce((a, n) => a + n.placed, 0) / withNpcs.length;
    const full = withNpcs.filter((n) => n.placed === n.requested).length;
    const why = {};
    withNpcs.forEach((n) => (n.skipped || []).forEach((s) => {
      why[s.why] = (why[s.why] || 0) + 1;
    }));
    const labels = S.trafficSkips || {};
    out.push('<div class="line' + (full === withNpcs.length ? '' : ' warn')
      + '">주변 NPC <b>' + want + '대</b> — 평균 <b>' + placed.toFixed(1)
      + '대</b>가 선다 (' + withNpcs.length + '회 중 ' + full + '회가 다 선다)</div>');
    const bits = Object.keys(why).sort((a, b) => why[b] - why[a])
      .map((k) => escapeHtml(labels[k] || k) + ' ' + why[k] + '회');
    if (bits.length) {
      out.push('<div class="line dim">못 놓은 까닭 · ' + bits.join(' · ')
        + ' — 놓은 차는 run 이 끝날 때까지 달린다</div>');
    }
  }

  if (!plan.candidates) {
    out.push('<div class="line bad">이 맵에는 후보가 없다 — 유형이나 맵을 바꿀 것</div>');
  }
  if (plan.error) out.push('<div class="line bad">오류 — ' + escapeHtml(plan.error) + '</div>');

  /* run 을 누르면 그 경로를 지도에 겹쳐 준다. 요소 표와 의도 문구만으로는
     "이 400 m 가 맵 어디를 어떻게 도는가" 를 알 수 없고, 그것은 시작 버튼을
     누르기 **전에** 봐야 하는 것이다. */
  const rows = plan.preview || [];
  if (rows.length) {
    out.push('<div class="line dim">run 을 누르면 그 경로를 지도에 보여 준다'
      + ' · 다시 누르면 내린다'
      /* 100행만 보고 "이것이 전부" 로 읽으면 안 된다. */
      + (plan.preview_capped
          ? ' · <b>' + plan.spec.count + '회 중 앞 ' + rows.length
            + '회만 나열한다</b>'
          : '') + '</div>');
  }
  out.push('<div class="rows">' + rows.map((row) =>
    '<div class="run-row pick" data-run="' + row.index + '">'
    + '<span class="idx">' + row.index + '</span>'
    + '<span class="mono dim">' + escapeHtml(intentText(row.intent)) + '</span></div>'
  ).join('') + '</div>');

  $('batchConfirmBody').innerHTML = out.join('');
  // 미리보기를 새로 뽑았다. 앞서 받아 둔 경로는 다른 설정의 것이다.
  S.planSpec = plan.spec || null;
  S.previewCache = {};
  clearPreview();
  $('batchConfirmBody').querySelectorAll('.run-row.pick').forEach((el) => {
    el.onclick = () => togglePreview(Number(el.dataset.run));
  });
  $('batchConfirm').hidden = false;
  refreshNoteMarks();
  $('batchGo').disabled = !plan.candidates || !!plan.error;
}

/* run 하나를 지도에 올리거나 내린다.
 *
 * 기하는 **누를 때 받는다** (`/api/batch/route`). 규모만큼 미리 실어 보내면
 * 100회에 1.5 MB 가 오는데, 사람이 열어 보는 것은 그중 몇 개뿐이다. 한 번 받은
 * 것은 기억해 둬 같은 run 을 다시 누를 때는 서버에 가지 않는다. */
async function togglePreview(index) {
  if (S.previewIndex === index) return clearPreview();
  if (!S.planSpec) return;

  S.previewIndex = index;
  markPreviewRow();
  let got = S.previewCache[index];
  if (!got) {
    setHint(index + '번 run 경로를 만드는 중');
    try {
      got = await api('/api/batch/route', { spec: S.planSpec, run: index });
      S.previewCache[index] = got;
    } catch (e) {
      // 고른 표시를 되돌린다 — 지도에 아무것도 없는데 줄만 켜져 있으면 안 된다
      if (S.previewIndex === index) clearPreview();
      return fail(e);
    }
  }
  // 받아 오는 사이에 다른 run 을 눌렀거나 창을 닫았으면 버린다
  if (S.previewIndex !== index) return;

  S.preview = got.route;
  fitPoints([got.route.points, got.route.suspect_points]);
  setHint(index + '번 run 미리보기 — ' + Math.round(got.route.length) + ' m'
    + ' · 아직 시작하지 않았다');
}

function clearPreview() {
  S.preview = null;
  S.previewIndex = null;
  markPreviewRow();
  draw();
}

function markPreviewRow() {
  $('batchConfirmBody').querySelectorAll('.run-row.pick').forEach((el) => {
    el.classList.toggle('sel', Number(el.dataset.run) === S.previewIndex);
  });
}

function hideConfirm() {
  // 배치가 도는 동안 폴링이 0.5초마다 부른다. 이미 닫혀 있으면 아무것도 하지
  // 않는다 — 안 그러면 안내 문구가 계속 덮어써진다.
  if ($('batchConfirm').hidden) return;
  $('batchConfirm').hidden = true;
  refreshNoteMarks();
  // 확인 창이 닫히면 미리보기도 내린다. 남겨 두면 실제로 도는 경로 위에 아무도
  // 시작하지 않은 보라색 선이 계속 겹쳐 있다.
  S.planSpec = null;
  S.previewCache = {};
  clearPreview();
  updateHint();
}

/* 주행 거리를 못 채운 이유 — `runtime/batch.py:SHORT_LABELS` 와 같은 말을 쓴다. */
const SHORT_LABELS = {
  no_road: '이어 붙일 길이 없다',
  kind_breaks: '유형 조건이 끊긴다',
  no_route: '경로가 나오지 않는다',
};

function intentText(intent) {
  if (!intent) return '';
  const bits = [];
  if (intent.lane_side) bits.push(intent.lane_side);
  /* 차선 변경은 방향만 적으면 같은 줄이 100번 나온다. 어디서 얼마에 걸쳐
     바꾸는지까지 적는다 (`runtime/batch.py:_intent_text` 와 같은 말). */
  if (intent.lane_change_side) {
    bits.push(intent.lane_change_side + ' ' + Math.round(intent.change_start_s || 0)
      + ' m 에서 ' + Math.round(intent.change_length_m || 0) + ' m 동안');
    if (intent.into_patrol_lane) bits.push('PATROL 차선으로');
  }
  if (intent.turn_side) bits.push(intent.turn_side + ' ' + intent.turn_deg + '도');
  if (intent.turn_side && intent.approach_m) bits.push('진입 ' + Math.round(intent.approach_m) + ' m');
  if (intent.base_link) bits.push((intent.turn_side ? '교차로 ' : '') + intent.base_link);
  if (intent.length_m) bits.push(Math.round(intent.length_m) + ' m');
  /* 요청한 거리를 못 채운 run 은 그 사실이 보여야 한다. 실제 길이만 적으면
     '1000 m 를 걸었는데 왜 이 run 은 132 m 인가' 를 화면에서 알 수 없다. */
  if (intent.drive_short_reason) {
    bits.push('요청 ' + Math.round(intent.drive_requested_m || 0) + ' m — '
      + (SHORT_LABELS[intent.drive_short_reason] || intent.drive_short_reason));
  }
  if (intent.lane_gap_m) bits.push('차선간격 ' + intent.lane_gap_m[0] + ' m');
  return bits.join(' · ');
}

/* 대량 수집이 도는 동안 경로·구간·NPC 편집을 막는다.
 *
 * 배치는 run 마다 서버의 경로를 갈아끼우므로, 여기서 찍거나 지운 것은 다음 run 이
 * 시작되는 순간 사라진다. 게다가 지금 도는 run 의 구간을 지우면 주행 중인 차의
 * 주입이 끊긴다. 경로가 화면에 보이기 시작하면 ✕ 를 누르고 싶어지므로 막는다. */
function applyEditLock() {
  const lock = S.batchRunning;
  ['clearRoute', 'clearZones', 'clearNpcs', 'clearEscorts', 'planTake', 'clearCues']
    .forEach((id) => { $(id).disabled = lock; });
  // 계획 추가는 묶음이 비어 있어도 잠긴다. 둘 중 하나라도 걸리면 못 누른다.
  $('planAdd').disabled = lock || !S.planDraft.length;
  // 큐 추가도 마찬가지다 — 가리킬 NPC 가 없으면 만들 수 없다. SUSPECT 에 거는 동작은 NPC 가 없어도 된다.
  $('cueAdd').disabled = lock
    || (!cueActionNoTarget($('cueAction').value) && !(S.npcs || []).length);
  document.querySelectorAll('#zones button.x, #npcs button.x, #escorts button.x,'
                            + ' #signalPlans button.x, #cues button.x')
    .forEach((el) => { el.disabled = lock; });
}

function renderBatchState(bs) {
  const running = !!bs && (bs.status === 'RUNNING' || bs.status === 'STOPPING');
  // 잠기고 풀리는 순간에만 안내를 고쳐 쓴다. 매번 쓰면 사용자가 방금 본 오류
  // 메시지가 0.5초 만에 지워진다.
  if (running !== S.batchRunning) { S.batchRunning = running; updateHint(); }
  applyEditLock();
  $('batchStop').disabled = !running;
  $('batchStart').disabled = running || !S.live.connected;
  ['batchKind', 'batchCount', 'batchSeed', 'batchCapture', 'batchRequireFull']
    .forEach((id) => { $(id).disabled = running; });
  if (running) hideConfirm();
  document.querySelectorAll('#batchFactors select, #batchFactors input')
    .forEach((el) => { el.disabled = running; });
  if (!bs || bs.status === 'IDLE') return;

  const eta = bs.eta_s ? ' · 남은 ' + Math.round(bs.eta_s / 60) + '분' : '';
  const note = $('batchNote');
  note.hidden = false;
  note.textContent = bs.status + ' ' + bs.index + '/' + bs.count
    + ' · 성공 ' + bs.ok + ' · 실패 ' + bs.failed + eta
    + (bs.message ? ' · ' + bs.message : '');

  const box = $('batchProgress');
  box.innerHTML = '';
  (bs.runs || []).slice().reverse().forEach((r) => {
    const div = document.createElement('div');
    div.className = 'run-row ' + (r.result === 'ok' ? 'ok'
      : (r.result === 'running' ? '' : 'fail'));
    div.innerHTML = '<span class="idx">' + r.index + '/' + bs.count + '</span>'
      + '<span class="mono">' + escapeHtml(intentText(r.intent)) + '</span>'
      + '<span class="grow"></span>'
      + '<span class="dim">' + escapeHtml(r.reason || (r.seconds + '초')) + '</span>';
    box.appendChild(div);
  });
}

/* ── 입력 연결 ────────────────────────────────────────── */
function bindConfig() {
  const push = async (patch) => {
    try { S.config = await api('/api/config', patch); } catch (e) { fail(e); }
  };

  $('hour').oninput = (e) => { $('hourVal').textContent = e.target.value; };
  $('hour').onchange = (e) => push({ environment: { hour: +e.target.value } });
  $('weather').onchange = (e) => push({ environment: { weather: e.target.value } });
  $('gap').oninput = (e) => { $('gapVal').textContent = e.target.value; };
  $('gap').onchange = (e) => push({ patrol: { gap_m: +e.target.value } });
  $('patSpeed').oninput = (e) => { $('patVal').textContent = e.target.value; };
  $('patSpeed').onchange = (e) => push({ patrol: { max_speed_kmh: +e.target.value } });
  $('susSpeed').oninput = (e) => { $('susVal').textContent = e.target.value; };
  $('susSpeed').onchange = (e) => push({ suspect: { max_velocity_kmh: +e.target.value } });
  $('susAvoid').onchange = (e) => push({ suspect: { avoid: e.target.value === '1' } });
  $('patAvoid').onchange = (e) => push({ patrol: { avoid: e.target.value === '1' } });
  $('avoidStart').oninput = (e) => { $('avoidVal').textContent = e.target.value; };
  $('avoidStart').onchange = (e) => push({ avoid_start_m: +e.target.value });
  $('seed').onchange = (e) => push({ seed: +e.target.value });
  $('patrolRoute').onchange = async (e) => {
    await push({ patrol_route: e.target.value });
    renderPatrolRouteSelect();
  };
  $('mode').onchange = async (e) => {
    await push({ mode: e.target.value });
    renderMode(e.target.value);
  };
  $('mapName').onchange = async (e) => {
    await push({ map: e.target.value });
    S.map = await api('/api/map?name=' + encodeURIComponent(e.target.value));
    S.route = null; S.reachable = null; S.pending = [];
    // 순찰 코스는 맵마다 코스 표가 따로다. 다른 맵의 초안을 보낼 수는 없다.
    S.patrol = null; hidePatrolAsk(); renderPatrol(); loadPatrolList();
    viaButtons(); renderRoute(); fit();
  };

  $('zoneType').onchange = () => {
    const spec = S.types[$('zoneType').value];
    $('zoneDoc').textContent = spec.doc;
    $('zoneMag').value = spec.magnitude;
    $('zoneDur').value = spec.duration;
  };

  document.querySelectorAll('.mode').forEach((b) => {
    b.onclick = () => {
      document.querySelectorAll('.mode').forEach((o) => o.classList.remove('on'));
      b.classList.add('on');
      S.mode = b.dataset.mode;
      S.pending = []; S.reachable = null;
      viaButtons();
      // 신호 색 읽기는 이 모드를 켠 동안만 돈다 (`watchSignals`).
      watchSignals(S.mode === 'signal');
      updateHint(); draw();
    };
  });

  $('linkToggle').onclick = () => setLink({ enabled: !(S.link && S.link.enabled) });
  $('linkPreset').onchange = (e) => setLink({ preset: e.target.value });

  $('patrolSend').onclick = () => patrolAction('send');
  $('patrolSave').onclick = () => patrolAction('save');
  $('patrolYes').onclick = () => {
    const ask = S.patrolAsk;
    hidePatrolAsk();
    if (ask) patrolCall(ask.action, Object.assign({}, ask.body, { overwrite: true }));
  };
  $('patrolNo').onclick = hidePatrolAsk;
  $('patrolClear').onclick = () => {
    S.patrol = null;
    if (S.mode === 'patrol') { S.pending = []; S.reachable = null; viaButtons(); }
    hidePatrolAsk(); renderPatrol(); updateHint(); draw();
  };
  $('patrolCode').oninput = renderPatrol;
  $('patrolPickStart').onclick = () => {
    S.patrolPickStart = !S.patrolPickStart;
    renderPatrol();
    if (S.patrolPickStart) setHint('코스 선 위를 눌러 PATROL 출발 위치를 고른다  (직선 구간이 낫다)');
    else updateHint();
  };
  $('patrolPlace').onclick = async () => {
    if (!S.patrol || !S.patrol.start) return;
    try {
      const out = await api('/api/patrol-route/place',
        { chain: S.patrol.chain, start_m: S.patrol.start.start_m });
      setHint('PATROL 을 출발 위치로 옮겼다 — ' + out.start_m.toFixed(0) + ' m 지점');
    } catch (e) { fail(e); }
  };

  $('planTake').onclick = takeSignalIntoDraft;
  $('planAdd').onclick = addSignalPlan;
  renderPlanDraft();

  $('fit').onclick = fit;
  $('endVia').onclick = endVia;
  $('undoVia').onclick = undoVia;
  $('clearRoute').onclick = async () => {
    try { await api('/api/route/clear', {}); S.pending = [];
          S.reachable = null; viaButtons(); await fetchRoute(); }
    catch (e) { fail(e); }
  };
  $('clearZones').onclick = async () => {
    try { await api('/api/zones/clear', {});
          await fetchRoute(); } catch (e) { fail(e); }
  };
  $('clearNpcs').onclick = async () => {
    try { renderNpcs((await api('/api/npcs/clear', {})).npcs); } catch (e) { fail(e); }
  };
  $('clearEscorts').onclick = async () => {
    try { renderEscorts((await api('/api/escorts/clear', {})).escorts); }
    catch (e) { fail(e); }
  };
  // 종류를 바꾸면 찍어야 할 점 수가 달라진다. 찍던 것을 버리고 안내를 다시 쓴다.
  $('npcKind').onchange = () => {
    S.pending = [];
    S.reachable = null;
    $('npcDoc').textContent = (S.npcKinds[$('npcKind').value] || {}).doc || '';
    // 대기 차량은 **출발만 미룬 주행 차량**이라 도착 동작도 속도도 그대로 쓴다.
    const stopped = $('npcKind').value === 'STOPPED';
    $('npcAction').disabled = stopped;
    // 정지 NPC 는 내장 AI 를 안 켜므로 속도를 걸 곳이 없다. 서버도 그 칸을
    // 버린다 (`config.normalize_npc`) — 화면에만 숫자가 남아 있으면 건 줄 안다.
    $('npcSpeed').disabled = stopped;
    // 정지 차량은 한 점이라 `경로 완성` 이 필요 없다 (`viaButtons`).
    viaButtons();
    updateHint(); draw();
  };
  $('npcModel').onchange = () => {
    $('npcModelDoc').textContent = (S.npcModels[$('npcModel').value] || {}).doc || '';
  };

  // ── 차량 큐 ──
  $('cueTrigger').onchange = renderCueTrigger;
  $('cueAction').onchange = renderCueAction;
  $('cueAdd').onclick = async () => {
    const trigger = $('cueTrigger').value;
    const action = $('cueAction').value;
    const body = {
      target: cueActionNoTarget(action) ? null : numOrNull($('cueTarget').value),
      trigger,
      action: $('cueAction').value,
      delay_sec: Number($('cueDelay').value || 0),
      // 쓰이지 않는 칸은 **보내지 않는다.** 서버도 트리거에 맞는 것만 읽지만
      // (`config.normalize_cue`), 화면에서 조건을 바꿔 가며 고르는 동안 남은
      // 값이 같이 나가면 무엇으로 발동하는지가 흐려진다.
      s: trigger === 'AT_S' ? numOrNull($('cueS').value) : null,
      plan: trigger === 'AFTER_SIGNAL' ? numOrNull($('cuePlan').value) : null,
      name: trigger === 'EXTERNAL' ? ($('cueName').value || null) : null,
      zone: trigger === 'AFTER_ZONE' ? numOrNull($('cueZone').value) : null,
      speed_kmh: $('cueSpeedField').hidden ? null : numOrNull($('cueSpeed').value),
    };
    try { renderCues((await api('/api/cues/add', body)).cues); } catch (e) { fail(e); }
  };
  $('clearCues').onclick = async () => {
    try { renderCues((await api('/api/cues/clear', {})).cues); } catch (e) { fail(e); }
  };

  // ── 추적 ──
  $('trackNow').onclick = async () => {
    try { await api('/api/track/now', {}); } catch (e) { fail(e); }
  };
  $('aiSuspect').onclick = async () => {
    try { await api('/api/ai/stage', { stage: 'SUSPECT' }); } catch (e) { fail(e); }
  };
  $('aiConfirm').onclick = async () => {
    try { await api('/api/ai/stage', { stage: 'CONFIRMED' }); } catch (e) { fail(e); }
  };

  $('npcAction').onchange = () => {
    $('npcActionDoc').textContent =
      (S.arrivalActions[$('npcAction').value] || {}).doc || '';
    updateHint();
  };
  $('savePreset').onclick = async () => {
    const name = $('presetName').value.trim();
    if (!name) return setHint('저장할 이름을 입력할 것', true);
    try { renderPresets((await api('/api/presets/save', { name })).presets);
          $('presetName').value = ''; } catch (e) { fail(e); }
  };
  $('batchKind').onchange = renderBatchKind;
  /* 시작 버튼은 곧바로 시작하지 않는다 — 규모만큼 미리 돌려 보고 확인을 받는다.
     그 확인에 몇 초 걸리므로(경로를 실제로 뽑아 본다) 버튼으로 진행을 알린다. */
  $('batchStart').onclick = async () => {
    const btn = $('batchStart');
    const label = btn.textContent;
    btn.disabled = true;
    btn.textContent = '확인하는 중…';
    hideConfirm();
    try { renderConfirm(await api('/api/batch/plan', batchSpec())); }
    catch (e) { fail(e); }
    finally { btn.disabled = false; btn.textContent = label; }
  };
  $('batchGo').onclick = async () => {
    hideConfirm();
    try { renderBatchState(await api('/api/batch/start', batchSpec())); }
    catch (e) { fail(e); }
  };
  $('batchCancel').onclick = hideConfirm;
  $('batchStop').onclick = async () => {
    try { renderBatchState(await api('/api/batch/stop', {})); } catch (e) { fail(e); }
  };
  $('start').onclick = async () => {
    try { renderState(await api('/api/scenario/start', {})); } catch (e) { fail(e); }
  };
  $('stop').onclick = async () => {
    try { renderState(await api('/api/scenario/stop', {})); } catch (e) { fail(e); }
  };
}

/* ── 기동 ─────────────────────────────────────────────── */
async function boot() {
  const boot = await api('/api/bootstrap');
  S.types = boot.disturbance_types;
  S.weather = boot.weather_types;
  S.modes = boot.modes;
  S.npcKinds = boot.npc_kinds;
  S.arrivalActions = boot.arrival_actions;
  S.npcModels = boot.npc_models || {};
  S.npcColors = boot.npc_colors || {};
  S.trafficSkips = boot.traffic_skips || {};
  S.signalColors = boot.signal_colors || [];
  S.cueTriggers = boot.cue_triggers || {};
  S.cueActions = boot.cue_actions || {};
  S.externalNames = boot.external_names || {};

  $('cueTrigger').innerHTML = Object.entries(S.cueTriggers)
    .map(([k, v]) => '<option value="' + k + '">' + v.label + '</option>').join('');
  $('cueAction').innerHTML = Object.entries(S.cueActions)
    .map(([k, v]) => '<option value="' + k + '">' + v.label + '</option>').join('');
  $('cueName').innerHTML = Object.entries(S.externalNames)
    .map(([k, v]) => '<option value="' + k + '">' + v.label + '</option>').join('');
  renderExternalButtons();

  $('npcKind').innerHTML = Object.entries(boot.npc_kinds)
    .map(([k, v]) => '<option value="' + k + '">' + v.label + '</option>').join('');
  $('npcAction').innerHTML = Object.entries(boot.arrival_actions)
    .map(([k, v]) => '<option value="' + k + '">' + v.label + '</option>').join('');
  /* 차종은 **미검증인 것을 이름표에 밝힌다** (`config.NPC_MODELS` 의 verified).
     거부되면 기본 차종으로 뜨므로 배치가 멈추지는 않지만, 고른 차와 다른 차가
     선 까닭을 화면에서 알 수 있어야 한다. */
  $('npcModel').innerHTML = Object.entries(S.npcModels)
    .map(([k, v]) => '<option value="' + k + '">' + v.label
      + (v.verified ? '' : ' (미검증)') + '</option>').join('');
  $('npcColor').innerHTML = Object.entries(S.npcColors)
    .map(([k, v]) => '<option value="' + k + '">' + v.label + '</option>').join('');
  /* 동행 차량도 **같은 표**에서 고른다 (`config.NPC_MODELS` · `NPC_COLORS`).
     표를 두 벌 두면 한쪽만 늘어난다. 기본 색만 다르게 잡아 둔다 — 지도에서
     NPC(보라)와 한눈에 갈려야 한다. */
  $('escortModel').innerHTML = $('npcModel').innerHTML;
  $('escortColor').innerHTML = $('npcColor').innerHTML;
  S.maxEscorts = boot.max_escorts || 5;
  $('escortMax').textContent = S.maxEscorts;

  $('mode').innerHTML = Object.entries(boot.modes)
    .map(([k, v]) => '<option value="' + k + '">' + v.label + '</option>').join('');

  $('mapName').innerHTML = boot.maps
    .map((m) => '<option>' + m + '</option>').join('');
  $('weather').innerHTML = Object.entries(boot.weather_types)
    .map(([k, v]) => '<option value="' + k + '">' + v + '</option>').join('');
  $('zoneType').innerHTML = Object.entries(boot.disturbance_types)
    .map(([k, v]) => '<option value="' + k + '">' + v.label + '</option>').join('');
  $('zoneType').value = 'SWERVE';
  // 반복 간격은 유형과 무관한 값이라 유형을 바꿔도 건드리지 않는다. 여기서 한 번만
  // 채운다. 비워 두면 구간을 추가할 때 null 이 나가 서버가 거절한다.
  $('zoneInt').value = boot.zone_defaults.interval;

  S.kinds = boot.collection_kinds || {};
  const bd = boot.batch_defaults || {};
  $('batchKind').innerHTML = Object.entries(S.kinds)
    .map(([k, v]) => '<option value="' + k + '">' + v.label + '</option>').join('');
  $('batchCount').value = bd.count || 20;
  $('batchSeed').value = bd.seed || boot.config.seed;
  $('batchCapture').value = bd.capture === false ? '0' : '1';
  $('batchRequireFull').value = bd.require_full_distance === false ? '0' : '1';
  renderBatchKind();

  initFolds();
  applyConfig(boot.config);
  $('zoneType').onchange && $('zoneType').dispatchEvent(new Event('change'));
  $('npcKind').dispatchEvent(new Event('change'));
  $('npcAction').dispatchEvent(new Event('change'));
  $('npcModel').dispatchEvent(new Event('change'));
  renderCueTrigger();
  renderCueAction();
  renderPresets(boot.presets);
  renderLink(boot.link);
  // 경로를 상태보다 **먼저** 앉힌다. `renderState` 가 세대를 보고 경로를 다시
  // 받으므로, 순서가 바뀌면 부트스트랩으로 방금 받은 경로를 또 받는다.
  useRoute(boot.route);
  if (!S.route) S.routeRev = (boot.state || {}).route_rev;
  renderState(boot.state);

  S.map = await api('/api/map');
  fit();
  updateHint();
  renderPatrol();
  loadPatrolList();

  setInterval(async () => {
    try {
      renderState(await api('/api/state'));
      // 신호 제어 모드에서는 달리지 않아도 다시 그린다 — 색이 바뀐다.
      if (S.live.status === 'RUNNING' || S.mode === 'signal') draw();
    } catch (e) { /* 서버가 잠깐 안 받는 것은 넘긴다 */ }
  }, 500);
}

window.addEventListener('resize', resize);
bindConfig();
resize();
boot().catch(fail);

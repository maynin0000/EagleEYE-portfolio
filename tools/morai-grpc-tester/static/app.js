/* MORAI SIM gRPC 메시지 테스터 - UI 로직 (의존성 없음) */
'use strict';

const $ = (id) => document.getElementById(id);
const el = (tag, cls, text) => {
  const n = document.createElement(tag);
  if (cls) n.className = cls;
  if (text !== undefined) n.textContent = text;
  return n;
};
const clone = (v) => (v === undefined ? v : JSON.parse(JSON.stringify(v)));

const S = {
  services: [],
  presets: {},
  current: null,   // { method, input, output }
  model: {},       // 폼이 편집하는 요청 payload
  mode: 'form',    // 'form' | 'json'
  filter: '',
  view: 'browse',
};

const LS = {
  get(k, d) { try { const v = localStorage.getItem(k); return v === null ? d : JSON.parse(v); } catch { return d; } },
  set(k, v) { try { localStorage.setItem(k, JSON.stringify(v)); } catch { /* 무시 */ } },
};

async function api(path, opts) {
  const res = await fetch(path, opts);
  const body = await res.json().catch(() => ({ error: `HTTP ${res.status}` }));
  if (body.error && !('ok' in body)) throw new Error(body.error);
  return body;
}
const post = (path, body) =>
  api(path, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) });

/* ── 초기 로딩 ─────────────────────────────────────── */
async function boot() {
  $('target').value = LS.get('target', '127.0.0.1:7789');
  try {
    const cat = await api('/api/catalog');
    S.services = cat.services;
    S.presets = cat.presets || {};
    if (!LS.get('target', null)) $('target').value = cat.target;
    $('src-info').textContent = `${cat.stats.services} services · ${cat.stats.methods} rpcs`;
    $('src-info').title = cat.stats.source;
  } catch (e) {
    $('src-info').textContent = '디스크립터 로드 실패';
    $('res').textContent = String(e.message);
  }
  renderTree();
  renderSmokeList();
  renderHistory();
  bind();
  openFromHash();   // #서비스/메서드 형태의 링크로 바로 열기
}

function knownKey(key) {
  return S.services.some((s) => s.methods.some((m) => m.key === key));
}

function openFromHash() {
  const key = decodeURIComponent(location.hash.slice(1));
  if (key && knownKey(key) && key !== S.current?.method?.key) selectMethod(key);
}

/* ── 좌측 트리 ─────────────────────────────────────── */
function matches(svc, m) {
  if (!S.filter) return true;
  const q = S.filter.toLowerCase();
  return (svc.full_name + ' ' + m.name + ' ' + m.input_type + ' ' + m.output_type + ' ' + (m.doc || ''))
    .toLowerCase().includes(q);
}

function kindClass(name) {
  if (/^(Get|Wait|Check|Ray)/.test(name)) return 'get';
  if (/^(Set|Send|Spawn|Create|Destroy|Add|Remove|Load|Save|Start|Stop|Pause|Resume|Control|Enable|Tick|Resim)/.test(name)) return 'set';
  return '';
}

function renderTree() {
  const tree = $('tree');
  tree.innerHTML = '';
  let shown = 0;
  for (const svc of S.services) {
    const list = svc.methods.filter((m) => matches(svc, m));
    if (!list.length) continue;
    shown += list.length;
    const d = el('details', 'svc');
    d.open = true;
    const sum = el('summary');
    sum.append(el('span', null, svc.name), el('span', 'cnt', `${list.length}`));
    sum.title = svc.doc ? `${svc.full_name}\n${svc.doc}` : svc.full_name;
    d.append(sum);
    for (const m of list) {
      const row = el('div', 'rpc');
      row.dataset.key = m.key;
      row.title = m.doc || m.key;
      row.append(el('span', null, m.name));
      row.append(el('span', 't ' + kindClass(m.name), shortType(m.output_type)));
      row.onclick = () => selectMethod(m.key);
      d.append(row);
    }
    tree.append(d);
  }
  if (!shown) tree.append(el('div', 'no-hit small dim', '검색 결과가 없습니다.'));
}

const shortType = (t) => t.split('.').pop();

/* ── 메서드 선택 ───────────────────────────────────── */
async function selectMethod(key) {
  document.querySelectorAll('.rpc').forEach((n) => n.classList.toggle('sel', n.dataset.key === key));
  const info = await api('/api/method?key=' + encodeURIComponent(key));
  S.current = info;
  if (decodeURIComponent(location.hash.slice(1)) !== key) {
    history.replaceState(null, '', '#' + encodeURIComponent(key));
  }
  $('empty').classList.add('hidden');
  $('panel').classList.remove('hidden');

  const m = info.method;
  $('m-name').textContent = m.name;
  $('m-path').textContent = m.path;
  $('m-doc').textContent = m.doc || '';
  $('m-doc').classList.toggle('hidden', !m.doc);
  $('m-in').textContent = m.input_type;
  $('m-in').title = info.input.doc || m.input_type;
  $('m-out').textContent = m.output_type;
  $('m-out').title = info.output.doc || m.output_type;
  const kinds = [];
  if (m.client_streaming) kinds.push('client-stream');
  if (m.server_streaming) kinds.push('server-stream');
  $('m-stream').textContent = kinds.join(' + ');
  $('m-stream').classList.toggle('hidden', !kinds.length);

  $('req-type').textContent = m.input_type;
  $('res-type').textContent = m.output_type;

  // 프리셋 목록
  const sel = $('preset');
  sel.innerHTML = '<option value="">프리셋…</option>';
  (S.presets[key] || []).forEach((p, i) => {
    const o = el('option', null, p.name);
    o.value = String(i);
    o.title = JSON.stringify(p.payload);
    sel.append(o);
  });
  if (LS.get('saved:' + key, null)) {
    sel.append(Object.assign(el('option', null, '마지막 요청'), { value: 'last' }));
  }

  setModel(LS.get('saved:' + key, null) ?? clone(info.input.template));
  $('req-err').classList.add('hidden');
  $('res').textContent = '아직 호출하지 않았습니다.';
  $('status').classList.add('hidden');
  $('elapsed').textContent = '';

  $('out-doc').textContent = info.output.doc || '';
  $('out-doc').classList.toggle('hidden', !info.output.doc);
  renderSchemaTree($('out-schema'), info.output.schema);
}

/* ── 요청 모델 ─────────────────────────────────────── */
function setModel(value) {
  S.model = value && typeof value === 'object' ? value : {};
  renderForm();
  if (S.mode === 'json') $('req').value = JSON.stringify(S.model, null, 2);
}

/** 폼 ⇄ JSON 전환. JSON 쪽 편집 내용은 폼으로 넘어올 때 반영된다. */
function setMode(mode) {
  if (mode === S.mode) return;
  if (mode === 'json') {
    $('req').value = JSON.stringify(S.model, null, 2);
  } else {
    try {
      const parsed = JSON.parse($('req').value.trim() || '{}');
      S.model = parsed;
      $('req-err').classList.add('hidden');
    } catch (e) {
      $('req-err').textContent = 'JSON 오류라 폼으로 옮기지 못했습니다: ' + e.message;
      $('req-err').classList.remove('hidden');
      return;
    }
    renderForm();
  }
  S.mode = mode;
  $('form').classList.toggle('hidden', mode !== 'form');
  $('req').classList.toggle('hidden', mode !== 'json');
  $('btn-format').classList.toggle('hidden', mode !== 'json');
  document.querySelectorAll('.seg-btn').forEach((b) => b.classList.toggle('active', b.dataset.mode === mode));
}

/** 현재 편집 중인 payload. JSON 탭이면 텍스트를 파싱해서 돌려준다. */
function currentPayload() {
  if (S.mode === 'json') return JSON.parse($('req').value.trim() || '{}');
  return S.model;
}

/* ── 폼 빌더 ───────────────────────────────────────── */
function renderForm() {
  const box = $('form');
  box.innerHTML = '';
  const fields = S.current?.input?.schema || [];
  if (!fields.length) {
    box.append(el('div', 'dim pad', '입력 필드가 없는 메시지입니다. 그대로 전송하세요.'));
    return;
  }
  buildFields(box, fields, S.model);
}

function buildFields(container, fields, obj) {
  for (const node of fields) {
    if (obj[node.name] === undefined) obj[node.name] = node.repeated ? [] : clone(node.default);
    container.append(node.repeated ? repeatedRow(node, obj) : mapOrSingleRow(node, obj));
  }
}

function mapOrSingleRow(node, obj) {
  return node.kind === 'map' ? mapRow(node, obj) : singleRow(node, obj);
}

/** 필드 이름·타입·설명 라벨 */
function labelFor(node, extra) {
  const wrap = el('div', 'f-label');
  const top = el('div', 'f-name');
  top.append(el('span', 'n', node.name));
  const type = el('span', 'ty', shortType(node.type) + (node.repeated ? '[]' : ''));
  type.title = node.type;
  top.append(type);
  if (extra) top.append(extra);
  wrap.append(top);
  if (node.doc) wrap.append(el('div', 'f-doc', node.doc));
  return wrap;
}

/** 스칼라/enum/메시지 값 하나를 편집하는 컨트롤. holder[key] 를 직접 고쳐 쓴다. */
function control(node, holder, key) {
  if (holder[key] === undefined) holder[key] = clone(node.default);

  if (node.kind === 'enum') {
    const sel = el('select', 'ctl');
    for (const v of node.enum) {
      const o = el('option', null, v.name);
      o.value = v.name;
      if (v.doc) o.title = v.doc;
      sel.append(o);
    }
    sel.value = holder[key];
    sel.onchange = () => { holder[key] = sel.value; };
    return sel;
  }

  if (node.kind === 'message') {
    if (!node.fields || !node.fields.length) {
      // 깊이 제한에 걸린 하위 메시지는 JSON 으로 직접 편집
      const ta = el('textarea', 'ctl mono deep');
      ta.rows = 3;
      ta.value = JSON.stringify(holder[key] ?? {}, null, 2);
      ta.onchange = () => {
        try { holder[key] = JSON.parse(ta.value || '{}'); ta.classList.remove('bad'); }
        catch { ta.classList.add('bad'); }
      };
      return ta;
    }
    if (holder[key] === null || typeof holder[key] !== 'object') holder[key] = clone(node.default);
    const box = el('div', 'nest');
    buildFields(box, node.fields, holder[key]);
    return box;
  }

  if (node.type === 'bool') {
    const cb = el('input', 'ctl chk');
    cb.type = 'checkbox';
    cb.checked = !!holder[key];
    cb.onchange = () => { holder[key] = cb.checked; };
    return cb;
  }

  const inp = el('input', 'ctl');
  inp.value = holder[key] ?? '';
  if (node.int64) {
    // 64비트 정수는 정밀도 때문에 문자열로 주고받는다
    inp.type = 'text';
    inp.inputMode = 'numeric';
    inp.onchange = () => { holder[key] = String(inp.value.trim() || '0'); };
  } else if (node.numeric) {
    inp.type = 'number';
    inp.step = node.integer ? '1' : 'any';
    inp.onchange = () => { holder[key] = inp.value === '' ? 0 : Number(inp.value); };
  } else {
    inp.type = 'text';
    inp.onchange = () => { holder[key] = inp.value; };
  }
  return inp;
}

function singleRow(node, obj) {
  const row = el('div', 'f' + (node.kind === 'message' ? ' f-msg' : ''));
  row.append(labelFor(node));
  const body = el('div', 'f-ctl');
  body.append(control(node, obj, node.name));
  row.append(body);
  return row;
}

function repeatedRow(node, obj) {
  if (!Array.isArray(obj[node.name])) obj[node.name] = [];
  const arr = obj[node.name];
  const row = el('div', 'f f-rep');
  const add = el('button', 'ghost tiny', '+ 항목');
  add.type = 'button';
  row.append(labelFor(node, add));

  const list = el('div', 'rep-list');
  const draw = () => {
    list.innerHTML = '';
    if (!arr.length) list.append(el('div', 'dim tiny', '(비어 있음)'));
    arr.forEach((_, i) => {
      const item = el('div', 'rep-item');
      const head = el('div', 'rep-head');
      head.append(el('span', 'dim tiny', `[${i}]`));
      const del = el('button', 'ghost tiny', '삭제');
      del.type = 'button';
      del.onclick = () => { arr.splice(i, 1); draw(); };
      head.append(del);
      item.append(head);
      const body = el('div', 'f-ctl');
      body.append(control(node, arr, i));
      item.append(body);
      list.append(item);
    });
  };
  add.onclick = () => { arr.push(clone(node.default)); draw(); };
  draw();
  row.append(list);
  return row;
}

function mapRow(node, obj) {
  if (!obj[node.name] || typeof obj[node.name] !== 'object') obj[node.name] = {};
  const map = obj[node.name];
  const row = el('div', 'f f-rep');
  const add = el('button', 'ghost tiny', '+ 항목');
  add.type = 'button';
  row.append(labelFor(node, add));

  const list = el('div', 'rep-list');
  const draw = () => {
    list.innerHTML = '';
    const keys = Object.keys(map);
    if (!keys.length) list.append(el('div', 'dim tiny', '(비어 있음)'));
    for (const k of keys) {
      const item = el('div', 'rep-item');
      const head = el('div', 'rep-head');
      const ki = el('input', 'ctl key');
      ki.value = k;
      ki.onchange = () => {
        const nk = ki.value;
        if (nk === k) return;
        map[nk] = map[k];
        delete map[k];
        draw();
      };
      head.append(ki);
      const del = el('button', 'ghost tiny', '삭제');
      del.type = 'button';
      del.onclick = () => { delete map[k]; draw(); };
      head.append(del);
      item.append(head);
      const body = el('div', 'f-ctl');
      body.append(control(node.map_value, map, k));
      item.append(body);
      list.append(item);
    }
  };
  add.onclick = () => {
    let i = 1;
    while (map[`key${i}`] !== undefined) i++;
    map[`key${i}`] = clone(node.map_value.default);
    draw();
  };
  draw();
  row.append(list);
  return row;
}

/* ── 스키마 트리 (응답 필드 정의) ──────────────────── */
function renderSchemaTree(box, fields) {
  box.innerHTML = '';
  if (!fields || !fields.length) {
    box.append(el('div', 'dim', '필드 없음 (빈 메시지)'));
    return;
  }
  box.append(schemaList(fields));
}

function schemaList(fields) {
  const ul = el('ul');
  for (const f of fields) {
    const li = el('li');
    li.append(el('span', 'fname', f.name), document.createTextNode(' : '));
    li.append(el('span', 'ftype', shortType(f.type)));
    if (f.repeated) li.append(el('span', 'rep', '[]'));
    if (f.enum) li.append(el('span', 'enum', ' = ' + f.enum.map((v) => v.name).join(' | ')));
    if (f.doc) li.append(el('div', 'f-doc', f.doc));
    ul.append(li);
    if (f.fields && f.fields.length) ul.append(schemaList(f.fields));
  }
  return ul;
}

/* ── 호출 ──────────────────────────────────────────── */
async function send() {
  if (!S.current) return;
  const key = S.current.method.key;
  let payload;
  try {
    payload = currentPayload();
  } catch (e) {
    $('req-err').textContent = 'JSON 오류: ' + e.message;
    $('req-err').classList.remove('hidden');
    return;
  }
  $('req-err').classList.add('hidden');
  const target = $('target').value.trim();
  LS.set('target', target);
  LS.set('saved:' + key, payload);

  $('res').textContent = '호출 중…';
  const started = performance.now();
  let out;
  try {
    out = await post('/api/invoke', {
      target,
      method: key,
      payload,
      timeout: Number($('timeout').value) || 10,
      max_responses: Number($('maxres').value) || 20,
      metadata: $('metadata').value,
    });
  } catch (e) {
    out = { ok: false, code: 'UI_ERROR', error: e.message, elapsed_ms: performance.now() - started };
  }

  const pill = $('status');
  pill.textContent = out.code || (out.ok ? 'OK' : 'ERROR');
  pill.className = 'pill ' + (out.ok ? 'ok' : 'bad');
  $('elapsed').textContent = out.elapsed_ms != null ? `${out.elapsed_ms} ms` : '';

  if (out.ok) {
    const body = out.responses.length === 1 ? out.responses[0] : out.responses;
    $('res').textContent = JSON.stringify(body, null, 2) +
      (out.truncated ? '\n\n… 스트림 수신 상한에 도달해 중단했습니다.' : '');
    setDot(true);
  } else {
    $('res').textContent = `${out.code || 'ERROR'}\n\n${out.error || ''}`;
    if (String(out.code).includes('UNAVAILABLE')) setDot(false);
  }
  pushHistory({ key, name: S.current.method.name, ok: !!out.ok, code: out.code, ms: out.elapsed_ms, payload });
}

/* ── 기록 ──────────────────────────────────────────── */
function pushHistory(entry) {
  const hist = LS.get('history', []);
  hist.unshift({ ...entry, at: new Date().toLocaleTimeString('ko-KR') });
  LS.set('history', hist.slice(0, 50));
  renderHistory();
}

function renderHistory() {
  const ul = $('hist');
  ul.innerHTML = '';
  for (const h of LS.get('history', [])) {
    const li = el('li');
    li.append(el('span', 'pill ' + (h.ok ? 'ok' : 'bad'), h.code || (h.ok ? 'OK' : 'ERR')));
    li.append(el('span', 'h-m', h.name));
    li.append(el('span', 'dim', `${h.ms ?? '-'} ms`));
    li.append(el('span', 'dim', h.at));
    li.onclick = async () => {
      await selectMethod(h.key);
      setModel(clone(h.payload));
    };
    ul.append(li);
  }
}

/* ── 일괄 점검 ─────────────────────────────────────── */
function renderSmokeList() {
  const box = $('sm-list');
  box.innerHTML = '';
  for (const svc of S.services) {
    const head = el('div', 'sm-svc', svc.full_name);
    head.title = svc.doc || '';
    box.append(head);
    for (const m of svc.methods) {
      const lab = el('label');
      lab.title = m.doc || '';
      const cb = el('input');
      cb.type = 'checkbox';
      cb.value = m.key;
      cb.checked = kindClass(m.name) === 'get';
      cb.onchange = updateSmokeCount;
      lab.append(cb, el('span', null, m.name), el('span', 'dim', ' → ' + shortType(m.output_type)));
      box.append(lab);
    }
  }
  updateSmokeCount();
}

const smokeBoxes = () => Array.from(document.querySelectorAll('#sm-list input[type=checkbox]'));
function updateSmokeCount() {
  $('sm-count').textContent = String(smokeBoxes().filter((c) => c.checked).length);
}

async function runSmoke() {
  const keys = smokeBoxes().filter((c) => c.checked).map((c) => c.value);
  const tbody = $('sm-table').querySelector('tbody');
  tbody.innerHTML = '';
  if (!keys.length) return;
  const btn = $('sm-run');
  btn.disabled = true;

  for (let i = 0; i < keys.length; i++) {
    btn.textContent = `실행 중… (${i + 1}/${keys.length})`;
    let row;
    try {
      const out = await post('/api/smoke', {
        target: $('target').value.trim(),
        methods: [keys[i]],
        timeout: Number($('sm-timeout').value) || 5,
      });
      row = out.rows[0];
    } catch (e) {
      row = { method: keys[i], ok: false, code: 'UI_ERROR', error: e.message, elapsed_ms: 0 };
    }
    const tr = el('tr');
    tr.append(el('td', 'm', row.method.split('/').pop()));
    tr.append(el('td', row.ok ? 'ok' : 'bad', row.code || ''));
    tr.append(el('td', null, String(row.elapsed_ms ?? '')));
    const note = row.ok ? JSON.stringify(row.response ?? {}) : (row.error || '');
    const td = el('td', 'note', note);
    td.title = note;
    tr.append(td);
    tbody.append(tr);
  }
  btn.disabled = false;
  btn.innerHTML = '선택 항목 실행 (<span id="sm-count"></span>)';
  updateSmokeCount();
}

/* ── 기타 ──────────────────────────────────────────── */
function setDot(ok) {
  const dot = $('conn-dot');
  dot.className = 'dot ' + (ok ? 'ok' : 'bad');
  dot.title = ok ? '연결됨' : '연결 실패';
}

function switchView(view) {
  S.view = view;
  document.querySelectorAll('.side-tab').forEach((b) => b.classList.toggle('active', b.dataset.view === view));
  $('view-browse').classList.toggle('hidden', view !== 'browse');
  $('view-smoke').classList.toggle('hidden', view !== 'smoke');
}

function bind() {
  $('search').oninput = (e) => { S.filter = e.target.value; renderTree(); };
  document.querySelectorAll('.side-tab').forEach((b) => { b.onclick = () => switchView(b.dataset.view); });
  document.querySelectorAll('.seg-btn').forEach((b) => { b.onclick = () => setMode(b.dataset.mode); });

  $('btn-ping').onclick = async () => {
    const target = $('target').value.trim();
    LS.set('target', target);
    $('conn-dot').className = 'dot';
    const r = await post('/api/ping', { target });
    setDot(r.ok);
  };
  $('target').onkeydown = (e) => { if (e.key === 'Enter') $('btn-ping').click(); };

  $('btn-template').onclick = () => {
    if (S.current) setModel(clone(S.current.input.template));
  };
  $('btn-format').onclick = () => {
    try {
      $('req').value = JSON.stringify(JSON.parse($('req').value.trim() || '{}'), null, 2);
      $('req-err').classList.add('hidden');
    } catch (e) {
      $('req-err').textContent = 'JSON 오류: ' + e.message;
      $('req-err').classList.remove('hidden');
    }
  };
  $('preset').onchange = (e) => {
    const v = e.target.value;
    e.target.value = '';
    if (!S.current || v === '') return;
    if (v === 'last') {
      setModel(LS.get('saved:' + S.current.method.key, clone(S.current.input.template)));
      return;
    }
    const p = (S.presets[S.current.method.key] || [])[Number(v)];
    if (p) setModel(clone(p.payload));
  };

  $('btn-send').onclick = send;
  $('btn-copy').onclick = () => navigator.clipboard?.writeText($('res').textContent);
  $('btn-clear-hist').onclick = () => { LS.set('history', []); renderHistory(); };

  document.addEventListener('keydown', (e) => {
    if ((e.ctrlKey || e.metaKey) && e.key === 'Enter') { e.preventDefault(); document.activeElement?.blur(); send(); }
    if ((e.ctrlKey || e.metaKey) && e.key === 'k') { e.preventDefault(); $('search').focus(); }
  });

  $('sm-readonly').onclick = () => {
    smokeBoxes().forEach((c) => { c.checked = kindClass(c.value.split('/').pop()) === 'get'; });
    updateSmokeCount();
  };
  $('sm-all').onclick = () => { smokeBoxes().forEach((c) => { c.checked = true; }); updateSmokeCount(); };
  $('sm-none').onclick = () => { smokeBoxes().forEach((c) => { c.checked = false; }); updateSmokeCount(); };
  $('sm-run').onclick = runSmoke;
  window.addEventListener('hashchange', openFromHash);

  $('btn-source').onclick = () => $('dlg-source').showModal();
  $('dlg-source').addEventListener('close', async (e) => {
    const dlg = $('dlg-source');
    if (dlg.returnValue !== 'ok') return;
    const form = dlg.querySelector('form');
    const type = form.stype.value;
    const value = form[type] ? form[type].value.trim() : '';
    try {
      const r = await post('/api/source', { type, value });
      $('src-info').textContent = `${r.stats.services} services · ${r.stats.methods} rpcs`;
      $('src-info').title = r.stats.source;
      const cat = await api('/api/catalog');
      S.services = cat.services;
      S.presets = cat.presets || {};
      S.current = null;
      $('panel').classList.add('hidden');
      $('empty').classList.remove('hidden');
      renderTree();
      renderSmokeList();
    } catch (err) {
      alert('소스 변경 실패: ' + err.message);
    }
  });
}

boot();

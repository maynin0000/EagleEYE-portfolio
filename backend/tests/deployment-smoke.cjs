// Explicit HTTPS deployment checks; does not create sessions, commands or incidents.
// SMOKE_VEHICLE=1 sends a heartbeat: use only with an idle test vehicle.
const assert = require('node:assert/strict');
const https = require('node:https');
const http = require('node:http');
const { randomUUID } = require('node:crypto');
const { io } = require('socket.io-client');

const base = process.env.SMOKE_BASE_URL;
const login = process.env.SMOKE_LOGIN;
const password = process.env.SMOKE_PASSWORD;
if (!base || !login || !password) throw new Error('SMOKE_BASE_URL/SMOKE_LOGIN/SMOKE_PASSWORD are required');

function request(path, method = 'GET', body, token) {
  const url = new URL(path, base);
  const payload = body ? JSON.stringify(body) : undefined;
  return new Promise((resolve, reject) => {
    const req = (url.protocol === 'https:' ? https : http).request(url, {
      method, timeout: 10000,
      headers: { ...(payload ? { 'Content-Type': 'application/json', 'Content-Length': Buffer.byteLength(payload) } : {}),
        ...(token ? { Authorization: `Bearer ${token}` } : {}) },
    }, res => {
      let data = '';
      res.on('data', chunk => { data += chunk; });
      res.on('end', () => {
        try { resolve({ status: res.statusCode, body: JSON.parse(data) }); }
        catch { reject(new Error(`Non-JSON response (${res.statusCode}) at ${path}`)); }
      });
    });
    req.on('timeout', () => req.destroy(new Error('HTTP timeout')));
    req.on('error', reject);
    req.end(payload);
  });
}

function monitor(token, transports) {
  return new Promise((resolve, reject) => {
    const socket = io(base, { path: '/ws/monitoring', transports, reconnection: false, autoConnect: false });
    const timer = setTimeout(() => finish(new Error('Snapshot timeout')), 10000);
    function finish(error) { clearTimeout(timer); socket.disconnect(); error ? reject(error) : resolve(); }
    socket.on('connect_error', finish);
    socket.on('connect', () => socket.send({ type: 'auth', data: { access_token: token } }));
    socket.on('message', event => {
      if (event.type === 'auth.error') finish(new Error('Monitoring authentication failed'));
      if (event.type === 'monitoring.snapshot') {
        try { assert.ok(Array.isArray(event.data.vehicles)); finish(); }
        catch (error) { finish(error); }
      }
    });
    socket.connect();
  });
}

function vehicle(token, expected) {
  return new Promise((resolve, reject) => {
    const socket = io(base, { path: '/ws/vehicle', transports: ['websocket'], reconnection: false,
      autoConnect: false, extraHeaders: { 'x-internal-token': token } });
    const timer = setTimeout(() => finish(new Error('Vehicle authentication timeout')), 10000);
    function finish(error) { clearTimeout(timer); socket.disconnect(); error ? reject(error) : resolve(); }
    socket.on('connect_error', error => {
      if (!expected && error.message === 'UNAUTHORIZED') finish();
      else finish(error);
    });
    socket.on('connect', () => {
      if (!expected) return finish(new Error('Invalid vehicle token accepted'));
      socket.send({ type: 'vehicle.heartbeat', message_id: randomUUID(), sent_at: new Date().toISOString(),
        data: { vehicle_code: process.env.SMOKE_VEHICLE_CODE || 'PV_001' } });
      setTimeout(() => finish(), 300);
    });
    socket.connect();
  });
}

async function main() {
  for (const path of ['/health', '/health/db']) {
    const result = await request(path);
    assert.equal(result.status, 200); assert.equal(result.body.success, true);
  }
  console.log('PASS HTTPS health + database');
  assert.equal((await request('/api/v1/dev/mock/state')).status, 404);
  assert.equal((await request('/api/v1/patrol-routes')).status, 401);
  assert.equal((await request('/api/v1/auth/login', 'POST', { login_id: 'operator01', password: 'eagleeye1234' })).status, 401);
  console.log('PASS development API/account excluded + unauthenticated access rejected');
  const result = await request('/api/v1/auth/login', 'POST', { login_id: login, password });
  assert.equal(result.status, 200);
  const token = result.body.data.access_token;
  assert.ok(token);
  assert.equal((await request('/api/v1/auth/me', 'GET', undefined, token)).status, 200);
  assert.equal((await request('/api/v1/patrol-routes', 'GET', undefined, token)).status, 200);
  assert.equal((await request('/api/v1/patrol-vehicles', 'GET', undefined, token)).status, 200);
  console.log('PASS production login + me + routes + vehicles');
  await monitor(token, ['websocket']);
  await monitor(token, ['polling']);
  console.log('PASS monitoring authentication + snapshot via WebSocket and HTTP polling');
  await vehicle('invalid-test-token', false);
  if (process.env.SMOKE_VEHICLE === '1') {
    assert.ok(process.env.INTERNAL_TOKEN, 'INTERNAL_TOKEN required for vehicle test');
    await vehicle(process.env.INTERNAL_TOKEN, true);
  }
  console.log('PASS vehicle authentication checks');
}
main().catch(error => { console.error('FAIL', error.message); process.exitCode = 1; });

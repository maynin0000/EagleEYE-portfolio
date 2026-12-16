import { test } from 'node:test';
import assert from 'node:assert/strict';
import { randomUUID } from 'node:crypto';
import { once } from 'node:events';
import { spawnSync } from 'node:child_process';
import { createApp } from '../src/app';
import { prisma } from '../src/lib/prisma';
import { signOperatorToken } from '../src/middleware/auth';
import { stopMockTimers } from '../src/services/mock';

test('mock HTTP patrol lifecycle, generated evidence and repeatable generators', async () => {
  const tag = randomUUID(), operator = randomUUID(), vehicle = randomUUID(), route = randomUUID();
  const server = createApp().listen(0, '127.0.0.1');
  await once(server, 'listening');
  const token = signOperatorToken({ operator_id: operator, login_id: tag });
  const request = async (path: string, body?: unknown, auth = true) => {
    const response = await fetch(`http://127.0.0.1:${(server.address() as { port: number }).port}/api/v1${path}`, {
      method: body === undefined ? 'GET' : 'POST', headers: { 'Content-Type': 'application/json', ...(auth ? { Authorization: `Bearer ${token}` } : {}) },
      body: body === undefined ? undefined : JSON.stringify(body),
    });
    return { status: response.status, body: await response.json() as any };
  };
  const mock = (path: string, body: unknown = { vehicle_code: tag }) => request('/dev/mock' + path, body);
  try {
    await prisma.operators.create({ data: { operator_id: operator, login_id: tag, password_hash: 'test-only', operator_name: 'test' } });
    await prisma.patrol_vehicles.create({ data: { patrol_vehicle_id: vehicle, vehicle_code: tag, vehicle_name: 'test' } });
    await prisma.patrol_routes.create({ data: { route_id: route, route_code: tag, route_name: 'test' } });
    assert.equal((await request('/dev/mock/vehicle/connect', { vehicle_code: tag }, false)).status, 401);
    assert.equal((await mock('/vehicle/connect', { vehicle_code: 'missing' })).status, 404);
    assert.equal((await mock('/vehicle/connect')).body.data.vehicle.connection_status, 'ONLINE');
    assert.equal((await mock('/vehicle/connect')).status, 200);
    assert.equal((await mock('/targets/start')).body.data.targets.length, 4);
    assert.equal((await mock('/targets/start')).body.data.targets.length, 4);
    assert.equal((await request(`/dev/mock/state?vehicle_code=${tag}`)).body.data.targets.length, 4);
    const start = await request('/patrol-sessions', { patrol_vehicle_id: vehicle, route_id: route });
    assert.equal(start.status, 201);
    const sid = start.body.data.session.session_id;
    assert.equal((await mock(`/vehicle-commands/${start.body.data.command.command_id}/complete`, {})).status, 200);
    assert.equal((await request(`/patrol-sessions/${sid}`)).body.data.session.session_status, 'RUNNING');
    assert.equal((await mock('/vehicle/status', { vehicle_code: tag, operating_status: 'TRACKING' })).status, 422);
    assert.equal((await mock('/vehicle/status', { vehicle_code: tag, operating_status: 'PATROLLING' })).status, 200);
    const incident = await mock('/anomaly-events', { vehicle_code: tag, track_id: 'MOCK-1', confirmed_score: 85,
      confirmed_at: new Date(Date.now() - 1000).toISOString() });
    assert.equal(incident.status, 201);
    assert.equal('confirmation_evidence' in incident.body.data, false);
    const eid = incident.body.data.event_id;
    const detail = (await request(`/anomaly-events/${eid}`)).body.data;
    assert.equal(detail.confirmation_evidence.timeline.length, 180);
    assert.equal(detail.confirmation_evidence.timeline[179].score, 85);
    const replay = await mock('/anomaly-events', { vehicle_code: tag, event_id: eid, track_id: 'MOCK-1', confirmed_score: 85,
      confirmed_at: new Date().toISOString() });
    assert.equal(replay.status, 200);
    const withdrawn = await request(`/anomaly-events/${eid}/decision`, { decision: 'WITHDRAW' });
    assert.equal(withdrawn.status, 200);
    const command = withdrawn.body.data.command.command_id;
    assert.equal((await mock(`/vehicle-commands/${command}/fail`, {})).body.data.failure_reason, 'MOCK_FAILED');
    assert.equal((await mock(`/vehicle-commands/${command}/complete`, {})).status, 409);
    const retried = (await request(`/vehicle-commands/${command}/retry`, {})).body.data;
    assert.equal((await mock(`/vehicle-commands/${retried.command_id}/complete`, {})).status, 200);
    const stop = (await request(`/patrol-sessions/${sid}/stop`, {})).body.data.command;
    assert.equal((await mock(`/vehicle-commands/${stop.command_id}/complete`, {})).status, 200);
    assert.equal((await request(`/patrol-sessions/${sid}`)).body.data.session.session_status, 'COMPLETED');
    assert.equal((await mock('/vehicle/status', { vehicle_code: tag, operating_status: 'IDLE' })).status, 200);
    assert.equal((await mock('/targets/stop')).body.data.targets.length, 0);
    assert.equal((await mock('/targets/stop')).status, 200);
    assert.equal((await mock('/vehicle/disconnect')).body.data.vehicle.connection_status, 'OFFLINE');
    assert.equal((await mock('/vehicle/disconnect')).status, 200);
    assert.equal((await mock('/targets/start')).status, 409);
    assert.equal(await prisma.anomaly_events.count({ where: { session_id: sid } }), 1);
  } finally {
    stopMockTimers();
    try {
      const sessions = await prisma.patrol_sessions.findMany({ where: { patrol_vehicle_id: vehicle } });
      const ids = sessions.map(x => x.session_id);
      await prisma.vehicle_commands.deleteMany({ where: { session_id: { in: ids } } });
      await prisma.anomaly_events.deleteMany({ where: { session_id: { in: ids } } });
      await prisma.patrol_sessions.deleteMany({ where: { patrol_vehicle_id: vehicle } });
      await prisma.patrol_routes.deleteMany({ where: { route_id: route } });
      await prisma.patrol_vehicles.deleteMany({ where: { patrol_vehicle_id: vehicle } });
      await prisma.operators.deleteMany({ where: { operator_id: operator } });
    } finally {
      await new Promise<void>(resolve => server.close(() => resolve()));
      await prisma.$disconnect();
    }
  }
});

test('production and explicit disable hide every mock endpoint', () => {
  const script = `const {createApp}=require('./src/app.ts');
    const server=createApp().listen(0,'127.0.0.1',async()=>{try{
      const paths=['vehicle/connect','vehicle/disconnect','targets/start','targets/stop','anomaly-events',
        'vehicle/status','vehicle-commands/invalid/complete','vehicle-commands/invalid/fail','state'];
      for(const path of paths){const r=await fetch('http://127.0.0.1:'+server.address().port+'/api/v1/dev/mock/'+path,
        {method:path==='state'?'GET':'POST'});if(r.status!==404)throw new Error(path+': '+r.status);}
      server.close();
    }catch(e){console.error(e);process.exit(1)}});`;
  for (const overrides of [{ NODE_ENV: 'production', ENABLE_DEV_API: 'true' }, { NODE_ENV: 'development', ENABLE_DEV_API: 'false' }]) {
    const result = spawnSync(process.execPath, ['--import', 'tsx', '-e', script], {
      env: { ...process.env, ...overrides }, encoding: 'utf8', timeout: 15000,
    });
    assert.equal(result.status, 0, result.stderr);
  }
});

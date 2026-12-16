import { test } from 'node:test';
import assert from 'node:assert/strict';
import { randomUUID } from 'node:crypto';
import { once } from 'node:events';
import { createApp } from '../src/app';
import { prisma } from '../src/lib/prisma';
import { env } from '../src/config/env';
import { signOperatorToken } from '../src/middleware/auth';

test('event queries filter, paginate and expose evidence only in detail', async () => {
  const operator = randomUUID(), vehicle = randomUUID(), route = randomUUID(), tag = randomUUID();
  const sessions = [randomUUID(), randomUUID()];
  const server = createApp().listen(0, '127.0.0.1');
  await once(server, 'listening');
  const token = signOperatorToken({ operator_id: operator, login_id: tag });
  const get = async (path: string, auth: 'operator' | 'internal' | 'none' = 'operator') => {
    const response = await fetch(`http://127.0.0.1:${(server.address() as { port: number }).port}/api/v1/anomaly-events${path}`, {
      headers: auth === 'operator' ? { Authorization: `Bearer ${token}` } : auth === 'internal' ? { 'X-Internal-Token': env.internalToken } : {},
    });
    return { status: response.status, body: await response.json() as any };
  };
  try {
    await prisma.operators.create({ data: { operator_id: operator, login_id: tag, operator_name: 'test', password_hash: 'test-only' } });
    await prisma.patrol_vehicles.create({ data: { patrol_vehicle_id: vehicle, vehicle_code: tag, vehicle_name: 'test' } });
    await prisma.patrol_routes.create({ data: { route_id: route, route_code: tag, route_name: 'test' } });
    for (const session_id of sessions) await prisma.patrol_sessions.create({ data: { session_id, patrol_vehicle_id: vehicle,
      operator_id: operator, route_id: route, session_status: 'COMPLETED' } });
    const evidence = { summary: { model_version: 'query-fixture' }, timeline: [{ t: 0, score: 80 }] };
    const at = new Date('2026-01-01T00:00:00Z');
    const events = [];
    for (let index = 0; index < 4; index++) events.push(await prisma.anomaly_events.create({ data: {
      event_id: randomUUID(), session_id: index === 3 ? sessions[1] : sessions[0], track_id: `track-${index}`,
      confirmed_score: 80 + index, confirmed_at: index === 0 ? new Date(at.getTime() - 1000) : at,
      ...(index === 2 ? { outcome: 'HANDED_OVER', closed_at: at, operator_decision: 'DISPATCH',
        decided_at: at, decided_by_operator_id: operator } : {}),
      ...(index === 0 ? { confirmation_evidence: evidence } : {}),
    } }));
    const prefix = `?session_id=${sessions[0]}`;
    assert.equal((await get('', 'none')).status, 401);
    assert.equal((await get('', 'internal')).status, 403);
    assert.equal((await get(`/${events[0].event_id}`, 'none')).status, 401);
    assert.equal((await get(`/${events[0].event_id}`, 'internal')).status, 403);
    assert.equal((await get('/invalid')).status, 404);
    assert.equal((await get(`/${randomUUID()}`)).body.error.code, 'RESOURCE_NOT_FOUND');
    for (const query of ['?status=unknown', '?status=open&status=closed', '?session_id=invalid', '?session_id[]=bad']) {
      assert.equal((await get(query)).status, 422);
    }
    const listed = (await get(prefix)).body;
    assert.equal(listed.page.total, 3);
    assert.equal(listed.page.page, 0);
    assert.equal(listed.page.size, 20);
    const expected = events.slice(0, 3).sort((a, b) => b.confirmed_at.getTime() - a.confirmed_at.getTime() || b.event_id.localeCompare(a.event_id));
    assert.deepEqual(listed.data.map((e: any) => e.event_id), expected.map(e => e.event_id));
    assert.ok(listed.data.every((e: any) => !('confirmation_evidence' in e)));
    const open = (await get(prefix + '&status=open')).body;
    assert.equal(open.page.total, 2);
    assert.ok(open.data.every((e: any) => e.closed_at === null));
    const closed = (await get(prefix + '&status=closed')).body;
    assert.equal(closed.page.total, 1);
    assert.equal(closed.data[0].outcome, 'HANDED_OVER');
    assert.equal(closed.data[0].decided_by_operator_id, operator);
    assert.equal((await get(`?session_id=${sessions[1]}`)).body.page.total, 1);
    for (let page = 0; page < 3; page++) {
      const paged = (await get(prefix + `&size=1&page=${page}`)).body;
      assert.equal(paged.data[0].event_id, expected[page].event_id);
      assert.equal(paged.page.total, 3);
    }
    assert.deepEqual((await get(prefix + '&page=20&size=1')).body.data, []);
    assert.equal((await get(prefix + '&size=1000')).body.page.size, 100);
    assert.deepEqual((await get(`?session_id=${randomUUID()}`)).body.data, []);
    assert.deepEqual((await get(`/${events[0].event_id}`)).body.data.confirmation_evidence, evidence);
    assert.equal((await get(`/${events[1].event_id}`)).body.data.confirmation_evidence, null);
    const detail = (await get(`/${events[2].event_id}`)).body.data;
    assert.equal(detail.operator_decision, 'DISPATCH');
    assert.equal(detail.outcome, 'HANDED_OVER');
    assert.equal(await prisma.anomaly_events.count({ where: { session_id: { in: sessions } } }), 4);
  } finally {
    try {
      await prisma.anomaly_events.deleteMany({ where: { session_id: { in: sessions } } });
      await prisma.patrol_sessions.deleteMany({ where: { session_id: { in: sessions } } });
      await prisma.patrol_routes.deleteMany({ where: { route_id: route } });
      await prisma.patrol_vehicles.deleteMany({ where: { patrol_vehicle_id: vehicle } });
      await prisma.operators.deleteMany({ where: { operator_id: operator } });
    } finally {
      await new Promise<void>((resolve, reject) => server.close(error => error ? reject(error) : resolve()));
      await prisma.$disconnect();
    }
  }
});

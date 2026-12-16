import { test } from 'node:test';
import assert from 'node:assert/strict';
import { randomUUID } from 'node:crypto';
import { once } from 'node:events';
import { createApp } from '../src/app';
import { prisma } from '../src/lib/prisma';
import { env } from '../src/config/env';
import { anomalyNotifications } from '../src/services/anomalyEvents';
import { signOperatorToken } from '../src/middleware/auth';
import { stopSession } from '../src/services/patrolSessions';

test('anomaly registration authorization, idempotency, evidence and concurrent stop', async () => {
  const tag = randomUUID(), operator = randomUUID(), vehicle = randomUUID(), route = randomUUID(), session = randomUUID();
  const server = createApp().listen(0, '127.0.0.1');
  await once(server, 'listening');
  const notices: any[] = [];
  const listener = (event: unknown) => { notices.push(event); };
  anomalyNotifications.on('anomaly.confirmed', listener);
  const post = async (body: unknown, auth: 'internal' | 'operator' | 'none' = 'internal') => {
    const response = await fetch(`http://127.0.0.1:${(server.address() as { port: number }).port}/api/v1/internal/anomaly-events`, {
      method: 'POST', headers: { 'Content-Type': 'application/json', ...(auth === 'internal' ? { 'X-Internal-Token': env.internalToken }
        : auth === 'operator' ? { Authorization: `Bearer ${signOperatorToken({ operator_id: operator, login_id: tag })}` } : {}) }, body: JSON.stringify(body),
    });
    return { status: response.status, body: await response.json() as any };
  };
  const input = (track = randomUUID()) => ({ event_id: randomUUID(), vehicle_code: tag, track_id: track, confirmed_score: 80,
    confirmed_at: new Date(Date.now() - 1000).toISOString() });
  const evidence = () => ({ summary: { threshold: 70, window_sec: 2, above_sec: 1, above_ratio: 0.5,
    required_ratio: 0.5, primary_reason: 'LANE_WEAVING', reason_counts: { LANE_WEAVING: 1 }, model_version: 'test' },
    timeline: [{ t: 0, score: 60 }, { t: 1, score: 80, reason: 'LANE_WEAVING' }] });
  try {
    await prisma.operators.create({ data: { operator_id: operator, login_id: tag, operator_name: 'test', password_hash: 'test-only' } });
    await prisma.patrol_vehicles.create({ data: { patrol_vehicle_id: vehicle, vehicle_code: tag, vehicle_name: 'test' } });
    await prisma.patrol_routes.create({ data: { route_id: route, route_code: tag, route_name: 'test' } });
    assert.equal((await post(input(), 'none')).status, 401);
    assert.equal((await post(input(), 'operator')).status, 403);
    assert.equal((await post(input())).body.error.code, 'NO_ACTIVE_SESSION');
    await prisma.patrol_sessions.create({ data: { session_id: session, patrol_vehicle_id: vehicle, operator_id: operator, route_id: route, session_status: 'RUNNING', started_at: new Date(Date.now() - 10000) } });
    for (const patch of [{ confirmed_score: 101 }, { confirmed_score: -1 }, { track_id: '' }, { confirmed_at: 'bad' }, { session_id: session }]) {
      assert.equal((await post({ ...input(), ...patch })).status, 422);
    }
    const body = { ...input(), evidence: evidence() };
    const duplicate = await Promise.all([post(body), post(body)]);
    assert.deepEqual(duplicate.map(x => x.status).sort(), [200, 201]);
    assert.equal(notices.length, 1);
    assert.equal('confirmation_evidence' in notices[0], false);
    assert.equal('confirmation_evidence' in duplicate[0].body.data, false);
    assert.deepEqual((await prisma.anomaly_events.findUniqueOrThrow({ where: { event_id: body.event_id } })).confirmation_evidence, body.evidence);
    const replay = await post({ ...body, confirmed_score: 12, evidence: null });
    assert.equal(replay.status, 200);
    assert.equal(replay.body.data.confirmed_score, 80);
    assert.equal((await post({ ...body, track_id: randomUUID() })).body.error.code, 'EVENT_ID_CONFLICT');
    assert.equal((await post({ ...body, event_id: randomUUID() })).body.error.code, 'DUPLICATE_OPEN_EVENT');
    const track = randomUUID();
    const sameTrack = await Promise.all([post(input(track)), post(input(track))]);
    assert.deepEqual(sameTrack.map(x => x.status).sort(), [201, 409]);
    const badEvidence = [null, {}, { summary: {}, timeline: [] }, { ...evidence(), extra: '가'.repeat(23000) },
      { ...evidence(), timeline: [{ t: 0, score: 80 }] },
      { ...evidence(), timeline: [{ t: 0, score: 60 }, { t: 2, score: 80 }] },
      { ...evidence(), timeline: [{ t: 0, score: 60 }, { t: 1, score: 81 }] }];
    for (const invalid of badEvidence) {
      const rejected = { ...input(), evidence: invalid };
      assert.equal((await post(rejected)).status, 422);
      assert.equal(await prisma.anomaly_events.count({ where: { event_id: rejected.event_id } }), 0);
    }
    const noEvidence = input();
    assert.equal((await post(noEvidence)).status, 201);
    assert.equal((await prisma.anomaly_events.findUniqueOrThrow({ where: { event_id: noEvidence.event_id } })).confirmation_evidence, null);
    // A closed target may be confirmed again with a new event ID.
    await prisma.anomaly_events.update({ where: { event_id: noEvidence.event_id }, data: { outcome: 'TARGET_LOST', closed_at: new Date() } });
    assert.equal((await post(input(noEvidence.track_id))).status, 201);
    const racing = input();
    const [registered] = await Promise.all([post(racing), stopSession(session, true)]);
    assert.ok([201, 409].includes(registered.status));
    assert.equal(await prisma.anomaly_events.count({ where: { session_id: session, closed_at: null } }), 0);
    assert.equal((await post(body)).body.error.code, 'NO_ACTIVE_SESSION');
  } finally {
    anomalyNotifications.off('anomaly.confirmed', listener);
    try {
      await prisma.vehicle_commands.deleteMany({ where: { session_id: session } });
      await prisma.anomaly_events.deleteMany({ where: { session_id: session } });
      await prisma.patrol_sessions.deleteMany({ where: { session_id: session } });
      await prisma.patrol_routes.deleteMany({ where: { route_id: route } });
      await prisma.patrol_vehicles.deleteMany({ where: { patrol_vehicle_id: vehicle } });
      await prisma.operators.deleteMany({ where: { operator_id: operator } });
    } finally {
      await new Promise<void>((resolve, reject) => server.close(error => error ? reject(error) : resolve()));
      await prisma.$disconnect();
    }
  }
});

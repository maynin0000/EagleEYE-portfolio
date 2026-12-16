import { test } from 'node:test';
import assert from 'node:assert/strict';
import { randomUUID } from 'node:crypto';
import { once } from 'node:events';
import { createApp } from '../src/app';
import { prisma } from '../src/lib/prisma';
import { env } from '../src/config/env';
import { signOperatorToken } from '../src/middleware/auth';
import { recordHeartbeat, forgetVehicle } from '../src/services/vehicleState';
import { stopSession } from '../src/services/patrolSessions';
import { reportCommandResult } from '../src/services/vehicleCommands';
import { databaseTime } from '../src/lib/databaseTime';

test('operator decisions, handover, rollback and concurrent session stop', async () => {
  const operator = randomUUID(), vehicle = randomUUID(), route = randomUUID(), session = randomUUID(), tag = randomUUID();
  const server = createApp().listen(0, '127.0.0.1');
  await once(server, 'listening');
  const token = signOperatorToken({ operator_id: operator, login_id: tag });
  const request = async (id: string, suffix: string, body: unknown = {}, auth: 'operator' | 'internal' | 'none' = 'operator') => {
    const response = await fetch(`http://127.0.0.1:${(server.address() as { port: number }).port}/api/v1/anomaly-events/${id}/${suffix}`, {
      method: 'POST', headers: { 'Content-Type': 'application/json', ...(auth === 'operator' ? { Authorization: `Bearer ${token}` }
        : auth === 'internal' ? { 'X-Internal-Token': env.internalToken } : {}) }, body: JSON.stringify(body),
    });
    return { status: response.status, body: await response.json() as any };
  };
  const decide = (id: string, decision: string) => request(id, 'decision', { decision });
  const handover = (id: string) => request(id, 'handover');
  const completeReturn = async () => {
    const command = await prisma.vehicle_commands.findFirstOrThrow({ where: { session_id: session, command_type: 'RETURN_TO_PATROL', command_status: 'PENDING' } });
    await reportCommandResult(command.command_id, { result: 'COMPLETED', occurred_at: await databaseTime(prisma) });
  };
  const event = () => prisma.anomaly_events.create({ data: { event_id: randomUUID(), session_id: session, track_id: randomUUID(),
    confirmed_score: 80, confirmed_at: new Date(Date.now() - 1000), confirmation_evidence: { summary: {}, timeline: [] } } });
  try {
    await prisma.operators.create({ data: { operator_id: operator, login_id: tag, password_hash: 'test-only', operator_name: 'test' } });
    await prisma.patrol_vehicles.create({ data: { patrol_vehicle_id: vehicle, vehicle_code: tag, vehicle_name: 'test' } });
    await prisma.patrol_routes.create({ data: { route_id: route, route_code: tag, route_name: 'test' } });
    await prisma.patrol_sessions.create({ data: { session_id: session, patrol_vehicle_id: vehicle, route_id: route,
      operator_id: operator, session_status: 'RUNNING', started_at: new Date(Date.now() - 10000) } });
    recordHeartbeat(tag);
    const first = await event();
    assert.equal((await request(first.event_id, 'decision', { decision: 'DISPATCH' }, 'none')).status, 401);
    assert.equal((await request(first.event_id, 'decision', { decision: 'DISPATCH' }, 'internal')).status, 403);
    assert.equal((await request(first.event_id, 'handover', {}, 'none')).status, 401);
    assert.equal((await request(first.event_id, 'handover', {}, 'internal')).status, 403);
    assert.equal((await decide('invalid', 'DISPATCH')).status, 404);
    assert.equal((await decide(randomUUID(), 'DISPATCH')).status, 404);
    assert.equal((await handover(randomUUID())).status, 404);
    assert.equal((await decide(first.event_id, 'UNKNOWN')).status, 422);
    assert.equal((await request(first.event_id, 'decision', { decision: 'DISPATCH', operator_id: randomUUID() })).status, 422);
    assert.equal((await request(first.event_id, 'handover', { police_arrived: true })).status, 422);
    assert.equal((await handover(first.event_id)).status, 409);
    const dispatches = await Promise.all([decide(first.event_id, 'DISPATCH'), decide(first.event_id, 'DISPATCH')]);
    assert.deepEqual(dispatches.map(x => x.status).sort(), [200, 409]);
    const dispatch = dispatches.find(x => x.status === 200)!.body.data;
    assert.equal(dispatch.command, null);
    assert.equal(dispatch.event.closed_at, null);
    assert.equal(dispatch.event.decided_by_operator_id, operator);
    assert.equal('confirmation_evidence' in dispatch.event, false);
    assert.equal(await prisma.vehicle_commands.count({ where: { event_id: first.event_id } }), 0);
    const handed = await handover(first.event_id);
    assert.equal(handed.status, 200);
    assert.equal(handed.body.data.event.outcome, 'HANDED_OVER');
    assert.equal(handed.body.data.event.operator_decision, 'DISPATCH');
    assert.equal(handed.body.data.event.decided_at, dispatch.event.decided_at);
    assert.equal(handed.body.data.command.command_type, 'RETURN_TO_PATROL');
    assert.equal(handed.body.data.command.event_id, first.event_id);
    assert.equal((await handover(first.event_id)).status, 409);
    assert.equal((await decide(first.event_id, 'WITHDRAW')).status, 409);
    await completeReturn();

    const second = await event();
    const withdrawals = await Promise.all([decide(second.event_id, 'WITHDRAW'), decide(second.event_id, 'WITHDRAW')]);
    assert.deepEqual(withdrawals.map(x => x.status).sort(), [200, 409]);
    assert.equal(withdrawals.find(x => x.status === 200)!.body.data.event.outcome, 'WITHDRAWN');
    assert.equal(await prisma.vehicle_commands.count({ where: { event_id: second.event_id } }), 1);
    await completeReturn();
    const third = await event();
    await decide(third.event_id, 'DISPATCH');
    const race = await Promise.all([decide(third.event_id, 'WITHDRAW'), handover(third.event_id)]);
    assert.deepEqual(race.map(x => x.status).sort(), [200, 409]);
    assert.equal(await prisma.vehicle_commands.count({ where: { event_id: third.event_id } }), 1);
    await completeReturn();
    const fourth = await event();
    await decide(fourth.event_id, 'DISPATCH');
    assert.equal((await decide(fourth.event_id, 'WITHDRAW')).body.data.event.operator_decision, 'WITHDRAW');
    await completeReturn();

    // Command creation failure must roll the event decision back too.
    const blocked = await event();
    await prisma.vehicle_commands.create({ data: { session_id: session, event_id: blocked.event_id, command_type: 'RETURN_TO_PATROL' } });
    assert.equal((await decide(blocked.event_id, 'WITHDRAW')).status, 409);
    const unchanged = await prisma.anomaly_events.findUniqueOrThrow({ where: { event_id: blocked.event_id } });
    assert.equal(unchanged.operator_decision, null);
    assert.equal(unchanged.closed_at, null);
    // Another event in the same session is also blocked until this return completes.
    const other = await event();
    assert.equal((await decide(other.event_id, 'WITHDRAW')).status, 409);
    await completeReturn();
    const offline = await event();
    forgetVehicle(tag);
    const offlineDecision = await decide(offline.event_id, 'WITHDRAW');
    assert.equal(offlineDecision.status, 200);
    assert.equal(offlineDecision.body.data.event.outcome, 'WITHDRAWN');
    assert.equal(offlineDecision.body.data.command.failure_reason, 'VEHICLE_OFFLINE');
    recordHeartbeat(tag);
    const ending = await event();
    const [decision] = await Promise.all([decide(ending.event_id, 'WITHDRAW'), stopSession(session, true)]);
    assert.ok([200, 409].includes(decision.status));
    assert.equal(await prisma.anomaly_events.count({ where: { session_id: session, closed_at: null } }), 0);
    assert.equal(await prisma.vehicle_commands.count({ where: { session_id: session, command_status: 'PENDING' } }), 0);
    assert.equal((await prisma.anomaly_events.findUniqueOrThrow({ where: { event_id: first.event_id } })).outcome, 'HANDED_OVER');
    assert.equal((await decide(ending.event_id, 'DISPATCH')).status, 409);
  } finally {
    try {
      await prisma.vehicle_commands.deleteMany({ where: { session_id: session } });
      await prisma.anomaly_events.deleteMany({ where: { session_id: session } });
      await prisma.patrol_sessions.deleteMany({ where: { session_id: session } });
      await prisma.patrol_routes.deleteMany({ where: { route_id: route } });
      await prisma.patrol_vehicles.deleteMany({ where: { patrol_vehicle_id: vehicle } });
      await prisma.operators.deleteMany({ where: { operator_id: operator } });
    } finally {
      forgetVehicle(tag);
      await new Promise<void>((resolve, reject) => server.close(error => error ? reject(error) : resolve()));
      await prisma.$disconnect();
    }
  }
});

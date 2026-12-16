import { test } from 'node:test';
import assert from 'node:assert/strict';
import { randomUUID } from 'node:crypto';
import { once } from 'node:events';
import { createApp } from '../src/app';
import { env } from '../src/config/env';
import { prisma } from '../src/lib/prisma';
import { databaseTime } from '../src/lib/databaseTime';
import { signOperatorToken } from '../src/middleware/auth';
import { forgetVehicle, recordHeartbeat } from '../src/services/vehicleState';
import { sweepExpiredCommands } from '../src/services/vehicleCommands';

test('command HTTP results, retries, expiration and session transitions', async () => {
  const operatorId = randomUUID(), vehicleId = randomUUID(), routeId = randomUUID(), tag = randomUUID();
  const server = createApp().listen(0, '127.0.0.1');
  await once(server, 'listening');
  const base = `http://127.0.0.1:${(server.address() as { port: number }).port}/api/v1`;
  const jwt = signOperatorToken({ operator_id: operatorId, login_id: tag });
  const request = async (path: string, body?: unknown, auth: 'operator' | 'internal' | 'none' = 'operator') => {
    const response = await fetch(base + path, { method: body === undefined ? 'GET' : 'POST',
      headers: { 'Content-Type': 'application/json', ...(auth === 'operator' ? { Authorization: `Bearer ${jwt}` }
        : auth === 'internal' ? { 'X-Internal-Token': env.internalToken } : {}) },
      body: body === undefined ? undefined : JSON.stringify(body) });
    return { status: response.status, body: await response.json() as any };
  };
  const result = async (id: string, status = 'COMPLETED', at?: string) => request(`/internal/vehicle-commands/${id}/result`,
    { result: status, occurred_at: at ?? (await databaseTime(prisma)).toISOString(), reason: status === 'FAILED' ? 'TEST_FAILURE' : null }, 'internal');
  const start = async () => {
    recordHeartbeat(tag);
    const response = await request('/patrol-sessions', { patrol_vehicle_id: vehicleId, route_id: routeId });
    assert.equal(response.status, 201);
    return response.body.data;
  };
  const stop = (id: string, force = false) => request(`/patrol-sessions/${id}/stop`, { force });
  const retry = (id: string) => request(`/vehicle-commands/${id}/retry`, {});
  try {
    await prisma.operators.create({ data: { operator_id: operatorId, login_id: tag, password_hash: 'test-only', operator_name: 'test' } });
    await prisma.patrol_vehicles.create({ data: { patrol_vehicle_id: vehicleId, vehicle_code: tag, vehicle_name: 'test' } });
    await prisma.patrol_routes.create({ data: { route_id: routeId, route_code: tag, route_name: 'test' } });
    const first = await start();
    const id = first.command.command_id, sid = first.session.session_id;
    assert.equal((await request('/vehicle-commands', undefined, 'none')).status, 401);
    assert.equal((await request('/vehicle-commands', undefined, 'internal')).status, 403);
    assert.equal((await request(`/internal/vehicle-commands/${id}/result`, {}, 'operator')).status, 403);
    assert.equal((await request(`/internal/vehicle-commands/${id}/result`, {}, 'none')).status, 401);
    assert.equal((await request(`/internal/vehicle-commands/${id}/result`, { result: 'SENT', occurred_at: 'bad' }, 'internal')).status, 422);
    assert.equal((await request('/vehicle-commands?session_id=invalid')).status, 422);
    assert.equal((await request('/vehicle-commands/invalid')).status, 404);
    assert.equal((await result(randomUUID())).status, 404);
    assert.equal((await result(id, 'COMPLETED', '1999-01-01T00:00:00Z')).status, 422);
    const at = (await databaseTime(prisma)).toISOString();
    const duplicates = await Promise.all([result(id, 'COMPLETED', at), result(id, 'COMPLETED', at)]);
    assert.deepEqual(duplicates.map(x => x.status), [200, 200]);
    assert.equal((await result(id, 'FAILED')).status, 409);
    assert.equal((await retry(id)).status, 409);
    const running = await prisma.patrol_sessions.findUniqueOrThrow({ where: { session_id: sid } });
    assert.equal(running.session_status, 'RUNNING');
    assert.equal(running.started_at!.toISOString(), at);
    assert.equal((await prisma.patrol_vehicles.findUniqueOrThrow({ where: { patrol_vehicle_id: vehicleId } })).operating_status, 'IDLE');
    const list = await request(`/vehicle-commands?session_id=${sid}&size=1`);
    assert.equal(list.body.page.total, 1);
    assert.equal(list.body.data[0].command_id, id);

    const failedStop = (await stop(sid)).body.data.command;
    assert.equal((await result(failedStop.command_id, 'FAILED')).status, 200);
    assert.equal((await prisma.patrol_sessions.findUniqueOrThrow({ where: { session_id: sid } })).session_status, 'RUNNING');
    const retries = await Promise.all([retry(failedStop.command_id), retry(failedStop.command_id)]);
    assert.deepEqual(retries.map(x => x.status).sort(), [201, 409]);
    const retried = retries.find(x => x.status === 201)!.body.data;
    assert.notEqual(retried.command_id, failedStop.command_id);
    assert.equal((await request(`/vehicle-commands/${failedStop.command_id}`)).body.data.failure_reason, 'TEST_FAILURE');
    const event = await prisma.anomaly_events.create({ data: { event_id: randomUUID(), session_id: sid,
      track_id: tag, confirmed_score: 0.9, confirmed_at: new Date() } });
    const returnCommand = await prisma.vehicle_commands.create({ data: { session_id: sid, event_id: event.event_id, command_type: 'RETURN_TO_PATROL' } });
    assert.equal((await result(returnCommand.command_id)).status, 200);
    assert.equal((await prisma.anomaly_events.findUniqueOrThrow({ where: { event_id: event.event_id } })).closed_at, null);
    assert.equal((await result(retried.command_id)).status, 200);
    assert.equal((await prisma.patrol_sessions.findUniqueOrThrow({ where: { session_id: sid } })).session_status, 'COMPLETED');
    assert.equal((await prisma.anomaly_events.findUniqueOrThrow({ where: { event_id: event.event_id } })).outcome, 'UNRESOLVED');
    assert.equal((await retry(failedStop.command_id)).status, 409);

    // Keep test commands in the future so a separately running development API's
    // real-time timeout worker cannot expire them before this test's manual sweep.
    // The manual sweep is also scoped to this test's session, so it never touches
    // another developer's pending command in the shared local database.
    const cutoff = new Date((await databaseTime(prisma)).getTime() + 10 * 60 * 1000);
    for (const reason of ['TIMEOUT', 'SERVER_RESTARTED'] as const) {
      const pending = await start();
      const deadline = cutoff.getTime() - env.commandTimeoutSec.START_PATROL * 1000;
      await prisma.vehicle_commands.update({ where: { command_id: pending.command.command_id }, data: { requested_at: new Date(deadline) } });
      await Promise.all([
        sweepExpiredCommands(reason, cutoff, pending.session.session_id),
        sweepExpiredCommands(reason, cutoff, pending.session.session_id),
      ]);
      const expired = (await request(`/vehicle-commands/${pending.command.command_id}`)).body.data;
      assert.equal(expired.command_status, 'FAILED');
      assert.equal(expired.failure_reason, reason);
      assert.equal((await result(expired.command_id)).status, 409);
      assert.equal((await retry(expired.command_id)).status, 409);
      assert.equal((await prisma.patrol_sessions.findUniqueOrThrow({ where: { session_id: pending.session.session_id } })).end_reason, `START_FAILED: ${reason}`);
    }
    for (const type of ['RETURN_TO_PATROL', 'STOP_PATROLLING'] as const) {
      const fresh = await start();
      await result(fresh.command.command_id);
      const event = await prisma.anomaly_events.create({ data: { event_id: randomUUID(), session_id: fresh.session.session_id,
        track_id: randomUUID(), confirmed_score: 80, confirmed_at: new Date() } });
      const deadline = cutoff.getTime() - env.commandTimeoutSec[type] * 1000;
      const pending = await prisma.vehicle_commands.create({ data: { session_id: fresh.session.session_id,
        event_id: type === 'RETURN_TO_PATROL' ? event.event_id : null, command_type: type, requested_at: new Date(deadline + 1) } });
      await sweepExpiredCommands('TIMEOUT', cutoff, fresh.session.session_id);
      assert.equal((await request(`/vehicle-commands/${pending.command_id}`)).body.data.command_status, 'PENDING');
      await prisma.vehicle_commands.update({ where: { command_id: pending.command_id }, data: { requested_at: new Date(deadline) } });
      await sweepExpiredCommands('TIMEOUT', cutoff, fresh.session.session_id);
      assert.equal((await request(`/vehicle-commands/${pending.command_id}`)).body.data.failure_reason, 'TIMEOUT');
      assert.equal((await prisma.patrol_sessions.findUniqueOrThrow({ where: { session_id: fresh.session.session_id } })).session_status, 'RUNNING');
      const retried = (await retry(pending.command_id)).body.data;
      assert.equal(retried.event_id, pending.event_id);
      assert.equal(retried.command_type, type);
      assert.equal((await result(retried.command_id)).status, 200);
      if (type === 'RETURN_TO_PATROL') await stop(fresh.session.session_id, true);
    }
    const last = await start();
    await result(last.command.command_id);
    forgetVehicle(tag);
    const offline = await stop(last.session.session_id);
    assert.equal(offline.body.data.command.failure_reason, 'VEHICLE_OFFLINE');
    recordHeartbeat(tag);
    const pendingStop = (await retry(offline.body.data.command.command_id)).body.data;
    const race = await Promise.all([stop(last.session.session_id, true), result(pendingStop.command_id)]);
    assert.deepEqual(race.map(x => x.status).sort(), [200, 409]);
    assert.equal(await prisma.vehicle_commands.count({ where: { session_id: last.session.session_id, command_status: 'PENDING' } }), 0);
  } finally {
    try {
      const sessions = await prisma.patrol_sessions.findMany({ where: { patrol_vehicle_id: vehicleId }, select: { session_id: true } });
      const ids = sessions.map(x => x.session_id);
      await prisma.vehicle_commands.deleteMany({ where: { session_id: { in: ids } } });
      await prisma.anomaly_events.deleteMany({ where: { session_id: { in: ids } } });
      await prisma.patrol_sessions.deleteMany({ where: { patrol_vehicle_id: vehicleId } });
      await prisma.patrol_vehicles.deleteMany({ where: { patrol_vehicle_id: vehicleId } });
      await prisma.patrol_routes.deleteMany({ where: { route_id: routeId } });
      await prisma.operators.deleteMany({ where: { operator_id: operatorId } });
    } finally {
      forgetVehicle(tag);
      await new Promise<void>((resolve, reject) => server.close(error => error ? reject(error) : resolve()));
      await prisma.$disconnect();
    }
  }
});

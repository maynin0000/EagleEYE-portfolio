import { test } from 'node:test';
import assert from 'node:assert/strict';
import { randomUUID } from 'node:crypto';
import { once } from 'node:events';
import { createApp } from '../src/app';
import { prisma } from '../src/lib/prisma';
import { databaseTime } from '../src/lib/databaseTime';
import { signOperatorToken } from '../src/middleware/auth';
import { recordHeartbeat, forgetVehicle } from '../src/services/vehicleState';

test('session HTTP lifecycle and concurrent duplicate protection', async () => {
  const tag = randomUUID();
  const operatorId = randomUUID(), otherOperatorId = randomUUID(), vehicleId = randomUUID(), routeId = randomUUID();
  const server = createApp().listen(0, '127.0.0.1');
  await once(server, 'listening');
  const address = server.address() as { port: number };
  const token = signOperatorToken({ operator_id: operatorId, login_id: tag });
  const request = async (path: string, body?: unknown, authenticated = true) => {
    const res = await fetch(`http://127.0.0.1:${address.port}/api/v1/patrol-sessions${path}`, {
      method: body === undefined ? 'GET' : 'POST',
      headers: { 'Content-Type': 'application/json', ...(authenticated ? { Authorization: `Bearer ${token}` } : {}) },
      body: body === undefined ? undefined : JSON.stringify(body),
    });
    return { status: res.status, body: await res.json() as any };
  };
  try {
    await prisma.operators.create({ data: { operator_id: operatorId, login_id: tag, password_hash: 'test-only', operator_name: 'integration' } });
    await prisma.operators.create({ data: { operator_id: otherOperatorId, login_id: `${tag}-other`, password_hash: 'test-only', operator_name: '다른 담당자' } });
    await prisma.patrol_vehicles.create({ data: { patrol_vehicle_id: vehicleId, vehicle_code: tag, vehicle_name: 'integration' } });
    await prisma.patrol_routes.create({ data: { route_id: routeId, route_code: tag, route_name: 'integration' } });
    const body = { patrol_vehicle_id: vehicleId, route_id: routeId };
    assert.equal((await request('', undefined, false)).status, 401);
    assert.equal((await request('', {})).status, 422);
    assert.equal((await request('/invalid')).status, 404);
    assert.equal((await request(`/${randomUUID()}`)).status, 404);
    assert.equal((await request(`/${randomUUID()}/stop`, {})).status, 404);
    assert.equal((await request('', { ...body, operator_id: randomUUID() })).status, 422);
    assert.equal((await request('', body)).body.error.code, 'VEHICLE_OFFLINE');
    recordHeartbeat(tag);
    await prisma.patrol_routes.update({ where: { route_id: routeId }, data: { is_active: false } });
    assert.equal((await request('', body)).status, 404);
    assert.equal(await prisma.patrol_sessions.count({ where: { patrol_vehicle_id: vehicleId } }), 0);
    await prisma.patrol_routes.update({ where: { route_id: routeId }, data: { is_active: true } });
    const starts = await Promise.all([request('', body), request('', body)]);
    assert.deepEqual(starts.map(r => r.status).sort(), [201, 409]);
    const id = starts.find(r => r.status === 201)!.body.data.session.session_id;
    assert.equal(starts.find(r => r.status === 201)!.body.data.session.operator_id, operatorId);
    assert.equal(starts.find(r => r.status === 201)!.body.data.session.operator_name, 'integration');
    assert.equal(starts.find(r => r.status === 201)!.body.data.session.started_at, null);
    assert.equal(starts.find(r => r.status === 201)!.body.data.session.event_count, 0);
    assert.equal((await request(`/${id}`)).body.data.session.route_code, tag);
    assert.equal((await request(`/${id}`)).body.data.session.operator_name, 'integration');
    assert.equal((await request(`/${id}`)).body.data.commands.length, 1);
    assert.equal((await request('/active')).body.data.session.session_id, id);
    assert.equal((await request('/active')).body.data.session.operator_name, 'integration');
    assert.equal((await request('?page=0&size=1')).body.page.size, 1);
    assert.equal((await request(`/${id}/stop`, { force: 'false' })).status, 422);
    assert.equal((await request(`/${id}/stop`, {})).body.data.session.session_status, 'CANCELLED');
    assert.equal((await request(`/${id}/stop`, {})).status, 409);
    const cancelled = await prisma.vehicle_commands.findFirstOrThrow({ where: { session_id: id } });
    assert.equal(cancelled.failure_reason, 'CANCELLED');
    recordHeartbeat(tag);
    const running = (await request('', body)).body.data.session.session_id;
    // Emulate the command result that Story 83 will receive from the vehicle.
    const now = await databaseTime(prisma);
    await prisma.vehicle_commands.updateMany({ where: { session_id: running }, data: { command_status: 'COMPLETED', completed_at: now } });
    await prisma.patrol_sessions.update({ where: { session_id: running }, data: { session_status: 'RUNNING', started_at: now } });
    await prisma.anomaly_events.create({ data: { event_id: randomUUID(), session_id: running, track_id: 'test', confirmed_score: 80, confirmed_at: now, confirmation_evidence: { secret: true } } });
    const detail = (await request(`/${running}`)).body.data;
    assert.equal(detail.session.event_count, 1);
    assert.equal('confirmation_evidence' in detail.events[0], false);
    const stops = await Promise.all([request(`/${running}/stop`, {}), request(`/${running}/stop`, {})]);
    assert.deepEqual(stops.map(r => r.status).sort(), [200, 409]);
    assert.equal(stops.find(r => r.status === 200)!.body.data.session.session_status, 'RUNNING');
    assert.equal((await request(`/${running}/stop`, { force: true })).body.data.session.session_status, 'FAILED');
    assert.equal(await prisma.vehicle_commands.count({ where: { session_id: running, command_status: 'PENDING' } }), 0);
    assert.equal((await prisma.anomaly_events.findFirstOrThrow({ where: { session_id: running } })).outcome, 'UNRESOLVED');
    await prisma.patrol_sessions.update({ where: { session_id: id }, data: { operator_id: otherOperatorId } });
    const otherSession = (await request(`/${id}`)).body.data.session;
    assert.equal(otherSession.operator_name, '다른 담당자');
    const history = (await request('?page=0&size=10')).body.data as Array<{ session_id: string; operator_name: string }>;
    assert.equal(history.find(session => session.session_id === id)?.operator_name, '다른 담당자');
  } finally {
    try {
    // Remove only rows owned by this test's random vehicle, never existing seed data.
    const sessions = await prisma.patrol_sessions.findMany({ where: { patrol_vehicle_id: vehicleId }, select: { session_id: true } });
    const ids = sessions.map(s => s.session_id);
    await prisma.vehicle_commands.deleteMany({ where: { session_id: { in: ids } } });
    await prisma.anomaly_events.deleteMany({ where: { session_id: { in: ids } } });
    await prisma.patrol_sessions.deleteMany({ where: { patrol_vehicle_id: vehicleId } });
    await prisma.patrol_vehicles.deleteMany({ where: { patrol_vehicle_id: vehicleId } });
    await prisma.patrol_routes.deleteMany({ where: { route_id: routeId } });
    await prisma.operators.deleteMany({ where: { operator_id: operatorId } });
    await prisma.operators.deleteMany({ where: { operator_id: otherOperatorId } });
    } finally {
      forgetVehicle(tag);
      server.closeAllConnections();
      await new Promise<void>(resolve => server.close(() => resolve()));
      await prisma.$disconnect();
    }
  }
});

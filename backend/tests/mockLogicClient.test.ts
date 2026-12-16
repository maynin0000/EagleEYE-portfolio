import { test } from 'node:test';
import assert from 'node:assert/strict';
import { randomUUID } from 'node:crypto';
import { createServer } from 'node:http';
import { once } from 'node:events';
import { io } from 'socket.io-client';
import { MockLogicClient } from '../src/dev/mockLogicClient';
import { createApp } from '../src/app';
import { attachRealtime } from '../src/realtime/server';
import { prisma } from '../src/lib/prisma';
import { env } from '../src/config/env';
import { signOperatorToken } from '../src/middleware/auth';
import { forgetVehicle } from '../src/services/vehicleState';

async function until(check: () => Promise<boolean> | boolean) {
  const deadline = Date.now() + 7000;
  while (!await check()) {
    if (Date.now() > deadline) throw new Error('condition timeout');
    await new Promise(resolve => setTimeout(resolve, 30));
  }
}

test('standalone mock relays telemetry, executes commands, reconnects, confirms and loses targets', async () => {
  const operatorId = randomUUID(), vehicleId = randomUUID(), routeId = randomUUID();
  const code = `MOCK-${randomUUID()}`;
  const server = createServer(createApp());
  const realtime = attachRealtime(server);
  server.listen(0, '127.0.0.1');
  await once(server, 'listening');
  const url = `http://127.0.0.1:${(server.address() as { port: number }).port}`;
  const client = new MockLogicClient({ url, token: env.internalToken, vehicleCode: code, delayMs: 80 });
  const monitor = io(url, { path: '/ws/monitoring', transports: ['websocket'], autoConnect: false });
  const received: string[] = [];
  const jwt = signOperatorToken({ operator_id: operatorId, login_id: code });
  const post = async (path: string, body: unknown = {}) => {
    const response = await fetch(`${url}/api/v1${path}`, { method: 'POST',
      headers: { Authorization: `Bearer ${jwt}`, 'Content-Type': 'application/json' }, body: JSON.stringify(body) });
    assert.ok(response.ok, `${path}: ${response.status}`);
    return (await response.json() as any).data;
  };
  try {
    await prisma.operators.create({ data: { operator_id: operatorId, login_id: code, password_hash: 'test', operator_name: 'test' } });
    await prisma.patrol_vehicles.create({ data: { patrol_vehicle_id: vehicleId, vehicle_code: code, vehicle_name: 'test' } });
    await prisma.patrol_routes.create({ data: { route_id: routeId, route_code: code, route_name: 'test' } });
    monitor.on('message', message => received.push(message.type));
    monitor.on('connect', () => monitor.send({ type: 'auth', data: { access_token: jwt } }));
    monitor.connect();
    await until(() => received.includes('monitoring.snapshot'));
    client.start();
    await until(() => received.includes('vehicle.connection_changed') && received.includes('vehicle.telemetry'));
    const start = await post('/patrol-sessions', { patrol_vehicle_id: vehicleId, route_id: routeId });
    await until(async () => (await prisma.patrol_sessions.findUniqueOrThrow({ where: { session_id: start.session.session_id } })).session_status === 'RUNNING');
    // Replaying a completed command must not execute it again or change its occurrence time.
    const original = await prisma.vehicle_commands.findUniqueOrThrow({ where: { command_id: start.command.command_id } });
    realtime.vehicles.sockets.sockets.forEach(socket => socket.send({ type: 'command.request', data: {
      command_id: original.command_id, session_id: original.session_id, vehicle_code: code,
      command_type: 'START_PATROL', route_code: code, event_id: null,
    } }));
    await client.confirm();
    await until(() => received.includes('anomaly.confirmed'));
    assert.equal(client.status, 'TRACKING');
    client.loseTarget();
    await until(async () => (await prisma.anomaly_events.findFirst({ where: { session_id: original.session_id } }))?.outcome === 'TARGET_LOST');
    await until(() => client.status === 'PATROLLING');
    const after = await prisma.vehicle_commands.findUniqueOrThrow({ where: { command_id: original.command_id } });
    assert.equal(after.completed_at?.toISOString(), original.completed_at?.toISOString());
    client.reconnect();
    await until(() => !client.socket.connected);
    // PENDING command created while offline must arrive on reconnect.
    const event = await prisma.anomaly_events.findFirstOrThrow({ where: { session_id: original.session_id } });
    const pending = await prisma.vehicle_commands.create({ data: { session_id: original.session_id, event_id: event.event_id, command_type: 'RETURN_TO_PATROL' } });
    await until(async () => (await prisma.vehicle_commands.findUniqueOrThrow({ where: { command_id: pending.command_id } })).command_status === 'COMPLETED');
    client.failNext();
    const failed = await prisma.vehicle_commands.create({ data: { session_id: original.session_id, event_id: event.event_id, command_type: 'RETURN_TO_PATROL' } });
    await realtime.deliverCommand(failed.command_id);
    await until(async () => (await prisma.vehicle_commands.findUniqueOrThrow({ where: { command_id: failed.command_id } })).command_status === 'FAILED');
    const stop = await prisma.vehicle_commands.create({ data: { session_id: original.session_id, command_type: 'STOP_PATROLLING' } });
    await realtime.deliverCommand(stop.command_id);
    await until(async () => (await prisma.patrol_sessions.findUniqueOrThrow({ where: { session_id: original.session_id } })).session_status === 'COMPLETED');
    assert.equal(client.status, 'IDLE');
    assert.ok(received.includes('target.risk_updated'));
  } finally {
    client.stop(); monitor.close(); await realtime.close();
    const sessions = await prisma.patrol_sessions.findMany({ where: { patrol_vehicle_id: vehicleId } });
    const ids = sessions.map(row => row.session_id);
    await prisma.vehicle_commands.deleteMany({ where: { session_id: { in: ids } } });
    await prisma.anomaly_events.deleteMany({ where: { session_id: { in: ids } } });
    await prisma.patrol_sessions.deleteMany({ where: { patrol_vehicle_id: vehicleId } });
    await prisma.patrol_vehicles.deleteMany({ where: { patrol_vehicle_id: vehicleId } });
    await prisma.patrol_routes.deleteMany({ where: { route_id: routeId } });
    await prisma.operators.deleteMany({ where: { operator_id: operatorId } });
    forgetVehicle(code); await prisma.$disconnect();
  }
});

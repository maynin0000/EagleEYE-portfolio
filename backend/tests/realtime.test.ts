import { test } from 'node:test';
import assert from 'node:assert/strict';
import { randomUUID } from 'node:crypto';
import { createServer } from 'node:http';
import { once } from 'node:events';
import { io, type Socket } from 'socket.io-client';
import { createApp } from '../src/app';
import { env } from '../src/config/env';
import { prisma } from '../src/lib/prisma';
import { signOperatorToken } from '../src/middleware/auth';
import { attachRealtime } from '../src/realtime/server';
import { forgetVehicle, recordHeartbeat } from '../src/services/vehicleState';

type Message = { type: string; message_id: string; sent_at: string; data: any };

function message(type: string, data: Record<string, unknown>, id = randomUUID()) {
  return { type, message_id: id, sent_at: new Date().toISOString(), data };
}

function waitFor(socket: Socket, type: string, timeoutMs = 3_000): Promise<Message> {
  return new Promise((resolve, reject) => {
    const timer = setTimeout(() => {
      socket.off('message', listener);
      reject(new Error(`${type} 메시지를 기다리다 timeout`));
    }, timeoutMs);
    const listener = (value: Message) => {
      if (value?.type !== type) return;
      clearTimeout(timer);
      socket.off('message', listener);
      resolve(value);
    };
    socket.on('message', listener);
  });
}

test('vehicle and monitoring realtime authentication, relay, commands and reconnect', async () => {
  const operatorId = randomUUID(), vehicleId = randomUUID(), routeId = randomUUID(), tag = `WS-${randomUUID()}`;
  const server = createServer(createApp());
  const realtime = attachRealtime(server);
  server.listen(0, '127.0.0.1');
  await once(server, 'listening');
  const origin = `http://127.0.0.1:${(server.address() as { port: number }).port}`;
  const jwt = signOperatorToken({ operator_id: operatorId, login_id: tag });
  const sockets: Socket[] = [];
  const connect = (path: string, options: Record<string, unknown> = {}) => {
    const socket = io(origin, { path, transports: ['websocket'], forceNew: true, reconnection: false, ...options });
    sockets.push(socket);
    return socket;
  };
  const request = async (path: string, body: unknown, internal = false) => {
    const response = await fetch(`${origin}/api/v1${path}`, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json', ...(internal
        ? { 'X-Internal-Token': env.internalToken }
        : { Authorization: `Bearer ${jwt}` }) },
      body: JSON.stringify(body),
    });
    return { status: response.status, body: await response.json() as any };
  };

  try {
    await prisma.operators.create({ data: { operator_id: operatorId, login_id: tag, password_hash: 'test', operator_name: 'test' } });
    await prisma.patrol_vehicles.create({ data: { patrol_vehicle_id: vehicleId, vehicle_code: tag, vehicle_name: 'test' } });
    await prisma.patrol_routes.create({ data: { route_id: routeId, route_code: tag, route_name: 'test' } });

    const rejected = connect('/ws/vehicle', { extraHeaders: { 'X-Internal-Token': 'wrong' } });
    const [connectError] = await once(rejected, 'connect_error');
    assert.equal((connectError as Error).message, 'UNAUTHORIZED');
    rejected.close();

    const monitor = connect('/ws/monitoring');
    await once(monitor, 'connect');
    const authOk = waitFor(monitor, 'auth.ok');
    const initialSnapshot = waitFor(monitor, 'monitoring.snapshot');
    monitor.send({ type: 'auth', data: { access_token: jwt } });
    assert.equal((await authOk).data.operator.operator_id, operatorId);
    assert.equal((await initialSnapshot).data.vehicles.some((v: any) => v.vehicle_code === tag), true);

    const vehicle = connect('/ws/vehicle', { extraHeaders: { 'X-Internal-Token': env.internalToken } });
    await once(vehicle, 'connect');
    const online = waitFor(monitor, 'vehicle.connection_changed');
    vehicle.send(message('vehicle.heartbeat', { vehicle_code: tag }));
    assert.equal((await online).data.connection_status, 'ONLINE');

    const degraded = waitFor(monitor, 'vehicle.connection_changed', env.heartbeat.sweepMs + 2_000);
    recordHeartbeat(tag, new Date(Date.now() - (env.heartbeat.degradedSec + 1) * 1_000));
    assert.equal((await degraded).data.connection_status, 'DEGRADED');
    const onlineAgain = waitFor(monitor, 'vehicle.connection_changed');
    vehicle.send(message('vehicle.heartbeat', { vehicle_code: tag }));
    assert.equal((await onlineAgain).data.connection_status, 'ONLINE');

    const telemetryId = randomUUID();
    const telemetry = waitFor(monitor, 'vehicle.telemetry');
    let telemetryCount = 0;
    monitor.on('message', (value: Message) => { if (value.type === 'vehicle.telemetry') telemetryCount++; });
    const telemetryMessage = message('vehicle.telemetry', {
      vehicle_code: tag, operating_status: 'PATROLLING', target_track_id: null,
      speed_kph: 36, x: 10, y: 20, heading_rad: 1.5,
    }, telemetryId);
    vehicle.send(telemetryMessage);
    assert.equal((await telemetry).data.speed_kph, 36);
    vehicle.send(telemetryMessage);
    await new Promise(resolve => setTimeout(resolve, 100));
    assert.equal(telemetryCount, 1);

    const risks = waitFor(monitor, 'target.risk_updated');
    vehicle.send(message('target.risk_updated', { vehicle_code: tag, targets: [{
      track_id: 'TRACK-1', risk_score: 82, risk_level: 'HIGH', behavior: 'LANE_WEAVING',
      speed_kph: 45, bbox: [1, 2, 3, 4],
    }] }));
    assert.equal((await risks).data.targets[0].track_id, 'TRACK-1');

    const commandRequest = waitFor(vehicle, 'command.request');
    const commandUpdated = waitFor(monitor, 'command.updated');
    const sessionUpdated = waitFor(monitor, 'session.updated');
    const started = await request('/patrol-sessions', { patrol_vehicle_id: vehicleId, route_id: routeId });
    assert.equal(started.status, 201);
    assert.equal((await commandRequest).data.route_code, tag);
    assert.equal((await commandUpdated).data.command_type, 'START_PATROL');
    assert.equal((await sessionUpdated).data.session_status, 'CREATED');

    const running = waitFor(monitor, 'session.updated');
    await request(`/internal/vehicle-commands/${started.body.data.command.command_id}/result`, {
      result: 'COMPLETED', occurred_at: new Date(Date.now() + 10).toISOString(), reason: null,
    }, true);
    const runningSession = (await running).data;
    assert.equal(runningSession.session_status, 'RUNNING');
    assert.equal(runningSession.operator_name, started.body.data.session.operator_name);
    assert.equal(runningSession.route_code, tag);
    assert.equal(runningSession.vehicle_code, tag);
    assert.equal(runningSession.event_count, 0);
    assert.match(runningSession.session_title, /^\d{4}-\d{2}-\d{2}_test 순찰 일지$/);

    const eventId = randomUUID();
    await prisma.anomaly_events.create({ data: {
      event_id: eventId, session_id: started.body.data.session.session_id,
      track_id: 'TRACK-1', confirmed_score: 82, confirmed_at: new Date(),
    } });
    const anomalyUpdated = waitFor(monitor, 'anomaly.updated');
    vehicle.send(message('vehicle.status_changed', {
      vehicle_code: tag, operating_status: 'RETURNING', reason: 'TARGET_LOST',
      target_track_id: 'TRACK-1', event_id: eventId,
    }));
    assert.equal((await anomalyUpdated).data.outcome, 'TARGET_LOST');

    const offline = waitFor(monitor, 'vehicle.connection_changed');
    vehicle.close();
    assert.equal((await offline).data.connection_status, 'OFFLINE');

    const pending = await prisma.vehicle_commands.create({ data: {
      session_id: started.body.data.session.session_id, command_type: 'RETURN_TO_PATROL', event_id: eventId,
    } });
    const reconnected = connect('/ws/vehicle', { extraHeaders: { 'X-Internal-Token': env.internalToken } });
    await once(reconnected, 'connect');
    const replayed = waitFor(reconnected, 'command.request');
    reconnected.send(message('vehicle.heartbeat', { vehicle_code: tag }));
    assert.equal((await replayed).data.command_id, pending.command_id);

    const secondMonitor = connect('/ws/monitoring');
    await once(secondMonitor, 'connect');
    const snapshot = waitFor(secondMonitor, 'monitoring.snapshot');
    secondMonitor.send({ type: 'auth', data: { access_token: jwt } });
    const restored = await snapshot;
    assert.equal(restored.data.targets.some((target: any) => target.vehicle_code === tag && target.track_id === 'TRACK-1'), true);
  } finally {
    for (const socket of sockets) socket.close();
    await realtime.close();
    if (server.listening) await new Promise<void>((resolve, reject) => server.close(error => error ? reject(error) : resolve()));
    const sessions = await prisma.patrol_sessions.findMany({ where: { patrol_vehicle_id: vehicleId }, select: { session_id: true } });
    const ids = sessions.map(row => row.session_id);
    await prisma.vehicle_commands.deleteMany({ where: { session_id: { in: ids } } });
    await prisma.anomaly_events.deleteMany({ where: { session_id: { in: ids } } });
    await prisma.patrol_sessions.deleteMany({ where: { patrol_vehicle_id: vehicleId } });
    await prisma.patrol_vehicles.deleteMany({ where: { patrol_vehicle_id: vehicleId } });
    await prisma.patrol_routes.deleteMany({ where: { route_id: routeId } });
    await prisma.operators.deleteMany({ where: { operator_id: operatorId } });
    forgetVehicle(tag);
    await prisma.$disconnect();
  }
});

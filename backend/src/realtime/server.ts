import { randomUUID } from 'node:crypto';
import type { Server as HttpServer } from 'node:http';
import { Server, type Socket } from 'socket.io';
import { env } from '../config/env';
import { verifyOperatorToken } from '../middleware/auth';
import { prisma } from '../lib/prisma';
import { activeSession } from '../services/patrolSessions';
import {
  connectionStatus,
  recordDisconnect,
  recordHeartbeat,
  recordTargets,
  recordTelemetry,
  sweepConnectionChanges,
  targetsOf,
} from '../services/vehicleState';
import { listVehicleViews } from '../services/vehicleView';
import { anomalyNotifications } from '../services/anomalyEvents';
import { authMessage, type RealtimeEnvelope, vehicleMessage } from './contracts';
import { realtimeEvents } from './events';

const AUTH_TIMEOUT_MS = 5_000;
const MESSAGE_ID_TTL_MS = 60_000;

function envelope(type: string, data: unknown): RealtimeEnvelope {
  return { type, message_id: randomUUID(), sent_at: new Date().toISOString(), data };
}

function internalToken(socket: Socket): string | undefined {
  const value = socket.handshake.headers['x-internal-token'];
  return Array.isArray(value) ? value[0] : value;
}

export function attachRealtime(server: HttpServer) {
  const monitoring = new Server(server, { path: '/ws/monitoring', cors: { origin: true, credentials: true } });
  const vehicles = new Server(server, { path: '/ws/vehicle', cors: { origin: false } });
  const vehicleByCode = new Map<string, Socket>();
  const codeBySocket = new Map<string, string>();
  const seenMessageIds = new Map<string, number>();

  const sendMonitoring = (type: string, data: unknown) => {
    const message = envelope(type, data);
    for (const socket of monitoring.sockets.sockets.values()) {
      if (socket.data.authenticated === true) socket.send(message);
    }
  };

  const sendConnection = async (vehicleCode: string, status: string, at: Date | null) => {
    await prisma.patrol_vehicles.updateMany({
      where: { vehicle_code: vehicleCode },
      data: { last_heartbeat_at: status === 'OFFLINE' ? null : at },
    });
    sendMonitoring('vehicle.connection_changed', {
      vehicle_code: vehicleCode,
      connection_status: status,
      last_heartbeat_at: at?.toISOString() ?? null,
    });
  };

  const monitoringSnapshot = async () => {
    const vehicleViews = await listVehicleViews();
    const active = await activeSession();
    return {
      vehicles: vehicleViews,
      active_session: active?.session ?? null,
      open_events: active?.open_events ?? [],
      pending_commands: active?.pending_commands ?? [],
      targets: vehicleViews.flatMap(vehicle =>
        targetsOf(vehicle.vehicle_code).map(target => ({ vehicle_code: vehicle.vehicle_code, ...target })),
      ),
    };
  };

  monitoring.on('connection', socket => {
    const timer = setTimeout(() => {
      if (socket.data.authenticated !== true) {
        socket.send(envelope('auth.error', { code: 'UNAUTHORIZED', message: '5초 안에 인증해야 합니다.' }));
        socket.disconnect(true);
      }
    }, AUTH_TIMEOUT_MS);
    timer.unref();

    socket.on('message', async raw => {
      if (socket.data.authenticated === true) return;
      const parsed = authMessage.safeParse(raw);
      if (!parsed.success) {
        clearTimeout(timer);
        socket.send(envelope('auth.error', { code: 'UNAUTHORIZED', message: '인증 메시지가 올바르지 않습니다.' }));
        return socket.disconnect(true);
      }
      try {
        socket.data.operator = verifyOperatorToken(parsed.data.data.access_token);
        socket.data.authenticated = true;
        clearTimeout(timer);
        socket.send(envelope('auth.ok', { operator: socket.data.operator }));
        socket.send(envelope('monitoring.snapshot', await monitoringSnapshot()));
      } catch {
        clearTimeout(timer);
        socket.send(envelope('auth.error', { code: 'UNAUTHORIZED', message: '토큰이 만료되었거나 올바르지 않습니다.' }));
        socket.disconnect(true);
      }
    });
  });

  vehicles.use((socket, next) => {
    if (internalToken(socket) !== env.internalToken) return next(new Error('UNAUTHORIZED'));
    next();
  });

  const commandPayload = async (commandId: string) => {
    const command = await prisma.vehicle_commands.findUnique({
      where: { command_id: commandId },
      include: {
        patrol_sessions: { include: { patrol_vehicles: true, patrol_routes: true } },
        anomaly_events: { select: { track_id: true } },
      },
    });
    if (!command || command.command_status !== 'PENDING') return null;
    return {
      command_id: command.command_id,
      command_type: command.command_type,
      session_id: command.session_id,
      vehicle_code: command.patrol_sessions.patrol_vehicles.vehicle_code,
      route_code: command.patrol_sessions.patrol_routes.route_code,
      scenario_id: command.patrol_sessions.patrol_routes.scenario_id,
      event_id: command.event_id,
      track_id: command.anomaly_events?.track_id ?? null,
    };
  };

  const deliverCommand = async (commandId: string) => {
    const data = await commandPayload(commandId);
    if (!data) return false;
    const socket = vehicleByCode.get(data.vehicle_code);
    if (!socket?.connected) return false;
    socket.send(envelope('command.request', data));
    return true;
  };

  const deliverPending = async (vehicleCode: string) => {
    const rows = await prisma.vehicle_commands.findMany({
      where: {
        command_status: 'PENDING',
        patrol_sessions: { patrol_vehicles: { vehicle_code: vehicleCode } },
      },
      select: { command_id: true },
      orderBy: { requested_at: 'asc' },
    });
    for (const row of rows) await deliverCommand(row.command_id);
  };

  const bindVehicle = async (socket: Socket, vehicleCode: string) => {
    const row = await prisma.patrol_vehicles.findUnique({ where: { vehicle_code: vehicleCode } });
    if (!row) throw new Error('RESOURCE_NOT_FOUND');
    const bound = codeBySocket.get(socket.id);
    if (bound && bound !== vehicleCode) throw new Error('VEHICLE_CODE_MISMATCH');
    if (!bound) {
      const previous = vehicleByCode.get(vehicleCode);
      vehicleByCode.set(vehicleCode, socket);
      codeBySocket.set(socket.id, vehicleCode);
      // 새 연결을 먼저 주인으로 등록해야 이전 소켓의 disconnect 이벤트가
      // 방금 붙은 차량을 OFFLINE 으로 되돌리지 않는다.
      if (previous && previous.id !== socket.id) previous.disconnect(true);
      await deliverPending(vehicleCode);
    }
  };

  vehicles.on('connection', socket => {
    socket.on('message', async raw => {
      const parsed = vehicleMessage.safeParse(raw);
      if (!parsed.success) {
        return socket.send(envelope('message.error', {
          code: 'VALIDATION_ERROR',
          details: parsed.error.issues,
        }));
      }
      const now = Date.now();
      for (const [id, seenAt] of seenMessageIds) {
        if (now - seenAt > MESSAGE_ID_TTL_MS) seenMessageIds.delete(id);
      }
      if (seenMessageIds.has(parsed.data.message_id)) return;
      seenMessageIds.set(parsed.data.message_id, now);

      const message = parsed.data;
      try {
        await bindVehicle(socket, message.data.vehicle_code);
        if (message.type === 'vehicle.heartbeat') {
          // 연결 생존 여부는 차량 시계가 아니라 서버 수신 시각으로 계산한다.
          const at = new Date();
          const changed = recordHeartbeat(message.data.vehicle_code, at);
          if (changed) await sendConnection(message.data.vehicle_code, changed, at);
        } else if (message.type === 'vehicle.telemetry') {
          const data = message.data;
          recordTelemetry(data.vehicle_code, {
            operating_status: data.operating_status,
            target_track_id: data.target_track_id,
            speed_kph: data.speed_kph,
            x: data.x ?? null,
            y: data.y ?? null,
            heading_rad: data.heading_rad ?? null,
            observed_at: message.sent_at,
          });
          sendMonitoring('vehicle.telemetry', { ...data, connection_status: connectionStatus(data.vehicle_code) });
        } else if (message.type === 'target.risk_updated') {
          const targets = message.data.targets.map(target => ({
            ...target,
            behavior: target.behavior ?? null,
            speed_kph: target.speed_kph ?? null,
            bbox: target.bbox ?? null,
          }));
          recordTargets(message.data.vehicle_code, targets, message.sent_at);
          sendMonitoring('target.risk_updated', { vehicle_code: message.data.vehicle_code, targets });
        } else {
          const data = message.data;
          const result = await prisma.$transaction(async tx => {
            const changed = await tx.patrol_vehicles.update({
              where: { vehicle_code: data.vehicle_code },
              data: { operating_status: data.operating_status, status_changed_at: new Date(message.sent_at) },
            });
            if (data.reason !== 'TARGET_LOST' || data.operating_status === 'TRACKING') {
              return { changed, closed: null };
            }
            const session = await tx.patrol_sessions.findFirst({
              where: { patrol_vehicle_id: changed.patrol_vehicle_id, session_status: 'RUNNING' },
              select: { session_id: true },
            });
            if (!session) return { changed, closed: null };
            if (!data.event_id && !data.target_track_id) return { changed, closed: null };
            await tx.$queryRaw`SELECT session_id FROM patrol_sessions WHERE session_id = ${session.session_id}::uuid FOR UPDATE`;
            const open = await tx.anomaly_events.findFirst({
              where: {
                session_id: session.session_id,
                closed_at: null,
                ...(data.event_id ? { event_id: data.event_id } : { track_id: data.target_track_id ?? undefined }),
              },
            });
            if (!open) return { changed, closed: null };
            const closed = await tx.anomaly_events.update({
              where: { event_id: open.event_id },
              data: { outcome: 'TARGET_LOST', closed_at: new Date(message.sent_at) },
            });
            const { confirmation_evidence: _evidence, ...view } = closed;
            return { changed, closed: view };
          });
          sendMonitoring('vehicle.status_changed', {
            ...result.changed,
            status_changed_at: result.changed.status_changed_at.toISOString(),
          });
          if (result.closed) sendMonitoring('anomaly.updated', result.closed);
        }
      } catch (error) {
        socket.send(envelope('message.error', {
          code: error instanceof Error ? error.message : 'INTERNAL_ERROR',
        }));
      }
    });

    socket.on('disconnect', () => {
      const code = codeBySocket.get(socket.id);
      codeBySocket.delete(socket.id);
      if (!code || vehicleByCode.get(code)?.id !== socket.id) return;
      vehicleByCode.delete(code);
      const changed = recordDisconnect(code);
      if (changed) void sendConnection(code, changed, null).catch(error => console.error('[vehicle.disconnect]', error));
    });
  });

  const onCommandCreated = (commandId: string) => void deliverCommand(commandId).catch(error => {
    console.error('[command.request]', error);
  });
  const onMonitoringChanged = ({ type, data }: { type: string; data: unknown }) => sendMonitoring(type, data);
  const onAnomalyConfirmed = (data: unknown) => sendMonitoring('anomaly.confirmed', data);
  realtimeEvents.on('command.created', onCommandCreated);
  realtimeEvents.on('monitoring.changed', onMonitoringChanged);
  anomalyNotifications.on('anomaly.confirmed', onAnomalyConfirmed);

  const sweepTimer = setInterval(() => {
    for (const changed of sweepConnectionChanges()) {
      void sendConnection(changed.vehicleCode, changed.status, changed.lastHeartbeatAt);
    }
  }, env.heartbeat.sweepMs);
  sweepTimer.unref();

  return {
    monitoring,
    vehicles,
    deliverCommand,
    close: async () => {
      clearInterval(sweepTimer);
      realtimeEvents.off('command.created', onCommandCreated);
      realtimeEvents.off('monitoring.changed', onMonitoringChanged);
      anomalyNotifications.off('anomaly.confirmed', onAnomalyConfirmed);
      await Promise.all([
        new Promise<void>(resolve => monitoring.close(() => resolve())),
        new Promise<void>(resolve => vehicles.close(() => resolve())),
      ]);
    },
  };
}

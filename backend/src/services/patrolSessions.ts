import { Prisma } from '@prisma/client';
import { prisma } from '../lib/prisma';
import { ApiError } from '../lib/http';
import { connectionStatusOf, lastHeartbeatAt } from './vehicleState';
import { findVehicleView } from './vehicleView';
import { createSessionCommand } from './vehicleCommands';
import { databaseTime } from '../lib/databaseTime';
import { commandCreated, monitoringChanged } from '../realtime/events';
import { sessionInclude, sessionView } from './sessionView';
import { sessionWhere } from './sessionFilters';
// Evidence is deliberately excluded at the database query boundary.
const eventSelect = {
  event_id: true, session_id: true, track_id: true, confirmed_score: true,
  location_label: true, confirmed_at: true, operator_decision: true,
  decided_by_operator_id: true, decided_at: true, outcome: true,
  closed_at: true, created_at: true, updated_at: true,
} as const;

export async function startSession(vehicleId: string, routeId: string, operatorId: string) {
  const result = await prisma.$transaction(async tx => {
    // Serialize starts for the same vehicle, including the absence of a session.
    await tx.$queryRaw`SELECT patrol_vehicle_id FROM patrol_vehicles WHERE patrol_vehicle_id = ${vehicleId}::uuid FOR UPDATE`;
    const vehicle = await tx.patrol_vehicles.findUnique({ where: { patrol_vehicle_id: vehicleId } });
    const route = await tx.patrol_routes.findUnique({ where: { route_id: routeId } });
    if (!vehicle || !route || !route.is_active) throw new ApiError('RESOURCE_NOT_FOUND');
    if (await tx.patrol_sessions.findFirst({ where: { patrol_vehicle_id: vehicleId, session_status: { in: ['CREATED', 'RUNNING'] } } })) {
      throw new ApiError('ACTIVE_SESSION_EXISTS');
    }
    if (connectionStatusOf(lastHeartbeatAt(vehicle.vehicle_code) ?? vehicle.last_heartbeat_at) === 'OFFLINE') {
      throw new ApiError('VEHICLE_OFFLINE');
    }
    const session = await tx.patrol_sessions.create({ data: {
      patrol_vehicle_id: vehicleId, route_id: routeId, operator_id: operatorId,
    }, include: sessionInclude });
    const command = await tx.vehicle_commands.create({ data: { session_id: session.session_id, command_type: 'START_PATROL' } });
    return { session: sessionView(session), command };
  });
  monitoringChanged('session.updated', result.session);
  monitoringChanged('command.updated', result.command);
  commandCreated(result.command.command_id);
  return result;
}

export async function stopSession(id: string, force: boolean) {
  const result = await prisma.$transaction(async tx => {
    await tx.$queryRaw`SELECT session_id FROM patrol_sessions WHERE session_id = ${id}::uuid FOR UPDATE`;
    const session = await tx.patrol_sessions.findUnique({ where: { session_id: id }, include: sessionInclude });
    if (!session) throw new ApiError('RESOURCE_NOT_FOUND');
    if (!['CREATED', 'RUNNING'].includes(session.session_status)) throw new ApiError('INVALID_STATE');
    if (session.session_status === 'RUNNING' && !force) {
      if (await tx.vehicle_commands.findFirst({ where: { session_id: id, command_type: 'STOP_PATROLLING', command_status: 'PENDING' } })) {
        throw new ApiError('INVALID_STATE');
      }
      const command = await createSessionCommand(tx, id, 'STOP_PATROLLING');
      return { session: sessionView(session), command };
    }
    const cancelled = session.session_status === 'CREATED';
    const now = await databaseTime(tx);
    await tx.vehicle_commands.updateMany({ where: { session_id: id, command_status: 'PENDING' }, data: {
      command_status: 'FAILED', failed_at: now, failure_reason: cancelled ? 'CANCELLED' : 'FORCE_STOPPED_BY_OPERATOR',
    } });
    await tx.anomaly_events.updateMany({ where: { session_id: id, closed_at: null }, data: { outcome: 'UNRESOLVED', closed_at: now } });
    const updated = await tx.patrol_sessions.update({ where: { session_id: id }, data: {
      session_status: cancelled ? 'CANCELLED' : 'FAILED', ended_at: now,
      end_reason: cancelled ? 'CANCELLED_BY_OPERATOR' : 'FORCE_STOPPED_BY_OPERATOR',
    }, include: sessionInclude });
    return { session: sessionView(updated), command: null };
  });
  monitoringChanged('session.updated', result.session);
  if (result.command) {
    monitoringChanged('command.updated', result.command);
    commandCreated(result.command.command_id);
  }
  return result;
}

export async function listSessions(page: number, size: number, filter: Parameters<typeof sessionWhere>[0] = {}) {
  const where = sessionWhere(filter);
  const [rows, total] = await prisma.$transaction([
    prisma.patrol_sessions.findMany({ where, include: sessionInclude, orderBy: [{ created_at: 'desc' }, { session_id: 'desc' }], skip: page * size, take: size }),
    prisma.patrol_sessions.count({ where }),
  ], { isolationLevel: Prisma.TransactionIsolationLevel.RepeatableRead });
  return { rows: rows.map(sessionView), total };
}

export async function sessionDetail(id: string) {
  return prisma.$transaction(async tx => {
    const session = await tx.patrol_sessions.findUnique({ where: { session_id: id }, include: sessionInclude });
    if (!session) throw new ApiError('RESOURCE_NOT_FOUND');
    const events = await tx.anomaly_events.findMany({ where: { session_id: id }, select: eventSelect, orderBy: { confirmed_at: 'asc' } });
    const commands = await tx.vehicle_commands.findMany({ where: { session_id: id }, orderBy: { requested_at: 'asc' } });
    return { session: sessionView(session), events, commands };
  }, { isolationLevel: Prisma.TransactionIsolationLevel.RepeatableRead });
}

export async function activeSession() {
  const row = await prisma.patrol_sessions.findFirst({ where: { session_status: { in: ['CREATED', 'RUNNING'] } }, orderBy: { created_at: 'desc' } });
  if (!row) return null;
  const detail = await sessionDetail(row.session_id);
  if (!['CREATED', 'RUNNING'].includes(detail.session.session_status)) return null;
  return { session: detail.session, vehicle: await findVehicleView(row.patrol_vehicle_id),
    open_events: detail.events.filter(event => !event.closed_at),
    pending_commands: detail.commands.filter(command => command.command_status === 'PENDING') };
}

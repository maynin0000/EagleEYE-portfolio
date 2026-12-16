import { Prisma, type vehicle_commands } from '@prisma/client';
import { env } from '../config/env';
import { ApiError } from '../lib/http';
import { prisma } from '../lib/prisma';
import { databaseTime } from '../lib/databaseTime';
import { connectionStatusOf, lastHeartbeatAt } from './vehicleState';
import { commandCreated, monitoringChanged } from '../realtime/events';
import { sessionInclude, sessionView } from './sessionView';

export type CommandResult = { result: 'COMPLETED' | 'FAILED'; occurred_at: Date; reason?: string | null };

export async function commandDetail(id: string) {
  const command = await prisma.vehicle_commands.findUnique({ where: { command_id: id } });
  if (!command) throw new ApiError('RESOURCE_NOT_FOUND');
  return command;
}

export async function listCommands(sessionId: string | undefined, page: number, size: number) {
  const where = sessionId ? { session_id: sessionId } : {};
  const [rows, total] = await prisma.$transaction([
    prisma.vehicle_commands.findMany({ where, orderBy: [{ requested_at: 'desc' }, { command_id: 'desc' }], skip: page * size, take: size }),
    prisma.vehicle_commands.count({ where }),
  ], { isolationLevel: Prisma.TransactionIsolationLevel.RepeatableRead });
  return { rows, total };
}

// Session lock first everywhere: stop, retry, result and timeout cannot race or deadlock.
async function withLockedCommand<T>(id: string, action: (tx: Prisma.TransactionClient, command: vehicle_commands) => Promise<T>) {
  return prisma.$transaction(async tx => {
    const initial = await tx.vehicle_commands.findUnique({ where: { command_id: id } });
    if (!initial) throw new ApiError('RESOURCE_NOT_FOUND');
    await tx.$queryRaw`SELECT session_id FROM patrol_sessions WHERE session_id = ${initial.session_id}::uuid FOR UPDATE`;
    const command = await tx.vehicle_commands.findUniqueOrThrow({ where: { command_id: id } });
    return action(tx, command);
  });
}

async function applyResult(tx: Prisma.TransactionClient, command: vehicle_commands, result: CommandResult) {
  const completed = result.result === 'COMPLETED';
  const at = result.occurred_at;
  const updated = await tx.vehicle_commands.update({ where: { command_id: command.command_id }, data: {
    command_status: result.result, completed_at: completed ? at : null,
    failed_at: completed ? null : at, failure_reason: completed ? null : result.reason ?? null,
  } });
  if (command.command_type === 'START_PATROL') {
    await tx.patrol_sessions.update({ where: { session_id: command.session_id }, data: completed
      ? { session_status: 'RUNNING', started_at: at }
      : { session_status: 'FAILED', ended_at: at, end_reason: `START_FAILED: ${result.reason ?? 'UNKNOWN'}` } });
  } else if (command.command_type === 'STOP_PATROLLING' && completed) {
    await tx.patrol_sessions.update({ where: { session_id: command.session_id }, data: {
      session_status: 'COMPLETED', ended_at: at, end_reason: 'NORMAL',
    } });
    await tx.anomaly_events.updateMany({ where: { session_id: command.session_id, closed_at: null }, data: {
      outcome: 'UNRESOLVED', closed_at: at,
    } });
    // A late RETURN_TO_PATROL response must not resume work after a completed stop.
    await tx.vehicle_commands.updateMany({ where: { session_id: command.session_id, command_status: 'PENDING' }, data: {
      command_status: 'FAILED', failed_at: at, failure_reason: 'SESSION_ENDED',
    } });
  }
  // RETURN_TO_PATROL never changes the event; vehicle status belongs to vehicle.status_changed.
  return updated;
}

export async function reportCommandResult(id: string, result: CommandResult) {
  const updated = await withLockedCommand(id, async (tx, command) => {
    if (command.command_status === result.result) return command;
    if (command.command_status !== 'PENDING') throw new ApiError('INVALID_STATE');
    const session = await tx.patrol_sessions.findUniqueOrThrow({ where: { session_id: command.session_id } });
    const expected = command.command_type === 'START_PATROL' ? 'CREATED' : 'RUNNING';
    if (session.session_status !== expected) throw new ApiError('INVALID_STATE');
    const [valid] = await tx.$queryRaw<{ valid: boolean }[]>`SELECT
      ${result.occurred_at}::timestamptz >= requested_at AS valid
      FROM vehicle_commands WHERE command_id = ${id}::uuid`;
    if (!valid.valid || (session.started_at && result.occurred_at < session.started_at)) {
      throw new ApiError('VALIDATION_ERROR', '결과 시각은 명령 요청 및 순찰 시작 시각보다 빠를 수 없습니다.');
    }
    if (command.command_type === 'STOP_PATROLLING' && result.result === 'COMPLETED' &&
      await tx.anomaly_events.findFirst({ where: { session_id: command.session_id, closed_at: null, confirmed_at: { gt: result.occurred_at } } })) {
      throw new ApiError('VALIDATION_ERROR', '종료 시각은 열린 사건의 확정 시각보다 빠를 수 없습니다.');
    }
    return applyResult(tx, command, result);
  });
  monitoringChanged('command.updated', updated);
  const session = await prisma.patrol_sessions.findUnique({ where: { session_id: updated.session_id }, include: sessionInclude });
  if (session) monitoringChanged('session.updated', sessionView(session));
  return updated;
}

/** Caller must hold the session lock. WebSocket delivery is connected in Story 87. */
export async function createSessionCommand(tx: Prisma.TransactionClient, sessionId: string, type: string, eventId: string | null = null) {
  if (await tx.vehicle_commands.findFirst({ where: {
    session_id: sessionId, command_type: type, command_status: 'PENDING',
  } })) throw new ApiError('INVALID_STATE');
  const session = await tx.patrol_sessions.findUniqueOrThrow({ where: { session_id: sessionId }, include: { patrol_vehicles: true } });
  const vehicle = session.patrol_vehicles;
  const offline = connectionStatusOf(lastHeartbeatAt(vehicle.vehicle_code) ?? vehicle.last_heartbeat_at) === 'OFFLINE';
  const command = await tx.vehicle_commands.create({ data: { session_id: sessionId, event_id: eventId, command_type: type } });
  return offline ? applyResult(tx, command, { result: 'FAILED', occurred_at: await databaseTime(tx), reason: 'VEHICLE_OFFLINE' }) : command;
}

export async function retryCommand(id: string) {
  const retried = await withLockedCommand(id, async (tx, command) => {
    if (command.command_status !== 'FAILED' || command.command_type === 'START_PATROL') throw new ApiError('INVALID_STATE');
    const session = await tx.patrol_sessions.findUniqueOrThrow({ where: { session_id: command.session_id } });
    if (session.session_status !== 'RUNNING') throw new ApiError('INVALID_STATE');
    return createSessionCommand(tx, command.session_id, command.command_type, command.event_id);
  });
  monitoringChanged('command.updated', retried);
  commandCreated(retried.command_id);
  return retried;
}

/** Batched scan; a fixed cutoff and conditional recheck make overlapping workers safe. */
export async function sweepExpiredCommands(
  reason: 'TIMEOUT' | 'SERVER_RESTARTED' = 'TIMEOUT',
  now?: Date,
  sessionId?: string,
) {
  now ??= await databaseTime(prisma);
  const cutoff = now;
  const overdue = Object.entries(env.commandTimeoutSec).map(([command_type, seconds]) => ({
    command_type, requested_at: { lte: new Date(cutoff.getTime() - seconds * 1000) },
  }));
  let count = 0;
  for (;;) {
    const batch = await prisma.vehicle_commands.findMany({ where: {
      command_status: 'PENDING',
      ...(sessionId ? { session_id: sessionId } : {}),
      OR: overdue,
    },
      select: { command_id: true }, orderBy: { command_id: 'asc' }, take: 100 });
    if (!batch.length) return count;
    for (const { command_id } of batch) {
      await withLockedCommand(command_id, async (tx, command) => {
        if (command.command_status !== 'PENDING') return;
        const updated = await applyResult(tx, command, { result: 'FAILED', occurred_at: cutoff, reason });
        count++;
        return updated;
      });
      const updated = await prisma.vehicle_commands.findUnique({ where: { command_id } });
      if (updated?.command_status === 'FAILED' && updated.failure_reason === reason) {
        monitoringChanged('command.updated', updated);
        const session = await prisma.patrol_sessions.findUnique({ where: { session_id: updated.session_id }, include: sessionInclude });
        if (session) monitoringChanged('session.updated', sessionView(session));
      }
    }
  }
}

export async function startCommandTimeoutWorker() {
  await sweepExpiredCommands('SERVER_RESTARTED');
  let running: Promise<unknown> | undefined;
  const timer = setInterval(() => {
    if (running) return;
    running = sweepExpiredCommands().catch(error => console.error('[command-timeout]', error)).finally(() => { running = undefined; });
  }, 1000);
  timer.unref();
  return async () => { clearInterval(timer); await running; };
}

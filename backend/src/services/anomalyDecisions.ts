import { prisma } from '../lib/prisma';
import { ApiError } from '../lib/http';
import { databaseTime } from '../lib/databaseTime';
import { createSessionCommand } from './vehicleCommands';
import { commandCreated, monitoringChanged } from '../realtime/events';

export type AnomalyAction = 'DISPATCH' | 'WITHDRAW' | 'HANDOVER';

export async function decideAnomaly(id: string, action: AnomalyAction, operatorId: string) {
  const result = await prisma.$transaction(async tx => {
    const initial = await tx.anomaly_events.findUnique({ where: { event_id: id }, select: { session_id: true } });
    if (!initial) throw new ApiError('RESOURCE_NOT_FOUND');
    // Match the lock order used by registration, stop and command results.
    await tx.$queryRaw`SELECT session_id FROM patrol_sessions WHERE session_id = ${initial.session_id}::uuid FOR UPDATE`;
    const session = await tx.patrol_sessions.findUniqueOrThrow({ where: { session_id: initial.session_id } });
    const event = await tx.anomaly_events.findUniqueOrThrow({ where: { event_id: id } });
    if (session.session_status !== 'RUNNING' || event.closed_at !== null ||
      (action === 'DISPATCH' && event.operator_decision !== null) ||
      (action === 'HANDOVER' && event.operator_decision !== 'DISPATCH')) {
      throw new ApiError('INVALID_STATE');
    }
    const now = await databaseTime(tx);
    if (event.confirmed_at > now || (event.decided_at && event.decided_at > now)) {
      throw new ApiError('INVALID_STATE', '사건 시각이 현재 시각보다 늦습니다. 차량 시계를 확인하세요.');
    }
    const changed = await tx.anomaly_events.updateMany({ where: { event_id: id, closed_at: null,
      ...(action === 'DISPATCH' ? { operator_decision: null } : action === 'HANDOVER' ? { operator_decision: 'DISPATCH' } : {}) },
    data: action === 'HANDOVER' ? { outcome: 'HANDED_OVER', closed_at: now } : {
      operator_decision: action, decided_by_operator_id: operatorId, decided_at: now,
      ...(action === 'WITHDRAW' ? { outcome: 'WITHDRAWN', closed_at: now } : {}),
    } });
    if (changed.count !== 1) throw new ApiError('INVALID_STATE');
    const command = action === 'DISPATCH' ? null : await createSessionCommand(tx, event.session_id, 'RETURN_TO_PATROL', id);
    const { confirmation_evidence: _evidence, ...view } = await tx.anomaly_events.findUniqueOrThrow({ where: { event_id: id } });
    return { event: view, command };
  });
  monitoringChanged('anomaly.updated', result.event);
  if (result.command) {
    monitoringChanged('command.updated', result.command);
    commandCreated(result.command.command_id);
  }
  return result;
}

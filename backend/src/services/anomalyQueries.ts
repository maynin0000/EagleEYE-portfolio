import { Prisma } from '@prisma/client';
import { ApiError } from '../lib/http';
import { prisma } from '../lib/prisma';

// Fetch only the lightweight event fields; evidence never enters a list response.
const eventSelect = {
  event_id: true, session_id: true, track_id: true, confirmed_score: true,
  location_label: true, confirmed_at: true, operator_decision: true,
  decided_by_operator_id: true, decided_at: true, outcome: true,
  closed_at: true, created_at: true, updated_at: true,
} satisfies Prisma.anomaly_eventsSelect;

export async function listAnomalies(filter: { session_id?: string; status?: 'open' | 'closed' }, page: number, size: number) {
  const where: Prisma.anomaly_eventsWhereInput = {
    session_id: filter.session_id,
    ...(filter.status === 'open' ? { closed_at: null } : filter.status === 'closed' ? { closed_at: { not: null } } : {}),
  };
  const [rows, total] = await prisma.$transaction([
    prisma.anomaly_events.findMany({ where, select: eventSelect,
      orderBy: [{ confirmed_at: 'desc' }, { event_id: 'desc' }], skip: page * size, take: size }),
    prisma.anomaly_events.count({ where }),
  ], { isolationLevel: Prisma.TransactionIsolationLevel.RepeatableRead });
  return { rows, total };
}

export async function anomalyDetail(id: string) {
  const event = await prisma.anomaly_events.findUnique({ where: { event_id: id } });
  if (!event) throw new ApiError('RESOURCE_NOT_FOUND');
  return event;
}

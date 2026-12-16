import type { Prisma } from '@prisma/client';
import { z } from 'zod';

const day = z.string().regex(/^\d{4}-\d{2}-\d{2}$/).refine(value => {
  const at = new Date(`${value}T00:00:00Z`);
  return Number.isFinite(at.getTime()) && at.getUTCFullYear() > 0 && at.toISOString().slice(0, 10) === value;
}, '실제 달력 날짜를 YYYY-MM-DD 형식으로 입력하세요.');

export const sessionFilters = z.object({
  operator_name: z.string().trim().max(50).optional(),
  route_query: z.string().trim().max(100).optional(),
  start_date: day.optional(),
  end_date: day.optional(),
  has_events: z.enum(['true', 'false']).optional(),
  session_status: z.enum(['CREATED', 'RUNNING', 'COMPLETED', 'CANCELLED', 'FAILED']).optional(),
}).refine(value => !value.start_date || !value.end_date || value.start_date <= value.end_date, {
  path: ['end_date'], message: '검색 종료일은 시작일보다 빠를 수 없습니다.',
});

type SessionFilters = z.infer<typeof sessionFilters>;

// Prisma contains uses LIKE/ILIKE; user text must not become a wildcard pattern.
const literal = (value: string) => value.replace(/[\\%_]/g, '\\$&');

export function sessionWhere(filter: SessionFilters): Prisma.patrol_sessionsWhereInput {
  const where: Prisma.patrol_sessionsWhereInput = {};
  if (filter.operator_name) {
    where.operators = { operator_name: { contains: literal(filter.operator_name), mode: 'insensitive' } };
  }
  if (filter.route_query) {
    const contains = { contains: literal(filter.route_query), mode: 'insensitive' } as const;
    where.patrol_routes = { OR: [{ route_name: contains }, { route_code: contains }] };
  }
  if (filter.session_status) where.session_status = filter.session_status;
  if (filter.has_events) {
    where.anomaly_events = filter.has_events === 'true' ? { some: {} } : { none: {} };
  }
  if (filter.start_date || filter.end_date) {
    // Same effective timestamp as session_title: started_at, otherwise created_at.
    const range = {
      ...(filter.start_date ? { gte: new Date(`${filter.start_date}T00:00:00+09:00`) } : {}),
      ...(filter.end_date ? { lt: new Date(Date.parse(`${filter.end_date}T00:00:00+09:00`) + 24 * 60 * 60 * 1000) } : {}),
    };
    where.OR = [{ started_at: range }, { started_at: null, created_at: range }];
  }
  return where;
}

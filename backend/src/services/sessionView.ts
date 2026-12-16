import type { Prisma } from '@prisma/client';

// Read only display fields from related rows, never operator credentials.
export const sessionInclude = {
  patrol_routes: { select: { route_code: true, route_name: true } },
  operators: { select: { operator_name: true } },
  patrol_vehicles: { select: { vehicle_code: true, vehicle_name: true } },
  _count: { select: { anomaly_events: true } },
} as const satisfies Prisma.patrol_sessionsInclude;

type Session = Prisma.patrol_sessionsGetPayload<{ include: typeof sessionInclude }>;

export function sessionView({ patrol_routes, operators, patrol_vehicles, _count, ...session }: Session) {
  // KST has no daylight saving time. Unstarted/cancelled sessions use request time.
  const at = session.started_at ?? session.created_at;
  const date = new Date(at.getTime() + 9 * 60 * 60 * 1000).toISOString().slice(0, 10);
  return {
    ...session,
    ...patrol_routes,
    ...operators,
    ...patrol_vehicles,
    session_title: `${date}_${patrol_routes.route_name} 순찰 일지`,
    event_count: _count.anomaly_events,
  };
}

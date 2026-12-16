/**
 * 순찰 루트 조회 API — api명세서_정리.md §4.3
 *   GET /api/v1/patrol-routes
 *
 * is_active = true 인 루트만 route_code 순으로 내려준다.
 * 관제 지도용 좌표와 예상 정보는 있을 때만 제공한다. 주행 경로는 로직 서버가 route_code로 선택한다.
 */

import { Router, type Request, type Response } from 'express';
import { prisma } from '../lib/prisma';
import { ok, wrap } from '../lib/http';
import { requireOperator } from '../middleware/auth';

export const patrolRouteRouter = Router();

patrolRouteRouter.use(requireOperator);

patrolRouteRouter.get(
  '/',
  wrap(async (_req: Request, res: Response) => {
    const routes = await prisma.patrol_routes.findMany({
      where: { is_active: true },
      orderBy: { route_code: 'asc' },
      select: {
        route_id: true, route_code: true, route_name: true,
        estimated_duration_minutes: true, estimated_distance_meters: true,
        patrol_areas: true, preview_map_name: true, preview_points: true,
      },
    });
    ok(res, routes);
  }),
);

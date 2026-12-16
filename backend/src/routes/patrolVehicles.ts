/**
 * 순찰차 조회 API — api명세서_정리.md §4.2
 *   GET /api/v1/patrol-vehicles
 *   GET /api/v1/patrol-vehicles/{patrol_vehicle_id}
 *
 * 등록·수정 API는 MVP에 두지 않는다. 차량은 초기 데이터로 넣는다.
 */

import { Router, type Request, type Response } from 'express';
import { z } from 'zod';
import { ApiError, ok, wrap } from '../lib/http';
import { requireOperator } from '../middleware/auth';
import { findVehicleView, listVehicleViews } from '../services/vehicleView';

export const patrolVehicleRouter = Router();

patrolVehicleRouter.use(requireOperator);

patrolVehicleRouter.get(
  '/',
  wrap(async (_req: Request, res: Response) => {
    ok(res, await listVehicleViews());
  }),
);

patrolVehicleRouter.get(
  '/:patrolVehicleId',
  wrap(async (req: Request, res: Response) => {
    const id = z.string().uuid().safeParse(req.params.patrolVehicleId);
    if (!id.success) {
      throw new ApiError('RESOURCE_NOT_FOUND', '순찰차를 찾을 수 없습니다.');
    }
    const view = await findVehicleView(id.data);
    if (!view) {
      throw new ApiError('RESOURCE_NOT_FOUND', '순찰차를 찾을 수 없습니다.');
    }
    ok(res, view);
  }),
);

import { Router } from 'express';
import { z } from 'zod';
import { ApiError, ok, wrap } from '../lib/http';
import { requireOperator } from '../middleware/auth';
import { applyVehicleStatus, connectMock, disconnectMock, mockAnomaly, mockResult, mockState, mockTargets } from '../services/mock';

export const mockRouter = Router();
mockRouter.use(requireOperator);
const vehicleBody = z.object({ vehicle_code: z.string().min(1).max(50).default('PV_001') }).strict();
function parse<T extends z.ZodTypeAny>(schema: T, value: unknown): z.output<T> {
  const result = schema.safeParse(value);
  if (!result.success) throw new ApiError('VALIDATION_ERROR', undefined, result.error.issues);
  return result.data;
}
for (const [path, handler] of [
  ['/vehicle/connect', connectMock], ['/vehicle/disconnect', disconnectMock],
  ['/targets/start', (code: string) => mockTargets(code, true)], ['/targets/stop', (code: string) => mockTargets(code, false)],
] as const) mockRouter.post(path, wrap(async (req, res) => {
  const body = parse(vehicleBody, req.body ?? {});
  ok(res, await handler(body.vehicle_code));
}));
// Temporary polling surface for FE while the real-time transport is undecided.
mockRouter.get('/state', wrap(async (req, res) => {
  const body = parse(vehicleBody, req.query);
  ok(res, await mockState(body.vehicle_code));
}));
mockRouter.post('/anomaly-events', wrap(async (req, res) => {
  const body = parse(z.record(z.unknown()), req.body);
  const result = await mockAnomaly(body);
  ok(res, result.event, result.created ? 201 : 200);
}));
for (const action of ['complete', 'fail'] as const) mockRouter.post(`/vehicle-commands/:commandId/${action}`, wrap(async (req, res) => {
  if (!z.string().uuid().safeParse(req.params.commandId).success) throw new ApiError('RESOURCE_NOT_FOUND');
  parse(z.object({}).strict(), req.body ?? {});
  ok(res, await mockResult(req.params.commandId, action === 'complete'));
}));
const statusBody = vehicleBody.extend({ operating_status: z.enum(['IDLE', 'PATROLLING', 'TRACKING', 'RETURNING', 'ERROR']),
  reason: z.string().optional(), target_track_id: z.string().min(1).max(100).nullable().default(null),
}).superRefine((body, ctx) => {
  if (body.operating_status === 'TRACKING' && !body.target_track_id ||
    ['IDLE', 'PATROLLING'].includes(body.operating_status) && body.target_track_id !== null) {
    ctx.addIssue({ code: 'custom', message: '차량 상태와 추적 대상이 일치하지 않습니다.' });
  }
});
mockRouter.post('/vehicle/status', wrap(async (req, res) => {
  const body = parse(statusBody, req.body);
  ok(res, await applyVehicleStatus(body.vehicle_code, body.operating_status, body.target_track_id));
}));

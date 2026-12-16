import { Router } from 'express';
import { z } from 'zod';
import { ApiError, ok, okList, parsePaging, wrap } from '../lib/http';
import { currentOperator, requireOperator } from '../middleware/auth';
import { activeSession, listSessions, sessionDetail, startSession, stopSession } from '../services/patrolSessions';
import { sessionFilters } from '../services/sessionFilters';

export const patrolSessionRouter = Router();
patrolSessionRouter.use(requireOperator);
const startBody = z.object({ patrol_vehicle_id: z.string().uuid(), route_id: z.string().uuid() }).strict();
const stopBody = z.object({ force: z.boolean().default(false) }).strict();
function sessionId(value: string) {
  if (!z.string().uuid().safeParse(value).success) throw new ApiError('RESOURCE_NOT_FOUND');
  return value;
}
patrolSessionRouter.post('/', wrap(async (req, res) => {
  const body = startBody.safeParse(req.body);
  if (!body.success) throw new ApiError('VALIDATION_ERROR', undefined, body.error.issues);
  ok(res, await startSession(body.data.patrol_vehicle_id, body.data.route_id, currentOperator(req).operator_id), 201);
}));
patrolSessionRouter.get('/active', wrap(async (_req, res) => { ok(res, await activeSession()); }));
patrolSessionRouter.get('/', wrap(async (req, res) => {
  const { page, size } = parsePaging(req.query);
  const filters = sessionFilters.safeParse(req.query);
  if (!filters.success) throw new ApiError('VALIDATION_ERROR', undefined, filters.error.issues);
  const result = await listSessions(page, size, filters.data);
  okList(res, result.rows, { page, size, total: result.total });
}));
patrolSessionRouter.get('/:sessionId', wrap(async (req, res) => { ok(res, await sessionDetail(sessionId(req.params.sessionId))); }));
patrolSessionRouter.post('/:sessionId/stop', wrap(async (req, res) => {
  const body = stopBody.safeParse(req.body ?? {});
  if (!body.success) throw new ApiError('VALIDATION_ERROR', undefined, body.error.issues);
  ok(res, await stopSession(sessionId(req.params.sessionId), body.data.force));
}));

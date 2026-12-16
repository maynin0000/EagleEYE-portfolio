import { Router } from 'express';
import { z } from 'zod';
import { ApiError, ok, okList, parsePaging, wrap } from '../lib/http';
import { requireOperator } from '../middleware/auth';
import { anomalyDetail, listAnomalies } from '../services/anomalyQueries';

export const anomalyQueryRouter = Router();
anomalyQueryRouter.use(requireOperator);
const filters = z.object({ session_id: z.string().uuid().optional(), status: z.enum(['open', 'closed']).optional() });
anomalyQueryRouter.get('/', wrap(async (req, res) => {
  const filter = filters.safeParse(req.query);
  if (!filter.success) throw new ApiError('VALIDATION_ERROR', undefined, filter.error.issues);
  const { page, size } = parsePaging(req.query);
  const result = await listAnomalies(filter.data, page, size);
  okList(res, result.rows, { page, size, total: result.total });
}));
anomalyQueryRouter.get('/:eventId', wrap(async (req, res) => {
  if (!z.string().uuid().safeParse(req.params.eventId).success) throw new ApiError('RESOURCE_NOT_FOUND');
  ok(res, await anomalyDetail(req.params.eventId));
}));

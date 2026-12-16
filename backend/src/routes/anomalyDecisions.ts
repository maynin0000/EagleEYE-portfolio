import { Router } from 'express';
import { z } from 'zod';
import { ApiError, ok, wrap } from '../lib/http';
import { currentOperator, requireOperator } from '../middleware/auth';
import { decideAnomaly } from '../services/anomalyDecisions';

export const anomalyDecisionRouter = Router();
anomalyDecisionRouter.use(requireOperator);
const decisionBody = z.object({ decision: z.enum(['WITHDRAW', 'DISPATCH']) }).strict();
function eventId(value: string) {
  if (!z.string().uuid().safeParse(value).success) throw new ApiError('RESOURCE_NOT_FOUND');
  return value;
}
anomalyDecisionRouter.post('/:eventId/decision', wrap(async (req, res) => {
  const body = decisionBody.safeParse(req.body);
  if (!body.success) throw new ApiError('VALIDATION_ERROR', undefined, body.error.issues);
  ok(res, await decideAnomaly(eventId(req.params.eventId), body.data.decision, currentOperator(req).operator_id));
}));
anomalyDecisionRouter.post('/:eventId/handover', wrap(async (req, res) => {
  if (!z.object({}).strict().safeParse(req.body ?? {}).success) throw new ApiError('VALIDATION_ERROR');
  ok(res, await decideAnomaly(eventId(req.params.eventId), 'HANDOVER', currentOperator(req).operator_id));
}));

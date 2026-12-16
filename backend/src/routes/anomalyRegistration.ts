import { Router } from 'express';
import { ApiError, ok, wrap } from '../lib/http';
import { requireInternal } from '../middleware/auth';
import { registerAnomaly, registrationBody } from '../services/anomalyEvents';

export const anomalyRegistrationRouter = Router();
anomalyRegistrationRouter.use(requireInternal);
anomalyRegistrationRouter.post('/', wrap(async (req, res) => {
  const input = registrationBody.safeParse(req.body);
  if (!input.success) throw new ApiError('VALIDATION_ERROR', undefined, input.error.issues);
  const result = await registerAnomaly(input.data);
  ok(res, result.event, result.created ? 201 : 200);
}));

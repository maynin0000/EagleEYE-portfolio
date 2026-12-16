import { Router } from 'express';
import { z } from 'zod';
import { ApiError, ok, okList, parsePaging, wrap } from '../lib/http';
import { requireInternal, requireOperator } from '../middleware/auth';
import { commandDetail, listCommands, reportCommandResult, retryCommand } from '../services/vehicleCommands';

export const vehicleCommandRouter = Router();
export const commandResultRouter = Router();
vehicleCommandRouter.use(requireOperator);
commandResultRouter.use(requireInternal);

function commandId(value: string) {
  if (!z.string().uuid().safeParse(value).success) throw new ApiError('RESOURCE_NOT_FOUND');
  return value;
}
vehicleCommandRouter.get('/', wrap(async (req, res) => {
  const filter = z.string().uuid().optional().safeParse(req.query.session_id);
  if (!filter.success) throw new ApiError('VALIDATION_ERROR');
  const { page, size } = parsePaging(req.query);
  const result = await listCommands(filter.data, page, size);
  okList(res, result.rows, { page, size, total: result.total });
}));
vehicleCommandRouter.get('/:commandId', wrap(async (req, res) => { ok(res, await commandDetail(commandId(req.params.commandId))); }));
vehicleCommandRouter.post('/:commandId/retry', wrap(async (req, res) => {
  if (!z.object({}).strict().safeParse(req.body ?? {}).success) throw new ApiError('VALIDATION_ERROR');
  ok(res, await retryCommand(commandId(req.params.commandId)), 201);
}));

const resultBody = z.object({
  result: z.enum(['COMPLETED', 'FAILED']),
  occurred_at: z.string().datetime({ offset: true }).transform(value => new Date(value)),
  reason: z.string().nullable().optional(),
}).strict();
commandResultRouter.post('/:commandId/result', wrap(async (req, res) => {
  const body = resultBody.safeParse(req.body);
  if (!body.success) throw new ApiError('VALIDATION_ERROR', undefined, body.error.issues);
  ok(res, await reportCommandResult(commandId(req.params.commandId), body.data));
}));

import { Prisma } from '@prisma/client';
import { z } from 'zod';
import { EventEmitter } from 'node:events';
import { env } from '../config/env';
import { ApiError } from '../lib/http';
import { prisma } from '../lib/prisma';

// Story 87 subscribes after attaching the authenticated monitoring transport.
export const anomalyNotifications = new EventEmitter();
export const registrationBody = z.object({
  event_id: z.string().uuid(), vehicle_code: z.string().min(1).max(50),
  track_id: z.string().min(1).max(100), confirmed_score: z.number().finite().min(0).max(100),
  confirmed_at: z.string().datetime({ offset: true }),
  location_label: z.string().max(200).optional(), evidence: z.unknown().optional(),
}).strict();
type Registration = z.infer<typeof registrationBody>;
const evidenceSchema = z.object({
  summary: z.object({
    threshold: z.number().min(0).max(100), window_sec: z.number().int().positive(),
    observation_started_at: z.string().datetime({ offset: true }).optional(),
    above_sec: z.number().int().nonnegative(), above_ratio: z.number().min(0).max(1),
    required_ratio: z.number().min(0).max(1), primary_reason: z.string().min(1),
    reason_counts: z.record(z.number().int().nonnegative()), model_version: z.string().min(1),
  }).passthrough(),
  timeline: z.array(z.object({ t: z.number().int().nonnegative(), score: z.number().min(0).max(100),
    reason: z.string().min(1).optional() }).passthrough()).min(1),
}).passthrough();

function validateEvidence(input: Registration) {
  if (input.evidence === undefined) return;
  // PostgreSQL JSONB includes spaces between members; check its actual stored text size too.
  if (Buffer.byteLength(JSON.stringify(input.evidence), 'utf8') > env.evidenceMaxBytes) throw new ApiError('VALIDATION_ERROR', '근거는 64KB 이하여야 합니다.');
  const parsed = evidenceSchema.safeParse(input.evidence);
  if (!parsed.success) throw new ApiError('VALIDATION_ERROR', '근거 구조가 올바르지 않습니다.', parsed.error.issues);
  const { summary, timeline } = parsed.data;
  if (timeline.length !== summary.window_sec || timeline.some((sample, index) => sample.t !== index) ||
    timeline[timeline.length - 1].score !== input.confirmed_score || summary.above_sec > summary.window_sec ||
    Object.values(summary.reason_counts).some(value => value > summary.window_sec)) {
    throw new ApiError('VALIDATION_ERROR', '근거의 샘플 수·경과 초·최종 점수·집계 범위를 확인하세요.');
  }
  // Do not enforce the contradictory last-sample timestamp rule until the API contract is clarified.
}

function withoutEvidence<T extends { confirmation_evidence: unknown }>(event: T) {
  const { confirmation_evidence: _evidence, ...view } = event;
  return view;
}

export async function registerAnomaly(input: Registration) {
  const result = await prisma.$transaction(async tx => {
    // Global event identity lock also serializes identical IDs arriving from different vehicles.
    await tx.$queryRaw`SELECT pg_advisory_xact_lock(hashtextextended(${input.event_id.toLowerCase()}, 0))::text`;
    const vehicle = await tx.patrol_vehicles.findUnique({ where: { vehicle_code: input.vehicle_code } });
    const candidate = vehicle && await tx.patrol_sessions.findFirst({ where: { patrol_vehicle_id: vehicle.patrol_vehicle_id, session_status: 'RUNNING' } });
    if (!candidate) throw new ApiError('NO_ACTIVE_SESSION');
    await tx.$queryRaw`SELECT session_id FROM patrol_sessions WHERE session_id = ${candidate.session_id}::uuid FOR UPDATE`;
    const session = await tx.patrol_sessions.findUniqueOrThrow({ where: { session_id: candidate.session_id } });
    if (session.session_status !== 'RUNNING') throw new ApiError('NO_ACTIVE_SESSION');
    const previous = await tx.anomaly_events.findUnique({ where: { event_id: input.event_id } });
    if (previous) {
      if (previous.session_id !== session.session_id || previous.track_id !== input.track_id) throw new ApiError('EVENT_ID_CONFLICT');
      return { event: withoutEvidence(previous), created: false };
    }
    if (await tx.anomaly_events.findFirst({ where: { session_id: session.session_id, track_id: input.track_id, closed_at: null } })) {
      throw new ApiError('DUPLICATE_OPEN_EVENT');
    }
    validateEvidence(input);
    if (input.evidence !== undefined) {
      const [row] = await tx.$queryRaw<{ bytes: number }[]>`SELECT octet_length(${JSON.stringify(input.evidence)}::jsonb::text) AS bytes`;
      if (row.bytes > Math.min(env.evidenceMaxBytes, 65536)) throw new ApiError('VALIDATION_ERROR', '저장할 근거가 64KB를 초과합니다.');
    }
    const event = await tx.anomaly_events.create({ data: {
      event_id: input.event_id, session_id: session.session_id, track_id: input.track_id,
      confirmed_score: input.confirmed_score, confirmed_at: new Date(input.confirmed_at), location_label: input.location_label,
      confirmation_evidence: input.evidence === undefined ? Prisma.DbNull : input.evidence as Prisma.InputJsonValue,
    } });
    return { event: withoutEvidence(event), created: true };
  });
  if (result.created) {
    // Subscribers cannot turn a committed write into a failed HTTP response.
    for (const listener of anomalyNotifications.listeners('anomaly.confirmed')) {
      try { await listener(result.event); } catch (error) { console.error('[anomaly.confirmed]', error); }
    }
  }
  return result;
}

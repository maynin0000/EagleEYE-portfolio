import { z } from 'zod';

const isoDate = z.string().datetime({ offset: true });
const vehicleCode = z.string().trim().min(1).max(50);
const operatingStatus = z.enum(['IDLE', 'PATROLLING', 'TRACKING', 'RETURNING', 'ERROR']);

export const authMessage = z.object({
  type: z.literal('auth'),
  data: z.object({ access_token: z.string().min(1) }).strict(),
}).strict();

const envelope = {
  message_id: z.string().uuid(),
  sent_at: isoDate,
};

export const heartbeatMessage = z.object({
  type: z.literal('vehicle.heartbeat'),
  ...envelope,
  data: z.object({ vehicle_code: vehicleCode }).strict(),
}).strict();

export const telemetryMessage = z.object({
  type: z.literal('vehicle.telemetry'),
  ...envelope,
  data: z.object({
    vehicle_code: vehicleCode,
    operating_status: operatingStatus,
    target_track_id: z.string().min(1).max(100).nullable(),
    speed_kph: z.number().finite().nonnegative().nullable(),
    x: z.number().finite().nullable().optional(),
    y: z.number().finite().nullable().optional(),
    heading_rad: z.number().finite().nullable().optional(),
  }).strict(),
}).strict();

export const statusMessage = z.object({
  type: z.literal('vehicle.status_changed'),
  ...envelope,
  data: z.object({
    vehicle_code: vehicleCode,
    operating_status: operatingStatus,
    reason: z.enum(['COMMAND', 'AUTO_TRACKING', 'TARGET_LOST', 'SAFETY_STOP', 'ERROR']),
    target_track_id: z.string().min(1).max(100).nullable(),
    event_id: z.string().uuid().nullable(),
  }).strict().superRefine((data, ctx) => {
    if (data.operating_status === 'TRACKING' && !data.target_track_id) {
      ctx.addIssue({ code: 'custom', path: ['target_track_id'], message: 'TRACKING 상태에는 추적 대상이 필요합니다.' });
    }
  }),
}).strict();

const target = z.object({
  track_id: z.string().min(1).max(100),
  risk_score: z.number().finite().min(0).max(100),
  risk_level: z.enum(['LOW', 'MEDIUM', 'HIGH']),
  behavior: z.string().min(1).nullable().optional(),
  speed_kph: z.number().finite().nonnegative().nullable().optional(),
  bbox: z.tuple([z.number(), z.number(), z.number(), z.number()]).nullable().optional(),
}).strict();

export const targetsMessage = z.object({
  type: z.literal('target.risk_updated'),
  ...envelope,
  data: z.object({ vehicle_code: vehicleCode, targets: z.array(target) }).strict(),
}).strict();

export const vehicleMessage = z.discriminatedUnion('type', [
  heartbeatMessage,
  telemetryMessage,
  statusMessage,
  targetsMessage,
]);

export type VehicleMessage = z.infer<typeof vehicleMessage>;

export interface RealtimeEnvelope<T = unknown> {
  type: string;
  message_id: string;
  sent_at: string;
  data: T;
}

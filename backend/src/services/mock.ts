import { randomUUID } from 'node:crypto';
import { prisma } from '../lib/prisma';
import { databaseTime } from '../lib/databaseTime';
import { ApiError } from '../lib/http';
import { commandDetail, reportCommandResult } from './vehicleCommands';
import { registerAnomaly, registrationBody } from './anomalyEvents';
import { findVehicleViewByCode } from './vehicleView';
import { forgetVehicle, recordHeartbeat, recordTargets, recordTelemetry, targetsOf, telemetryOf } from './vehicleState';

type Simulation = { timer: ReturnType<typeof setInterval>; targets: boolean; tick: number };
const simulations = new Map<string, Simulation>();

async function vehicle(code: string) {
  const row = await prisma.patrol_vehicles.findUnique({ where: { vehicle_code: code } });
  if (!row) throw new ApiError('RESOURCE_NOT_FOUND');
  return row;
}

function tick(code: string, simulation: Simulation) {
  simulation.tick++;
  recordHeartbeat(code);
  const previous = telemetryOf(code)!;
  const moving = ['PATROLLING', 'TRACKING', 'RETURNING'].includes(previous.operating_status);
  recordTelemetry(code, { ...previous, x: (previous.x ?? 0) + (moving ? 2 : 0),
    speed_kph: moving ? 36 : 0, observed_at: new Date().toISOString() });
  if (simulation.targets) recordTargets(code, Array.from({ length: 4 }, (_, index) => {
    const score = 20 + ((simulation.tick * 3 + index * 19) % 75);
    return { track_id: `MOCK-${index + 1}`, risk_score: score,
      risk_level: score >= 70 ? 'HIGH' : score >= 40 ? 'MEDIUM' : 'LOW',
      behavior: score >= 70 ? 'LANE_WEAVING' : null, speed_kph: 28.8 + index * 3.6, bbox: null };
  }), new Date().toISOString());
}

export async function mockState(code: string) {
  await vehicle(code);
  return { vehicle: await findVehicleViewByCode(code), telemetry: telemetryOf(code), targets: targetsOf(code),
    connected: simulations.has(code), targets_running: simulations.get(code)?.targets ?? false };
}

export async function connectMock(code: string) {
  const row = await vehicle(code);
  if (!simulations.has(code)) {
    recordTelemetry(code, { operating_status: row.operating_status, target_track_id: null, speed_kph: 0,
      x: 0, y: 0, heading_rad: 0, observed_at: new Date().toISOString() });
    const simulation: Simulation = { timer: undefined as unknown as ReturnType<typeof setInterval>, targets: false, tick: 0 };
    simulation.timer = setInterval(() => tick(code, simulation), 2000);
    simulation.timer.unref();
    simulations.set(code, simulation);
    tick(code, simulation);
  }
  return mockState(code);
}

export async function disconnectMock(code: string) {
  await vehicle(code);
  const simulation = simulations.get(code);
  if (simulation) clearInterval(simulation.timer);
  simulations.delete(code);
  forgetVehicle(code);
  // Clear the DB fallback too so an explicit mock disconnect immediately reads OFFLINE.
  await prisma.patrol_vehicles.update({ where: { vehicle_code: code }, data: { last_heartbeat_at: null } });
  return mockState(code);
}

export async function mockTargets(code: string, enabled: boolean) {
  await vehicle(code);
  const simulation = simulations.get(code);
  if (!simulation) throw new ApiError('VEHICLE_OFFLINE');
  simulation.targets = enabled;
  if (enabled) tick(code, simulation);
  else recordTargets(code, [], new Date().toISOString());
  return mockState(code);
}

/** Shared vehicle-state write path; a future transport can call this after authentication. */
export async function applyVehicleStatus(code: string, status: string, target: string | null) {
  await vehicle(code);
  await prisma.patrol_vehicles.update({ where: { vehicle_code: code }, data: {
    operating_status: status, status_changed_at: await databaseTime(prisma),
  } });
  const previous = telemetryOf(code);
  recordTelemetry(code, { operating_status: status, target_track_id: target,
    speed_kph: ['IDLE', 'ERROR'].includes(status) ? 0 : previous?.speed_kph ?? 0,
    x: previous?.x ?? 0, y: previous?.y ?? 0, heading_rad: previous?.heading_rad ?? 0,
    observed_at: new Date().toISOString() });
  return mockState(code);
}

export async function mockResult(id: string, success: boolean) {
  const command = await commandDetail(id);
  return reportCommandResult(command.command_id, { result: success ? 'COMPLETED' : 'FAILED',
    occurred_at: await databaseTime(prisma), reason: success ? null : 'MOCK_FAILED' });
}

export async function mockAnomaly(body: Record<string, unknown>) {
  const input = { ...body, event_id: body.event_id ?? randomUUID() };
  const parsed = registrationBody.safeParse(input);
  if (!parsed.success) throw new ApiError('VALIDATION_ERROR', undefined, parsed.error.issues);
  const data = parsed.data;
  if (data.evidence === undefined) {
    const threshold = 70;
    const timeline = Array.from({ length: 180 }, (_, t) => ({ t, score: t === 179 ? data.confirmed_score : t < 60 ? 40 : 80,
      ...((t === 179 ? data.confirmed_score : t < 60 ? 40 : 80) >= threshold ? { reason: 'LANE_WEAVING' } : {}) }));
    const above = timeline.filter(sample => sample.score >= threshold).length;
    data.evidence = { summary: { threshold, window_sec: 180, above_sec: above, above_ratio: above / 180,
      required_ratio: 0.5, primary_reason: 'LANE_WEAVING', reason_counts: { LANE_WEAVING: above }, model_version: 'mock_v1' }, timeline };
  }
  return registerAnomaly(data);
}

export function stopMockTimers() {
  for (const [code, simulation] of simulations) { clearInterval(simulation.timer); forgetVehicle(code); }
  simulations.clear();
}

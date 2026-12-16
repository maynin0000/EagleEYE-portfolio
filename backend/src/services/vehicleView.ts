/**
 * API 응답에 쓰는 "순찰차 객체" 를 만든다 — api명세서_정리.md §4.2
 *
 * DB 컬럼 그대로가 아니라 세 가지를 더해서 내려준다.
 *   connection_status  메모리의 heartbeat 로 계산 (저장 안 함)
 *   active_session_id  CREATED/RUNNING 세션이 있으면 그 ID
 *   stream_url         서버 설정에서 읽음 (DB에 두지 않음)
 */

import type { patrol_vehicles } from '@prisma/client';
import { env } from '../config/env';
import { prisma } from '../lib/prisma';
import { connectionStatus, lastHeartbeatAt, type ConnectionStatus } from './vehicleState';

export interface VehicleView {
  patrol_vehicle_id: string;
  vehicle_code: string;
  vehicle_name: string;
  vehicle_model: string;
  operating_status: string;
  status_changed_at: string;
  connection_status: ConnectionStatus;
  last_heartbeat_at: string | null;
  active_session_id: string | null;
  stream_url: string | null;
}

function toView(
  v: patrol_vehicles,
  activeSessionId: string | null,
  now: Date,
): VehicleView {
  // heartbeat 의 원본은 메모리다. 서버가 막 재시작했으면 메모리가 비어 있으므로
  // DB에 남아 있는 마지막 값으로 대신 계산한다.
  const memoryHeartbeat = lastHeartbeatAt(v.vehicle_code);
  const heartbeat = memoryHeartbeat ?? v.last_heartbeat_at;

  return {
    patrol_vehicle_id: v.patrol_vehicle_id,
    vehicle_code: v.vehicle_code,
    vehicle_name: v.vehicle_name,
    vehicle_model: v.vehicle_model,
    operating_status: v.operating_status,
    status_changed_at: v.status_changed_at.toISOString(),
    connection_status: memoryHeartbeat
      ? connectionStatus(v.vehicle_code, now)
      : heartbeatToStatus(heartbeat, now),
    last_heartbeat_at: heartbeat ? heartbeat.toISOString() : null,
    active_session_id: activeSessionId,
    stream_url: env.streamUrls[v.vehicle_code] ?? null,
  };
}

function heartbeatToStatus(at: Date | null, now: Date): ConnectionStatus {
  if (!at) return 'OFFLINE';
  const sec = (now.getTime() - at.getTime()) / 1000;
  if (sec <= env.heartbeat.degradedSec) return 'ONLINE';
  if (sec <= env.heartbeat.offlineSec) return 'DEGRADED';
  return 'OFFLINE';
}

/** 진행 중(CREATED/RUNNING) 세션을 차량별로 한 번에 찾는다. */
async function activeSessionIdsByVehicle(vehicleIds: string[]): Promise<Map<string, string>> {
  if (vehicleIds.length === 0) return new Map();
  const rows = await prisma.patrol_sessions.findMany({
    where: {
      patrol_vehicle_id: { in: vehicleIds },
      session_status: { in: ['CREATED', 'RUNNING'] },
    },
    select: { session_id: true, patrol_vehicle_id: true },
  });
  return new Map(rows.map((r) => [r.patrol_vehicle_id, r.session_id]));
}

export async function listVehicleViews(now = new Date()): Promise<VehicleView[]> {
  const vehicles = await prisma.patrol_vehicles.findMany({ orderBy: { vehicle_code: 'asc' } });
  const active = await activeSessionIdsByVehicle(vehicles.map((v) => v.patrol_vehicle_id));
  return vehicles.map((v) => toView(v, active.get(v.patrol_vehicle_id) ?? null, now));
}

export async function findVehicleView(
  patrolVehicleId: string,
  now = new Date(),
): Promise<VehicleView | null> {
  const v = await prisma.patrol_vehicles.findUnique({
    where: { patrol_vehicle_id: patrolVehicleId },
  });
  if (!v) return null;
  const active = await activeSessionIdsByVehicle([v.patrol_vehicle_id]);
  return toView(v, active.get(v.patrol_vehicle_id) ?? null, now);
}

export async function findVehicleViewByCode(
  vehicleCode: string,
  now = new Date(),
): Promise<VehicleView | null> {
  const v = await prisma.patrol_vehicles.findUnique({ where: { vehicle_code: vehicleCode } });
  if (!v) return null;
  const active = await activeSessionIdsByVehicle([v.patrol_vehicle_id]);
  return toView(v, active.get(v.patrol_vehicle_id) ?? null, now);
}

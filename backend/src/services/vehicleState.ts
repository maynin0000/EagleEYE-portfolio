/**
 * 순찰차의 "저장하지 않는" 실시간 상태를 서버 메모리에 들고 있는 곳.
 * api명세서_정리.md §7.3, §7.5
 *
 * 여기 있는 값은 DB에 쓰지 않는다. 새 값이 오면 이전 값은 사라진다.
 *   - 마지막 heartbeat 수신 시각  → 연결 상태 계산의 원본
 *   - 마지막 telemetry           → 화면 중계용
 *   - 마지막 target 점수 목록     → 화면 중계용
 *
 * 연결 상태는 컬럼으로 저장하지 않는다. 저장하면 순찰차 전원이 꺼졌을 때
 * 아무도 값을 바꿔 주지 않아 화면이 계속 ONLINE 이라고 거짓말한다.
 * 시각 차이로 매번 계산하면 시간이 흐르는 것만으로 OFFLINE 이 된다.
 */

import { env } from '../config/env';

export type ConnectionStatus = 'ONLINE' | 'DEGRADED' | 'OFFLINE';

export interface LiveTelemetry {
  operating_status: string;
  target_track_id: string | null;
  speed_kph: number | null;
  x: number | null;
  y: number | null;
  heading_rad: number | null;
  observed_at: string;
}

export interface LiveTarget {
  track_id: string;
  risk_score: number;
  risk_level: 'LOW' | 'MEDIUM' | 'HIGH';
  behavior: string | null;
  speed_kph: number | null;
  bbox: [number, number, number, number] | null;
}

interface VehicleLiveState {
  lastHeartbeatAt: Date | null;
  /** 마지막으로 화면에 알린 연결 상태. 바뀔 때만 DB 기록 + WS 알림을 한다. */
  lastNotifiedStatus: ConnectionStatus | null;
  telemetry: LiveTelemetry | null;
  targets: LiveTarget[];
  targetsObservedAt: string | null;
}

/** key = vehicle_code */
const states = new Map<string, VehicleLiveState>();

function slot(vehicleCode: string): VehicleLiveState {
  let s = states.get(vehicleCode);
  if (!s) {
    s = {
      lastHeartbeatAt: null,
      lastNotifiedStatus: null,
      telemetry: null,
      targets: [],
      targetsObservedAt: null,
    };
    states.set(vehicleCode, s);
  }
  return s;
}

// ---------------------------------------------------------------------------
// 연결 상태
// ---------------------------------------------------------------------------

/**
 * 마지막 heartbeat 와 현재 시각의 차이로 계산한다. 명세서 §7.3
 *   6초 이하        → ONLINE
 *   6초 초과 ~ 20초 → DEGRADED
 *   20초 초과, 기록 없음 → OFFLINE
 */
export function connectionStatusOf(lastHeartbeatAt: Date | null, now = new Date()): ConnectionStatus {
  if (!lastHeartbeatAt) return 'OFFLINE';
  const elapsedSec = (now.getTime() - lastHeartbeatAt.getTime()) / 1000;
  if (elapsedSec <= env.heartbeat.degradedSec) return 'ONLINE';
  if (elapsedSec <= env.heartbeat.offlineSec) return 'DEGRADED';
  return 'OFFLINE';
}

/** 메모리에 있는 값으로 계산한다. DB의 last_heartbeat_at 은 백업용이다. */
export function connectionStatus(vehicleCode: string, now = new Date()): ConnectionStatus {
  return connectionStatusOf(states.get(vehicleCode)?.lastHeartbeatAt ?? null, now);
}

export function lastHeartbeatAt(vehicleCode: string): Date | null {
  return states.get(vehicleCode)?.lastHeartbeatAt ?? null;
}

/**
 * heartbeat 수신. 연결 상태가 바뀌었으면 바뀐 상태를 돌려준다.
 * 호출한 쪽이 DB의 last_heartbeat_at 기록과 vehicle.connection_changed 전송을 맡는다.
 */
export function recordHeartbeat(vehicleCode: string, at = new Date()): ConnectionStatus | null {
  const s = slot(vehicleCode);
  const before = s.lastNotifiedStatus;
  s.lastHeartbeatAt = at;
  const after = connectionStatusOf(at, at); // 방금 받았으므로 ONLINE
  if (before !== after) {
    s.lastNotifiedStatus = after;
    return after;
  }
  return null;
}

/** 실제 연결이 닫혔을 때 즉시 OFFLINE 상태로 바꾼다. */
export function recordDisconnect(vehicleCode: string): ConnectionStatus | null {
  const s = slot(vehicleCode);
  s.lastHeartbeatAt = null;
  if (s.lastNotifiedStatus === 'OFFLINE') return null;
  s.lastNotifiedStatus = 'OFFLINE';
  return 'OFFLINE';
}

/**
 * 주기적으로 불러서 heartbeat 가 끊긴 차량을 찾는다.
 * 상태가 바뀐 차량만 돌려준다.
 */
export function sweepConnectionChanges(now = new Date()): Array<{
  vehicleCode: string;
  status: ConnectionStatus;
  lastHeartbeatAt: Date | null;
}> {
  const changed: Array<{ vehicleCode: string; status: ConnectionStatus; lastHeartbeatAt: Date | null }> = [];
  for (const [vehicleCode, s] of states) {
    const status = connectionStatusOf(s.lastHeartbeatAt, now);
    if (s.lastNotifiedStatus !== status) {
      s.lastNotifiedStatus = status;
      changed.push({ vehicleCode, status, lastHeartbeatAt: s.lastHeartbeatAt });
    }
  }
  return changed;
}

// ---------------------------------------------------------------------------
// 텔레메트리 · 주변 차량 점수 (최신값 하나만)
// ---------------------------------------------------------------------------

export function recordTelemetry(vehicleCode: string, t: LiveTelemetry): void {
  slot(vehicleCode).telemetry = t;
}

export function telemetryOf(vehicleCode: string): LiveTelemetry | null {
  return states.get(vehicleCode)?.telemetry ?? null;
}

export function recordTargets(vehicleCode: string, targets: LiveTarget[], observedAt: string): void {
  const s = slot(vehicleCode);
  s.targets = targets;
  s.targetsObservedAt = observedAt;
}

export function targetsOf(vehicleCode: string): LiveTarget[] {
  return states.get(vehicleCode)?.targets ?? [];
}

/** 개발용 mock 이 차량을 끊은 것처럼 만들 때 쓴다. */
export function forgetVehicle(vehicleCode: string): void {
  states.delete(vehicleCode);
}

/** 테스트에서 상태를 비운다. */
export function resetAll(): void {
  states.clear();
}

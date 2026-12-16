export type PatrolSessionStatus = 'CREATED' | 'RUNNING' | 'COMPLETED' | 'CANCELLED' | 'FAILED'

export interface PatrolSessionSummary {
  session_id: string
  patrol_vehicle_id: string
  route_id: string
  operator_id: string
  operator_name?: string
  session_status: PatrolSessionStatus
  route_code: string
  route_name: string
  /** 상암 로컬 좌표계의 실제 순찰 경로. 지도 원본은 프론트 정적 자산으로 고정한다. */
  route_points?: [number, number][]
  started_at: string | null
  ended_at?: string | null
  end_reason?: string | null
  created_at?: string
  updated_at?: string
}

export interface PatrolVehicleSummary {
  patrol_vehicle_id: string
  vehicle_code: string
  vehicle_name: string
  connection_status: VehicleConnectionStatus
  vehicle_model?: string
  operating_status?: string
  stream_url?: string | null
  last_heartbeat_at?: string | null
}

export interface MonitoringTarget {
  vehicle_code: string
  track_id: string
  risk_score: number
  risk_level: 'LOW' | 'MEDIUM' | 'HIGH'
  behavior?: string | null
  speed_kph?: number | null
  bbox?: [number, number, number, number] | null
}

export interface AnomalyEventSummary {
  event_id: string
  session_id: string
  track_id: string
  confirmed_score: number
  confirmed_at: string
  location_label?: string | null
  operator_decision?: string | null
  outcome?: string | null
  closed_at?: string | null
}

export interface AnomalyEvidenceSample {
  t: number
  score: number
  reason?: string | null
}

export interface AnomalyEvidence {
  summary?: {
    threshold?: number
    window_sec?: number
    above_sec?: number
    above_ratio?: number
    required_ratio?: number
    primary_reason?: string | null
    model_version?: string | null
  }
  timeline?: AnomalyEvidenceSample[]
}

export interface AnomalyEventDetail extends AnomalyEventSummary {
  decided_by_operator_id?: string | null
  decided_at?: string | null
  created_at?: string
  updated_at?: string
  confirmation_evidence?: AnomalyEvidence | null
}

export interface AnomalyDecisionResult {
  event: AnomalyEventDetail
  command: VehicleCommand | null
}

export interface MonitoringTelemetry {
  vehicle_code: string
  operating_status: string
  target_track_id: string | null
  speed_kph: number | null
  x?: number | null
  y?: number | null
  heading_rad?: number | null
  connection_status?: VehicleConnectionStatus
}

export interface VehicleCommand {
  command_id: string
  session_id: string
  event_id?: string | null
  command_type: string
  command_status: string
  failure_reason?: string | null
  requested_at?: string
  completed_at?: string | null
  failed_at?: string | null
}

export interface PatrolSessionHistoryItem extends PatrolSessionSummary {
  vehicle_code?: string
  vehicle_name?: string
  event_count: number
}

export interface PatrolSessionDetail {
  session: PatrolSessionSummary
  events: AnomalyEventSummary[]
  commands: VehicleCommand[]
}

export interface PaginatedResult<T> {
  items: T[]
  page: number
  size: number
  total: number
}

export interface MonitoringSnapshot {
  vehicles: PatrolVehicle[]
  active_session: PatrolSessionSummary | null
  open_events: AnomalyEventSummary[]
  pending_commands: VehicleCommand[]
  targets: MonitoringTarget[]
}

export interface RealtimeEnvelope<T = unknown> {
  type: string
  message_id: string
  sent_at: string
  data: T
}

export interface ActivePatrol {
  session: PatrolSessionSummary
  vehicle: PatrolVehicleSummary
  open_events: AnomalyEventSummary[]
  pending_commands: VehicleCommand[]
}

export interface PatrolRoute {
  route_id: string
  route_code: string
  route_name: string
  estimated_duration_minutes?: number | null
  estimated_distance_meters?: number | null
  patrol_areas?: string[]
  preview_map_name?: string | null
  preview_points?: [number, number][] | null
}

export type VehicleConnectionStatus = 'ONLINE' | 'DEGRADED' | 'OFFLINE'

export interface PatrolVehicle {
  patrol_vehicle_id: string
  vehicle_code: string
  vehicle_name: string
  vehicle_model: string
  operating_status: string
  status_changed_at: string
  connection_status: VehicleConnectionStatus
  last_heartbeat_at: string | null
  active_session_id: string | null
  stream_url: string | null
}

export interface PatrolStartResult {
  session: PatrolSessionSummary
  command: { command_id: string; command_status: string }
}

export interface PatrolStopResult {
  session: PatrolSessionSummary
  command: VehicleCommand | null
}

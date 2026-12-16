/** EagleEYE MVP DB 행 타입 — erd(sql).sql의 13개 테이블과 동기화 */

export type UUID = string;
export type DateTime = string;
export type JsonObject = Record<string, unknown>;

export type OperatorRole = "OPERATOR" | "ADMIN";
export type VehicleOperatingStatus = "IDLE" | "PATROLLING" | "TRACKING" | "RETURNING" | "STOPPED" | "ERROR";
export type PatrolSessionStatus = "CREATED" | "RUNNING" | "COMPLETED" | "CANCELLED" | "FAILED";
export type DetectionStatus = "SUSPECTED" | "CONFIRMED";
export type CaseStatus = "OPEN" | "CLOSED" | "DISMISSED" | "ABORTED";
export type FeatureSource = "AI" | "RULE" | "FUSION";
export type OperatorDecisionType =
  | "START_PATROL"
  | "REQUEST_DISPATCH"
  | "DO_NOT_DISPATCH"
  | "STOP_TRACKING"
  | "RETURN_TO_PATROL"
  | "CHANGE_ROUTE"
  | "CLOSE_EVENT";
export type CommandSource = "OPERATOR" | "AI" | "SYSTEM";
export type VehicleCommandType =
  | "START_PATROL"
  | "START_TRACKING"
  | "STOP_TRACKING"
  | "RETURN_TO_PATROL"
  | "CHANGE_ROUTE"
  | "EMERGENCY_STOP";
export type CommandStatus = "PENDING" | "SENT" | "ACKNOWLEDGED" | "EXECUTING" | "COMPLETED" | "FAILED" | "CANCELLED";
export type DispatchStatus = "REQUESTED" | "ASSIGNED" | "EN_ROUTE" | "ARRIVED" | "HANDED_OVER" | "CANCELLED" | "FAILED";
export type EventStatusKind = "DETECTION" | "CASE";
export type StatusChangeSource = "OPERATOR" | "AI" | "SYSTEM";

export interface Operators {
  operatorId: UUID;
  loginId: string;
  passwordHash: string;
  operatorName: string;
  organizationName: string | null;
  role: OperatorRole;
  isActive: boolean;
  lastLoginAt: DateTime | null;
  createdAt: DateTime;
  updatedAt: DateTime;
}

/** API 응답에서는 passwordHash를 절대 포함하지 않는다. */
export type OperatorPublic = Omit<Operators, "passwordHash">;

export interface PatrolVehicles {
  patrolVehicleId: UUID;
  vehicleCode: string;
  vehicleName: string;
  vehicleModel: string;
  operatingStatus: VehicleOperatingStatus;
  statusChangedAt: DateTime;
  lastHeartbeatAt: DateTime | null;
  isActive: boolean;
  createdAt: DateTime;
  updatedAt: DateTime;
}

export interface PatrolRoutes {
  routeId: UUID;
  routeCode: string;
  routeName: string;
  mapName: string;
  coordinateFrame: string;
  isActive: boolean;
  createdAt: DateTime;
  updatedAt: DateTime;
}

export interface PatrolRouteWaypoints {
  waypointId: number;
  routeId: UUID;
  sequenceNo: number;
  xWaypoint: number;
  yWaypoint: number;
  targetSpeedMps: number | null;
  createdAt: DateTime;
}

export interface PatrolSessions {
  sessionId: UUID;
  patrolVehicleId: UUID;
  initialRouteId: UUID;
  currentRouteId: UUID;
  startedByOperatorId: UUID | null;
  sessionStatus: PatrolSessionStatus;
  startedAt: DateTime | null;
  endedAt: DateTime | null;
  endReason: string | null;
  createdAt: DateTime;
  updatedAt: DateTime;
}

export interface AnomalyEvents {
  eventId: UUID;
  sessionId: UUID;
  trackId: string;
  plateNumber: string | null;
  detectionStatus: DetectionStatus;
  caseStatus: CaseStatus;
  anomalyScore: number;
  observationDurationMs: number | null;
  majorErrorFeatures: JsonObject | null;
  modelVersion: string | null;
  suspectedAt: DateTime;
  confirmedAt: DateTime | null;
  trackingStartedAt: DateTime | null;
  trackingEndedAt: DateTime | null;
  trackingEndReason: string | null;
  closedAt: DateTime | null;
  closeReason: string | null;
  locationLabel: string | null;
  occurredX: number | null;
  occurredY: number | null;
  coordinateFrame: string | null;
  lastObservedAt: DateTime;
  createdAt: DateTime;
  updatedAt: DateTime;
}

export interface AnomalyEventFeatures {
  eventFeatureId: number;
  eventId: UUID;
  featureCode: string;
  featureValue: number;
  featureUnit: string;
  thresholdValue: number | null;
  source: FeatureSource;
  measuredAt: DateTime;
  createdAt: DateTime;
}

export interface OperatorDecisions {
  decisionId: UUID;
  sessionId: UUID;
  eventId: UUID | null;
  operatorId: UUID;
  decisionType: OperatorDecisionType;
  reason: string | null;
  decidedAt: DateTime;
}

export interface VehicleCommands {
  commandId: UUID;
  sessionId: UUID;
  patrolVehicleId: UUID;
  eventId: UUID | null;
  decisionId: UUID | null;
  source: CommandSource;
  commandType: VehicleCommandType;
  commandStatus: CommandStatus;
  routeId: UUID | null;
  targetTrackId: string | null;
  commandPayload: JsonObject;
  requestedAt: DateTime;
  sentAt: DateTime | null;
  acknowledgedAt: DateTime | null;
  expiresAt: DateTime;
  completedAt: DateTime | null;
  failedAt: DateTime | null;
  failureReason: string | null;
}

export interface CommandStatusHistories {
  commandStatusHistoryId: number;
  commandId: UUID;
  previousStatus: CommandStatus | null;
  newStatus: CommandStatus;
  detailMessage: string | null;
  changedAt: DateTime;
}

export interface Dispatches {
  dispatchId: UUID;
  eventId: UUID;
  decisionId: UUID;
  stationCode: string | null;
  stationName: string | null;
  dispatchStatus: DispatchStatus;
  requestedAt: DateTime;
  dispatchedAt: DateTime | null;
  arrivedAt: DateTime | null;
  handedOverAt: DateTime | null;
  endedAt: DateTime | null;
  endReason: string | null;
  updatedAt: DateTime;
}

export interface DispatchStatusHistories {
  dispatchStatusHistoryId: number;
  dispatchId: UUID;
  previousStatus: DispatchStatus | null;
  newStatus: DispatchStatus;
  detailMessage: string | null;
  changedAt: DateTime;
}

export interface EventStatusHistories {
  eventStatusHistoryId: number;
  eventId: UUID;
  statusKind: EventStatusKind;
  previousStatus: string | null;
  newStatus: string;
  source: StatusChangeSource;
  decisionId: UUID | null;
  reason: string | null;
  changedAt: DateTime;
}

export interface EagleEyeTables {
  operators: Operators;
  patrol_vehicles: PatrolVehicles;
  patrol_routes: PatrolRoutes;
  patrol_route_waypoints: PatrolRouteWaypoints;
  patrol_sessions: PatrolSessions;
  anomaly_events: AnomalyEvents;
  anomaly_event_features: AnomalyEventFeatures;
  operator_decisions: OperatorDecisions;
  vehicle_commands: VehicleCommands;
  command_status_histories: CommandStatusHistories;
  dispatches: Dispatches;
  dispatch_status_histories: DispatchStatusHistories;
  event_status_histories: EventStatusHistories;
}

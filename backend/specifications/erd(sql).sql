-- EagleEYE MVP PostgreSQL DDL
-- AI는 ROS 2로 로직 서버에 직접 자동 추적을 요청한다.
-- BE는 사건·근거·관제 개입·명령 결과·출동 이력을 저장한다.

CREATE EXTENSION IF NOT EXISTS pgcrypto;

CREATE TABLE operators (
    operator_id UUID PRIMARY KEY DEFAULT gen_random_uuid(),
    login_id VARCHAR(50) NOT NULL UNIQUE,
    password_hash VARCHAR(255) NOT NULL,
    operator_name VARCHAR(50) NOT NULL,
    organization_name VARCHAR(100),
    role VARCHAR(20) NOT NULL DEFAULT 'OPERATOR' CHECK (role IN ('OPERATOR', 'ADMIN')),
    is_active BOOLEAN NOT NULL DEFAULT TRUE,
    last_login_at TIMESTAMPTZ,
    created_at TIMESTAMPTZ NOT NULL DEFAULT now(),
    updated_at TIMESTAMPTZ NOT NULL DEFAULT now()
);

CREATE TABLE patrol_vehicles (
    patrol_vehicle_id UUID PRIMARY KEY DEFAULT gen_random_uuid(),
    vehicle_code VARCHAR(50) NOT NULL UNIQUE,
    vehicle_name VARCHAR(50) NOT NULL,
    vehicle_model VARCHAR(50) NOT NULL DEFAULT 'GV70',
    operating_status VARCHAR(30) NOT NULL DEFAULT 'IDLE'
        CHECK (operating_status IN ('IDLE', 'PATROLLING', 'TRACKING', 'RETURNING', 'STOPPED', 'ERROR')),
    status_changed_at TIMESTAMPTZ NOT NULL DEFAULT now(),
    last_heartbeat_at TIMESTAMPTZ,
    is_active BOOLEAN NOT NULL DEFAULT TRUE,
    created_at TIMESTAMPTZ NOT NULL DEFAULT now(),
    updated_at TIMESTAMPTZ NOT NULL DEFAULT now()
);

CREATE TABLE patrol_routes (
    route_id UUID PRIMARY KEY DEFAULT gen_random_uuid(),
    route_code VARCHAR(50) NOT NULL UNIQUE,
    route_name VARCHAR(100) NOT NULL,
    map_name VARCHAR(100) NOT NULL,
    coordinate_frame VARCHAR(100) NOT NULL,
    is_active BOOLEAN NOT NULL DEFAULT TRUE,
    created_at TIMESTAMPTZ NOT NULL DEFAULT now(),
    updated_at TIMESTAMPTZ NOT NULL DEFAULT now()
);

CREATE TABLE patrol_route_waypoints (
    waypoint_id BIGINT GENERATED ALWAYS AS IDENTITY PRIMARY KEY,
    route_id UUID NOT NULL REFERENCES patrol_routes(route_id),
    sequence_no INTEGER NOT NULL CHECK (sequence_no >= 0),
    x_waypoint DOUBLE PRECISION NOT NULL,
    y_waypoint DOUBLE PRECISION NOT NULL,
    target_speed_mps DOUBLE PRECISION CHECK (target_speed_mps IS NULL OR target_speed_mps >= 0),
    created_at TIMESTAMPTZ NOT NULL DEFAULT now(),
    UNIQUE (route_id, sequence_no)
);

CREATE TABLE patrol_sessions (
    session_id UUID PRIMARY KEY DEFAULT gen_random_uuid(),
    patrol_vehicle_id UUID NOT NULL REFERENCES patrol_vehicles(patrol_vehicle_id),
    initial_route_id UUID NOT NULL REFERENCES patrol_routes(route_id),
    current_route_id UUID NOT NULL REFERENCES patrol_routes(route_id),
    started_by_operator_id UUID REFERENCES operators(operator_id),
    session_status VARCHAR(20) NOT NULL DEFAULT 'CREATED'
        CHECK (session_status IN ('CREATED', 'RUNNING', 'COMPLETED', 'CANCELLED', 'FAILED')),
    started_at TIMESTAMPTZ,
    ended_at TIMESTAMPTZ,
    end_reason TEXT,
    created_at TIMESTAMPTZ NOT NULL DEFAULT now(),
    updated_at TIMESTAMPTZ NOT NULL DEFAULT now(),
    CHECK (ended_at IS NULL OR started_at IS NULL OR ended_at >= started_at)
);

CREATE TABLE anomaly_events (
    event_id UUID PRIMARY KEY,
    session_id UUID NOT NULL REFERENCES patrol_sessions(session_id),
    track_id VARCHAR(100) NOT NULL,
    plate_number VARCHAR(20),
    detection_status VARCHAR(20) NOT NULL DEFAULT 'SUSPECTED'
        CHECK (detection_status IN ('SUSPECTED', 'CONFIRMED')),
    case_status VARCHAR(20) NOT NULL DEFAULT 'OPEN'
        CHECK (case_status IN ('OPEN', 'CLOSED', 'DISMISSED', 'ABORTED')),
    anomaly_score DOUBLE PRECISION NOT NULL CHECK (anomaly_score BETWEEN 0 AND 100),
    observation_duration_ms INTEGER CHECK (observation_duration_ms IS NULL OR observation_duration_ms >= 0),
    major_error_features JSONB,
    model_version VARCHAR(100),
    suspected_at TIMESTAMPTZ NOT NULL,
    confirmed_at TIMESTAMPTZ,
    tracking_started_at TIMESTAMPTZ,
    tracking_ended_at TIMESTAMPTZ,
    tracking_end_reason TEXT,
    closed_at TIMESTAMPTZ,
    close_reason TEXT,
    location_label VARCHAR(200),
    occurred_x DOUBLE PRECISION,
    occurred_y DOUBLE PRECISION,
    coordinate_frame VARCHAR(100),
    last_observed_at TIMESTAMPTZ NOT NULL,
    created_at TIMESTAMPTZ NOT NULL DEFAULT now(),
    updated_at TIMESTAMPTZ NOT NULL DEFAULT now(),
    UNIQUE (session_id, track_id),
    CHECK (confirmed_at IS NULL OR confirmed_at >= suspected_at),
    CHECK (tracking_ended_at IS NULL OR tracking_started_at IS NULL OR tracking_ended_at >= tracking_started_at),
    CHECK (closed_at IS NULL OR closed_at >= suspected_at)
);

CREATE TABLE anomaly_event_features (
    event_feature_id BIGINT GENERATED ALWAYS AS IDENTITY PRIMARY KEY,
    event_id UUID NOT NULL REFERENCES anomaly_events(event_id),
    feature_code VARCHAR(50) NOT NULL,
    feature_value DOUBLE PRECISION NOT NULL,
    feature_unit VARCHAR(30) NOT NULL,
    threshold_value DOUBLE PRECISION,
    source VARCHAR(20) NOT NULL CHECK (source IN ('AI', 'RULE', 'FUSION')),
    measured_at TIMESTAMPTZ NOT NULL,
    created_at TIMESTAMPTZ NOT NULL DEFAULT now(),
    UNIQUE (event_id, feature_code, measured_at)
);

CREATE TABLE operator_decisions (
    decision_id UUID PRIMARY KEY DEFAULT gen_random_uuid(),
    session_id UUID NOT NULL REFERENCES patrol_sessions(session_id),
    event_id UUID REFERENCES anomaly_events(event_id),
    operator_id UUID NOT NULL REFERENCES operators(operator_id),
    decision_type VARCHAR(30) NOT NULL
        CHECK (decision_type IN ('START_PATROL', 'REQUEST_DISPATCH', 'DO_NOT_DISPATCH', 'STOP_TRACKING', 'RETURN_TO_PATROL', 'CHANGE_ROUTE', 'CLOSE_EVENT')),
    reason TEXT,
    decided_at TIMESTAMPTZ NOT NULL DEFAULT now()
);

CREATE TABLE vehicle_commands (
    command_id UUID PRIMARY KEY DEFAULT gen_random_uuid(),
    session_id UUID NOT NULL REFERENCES patrol_sessions(session_id),
    patrol_vehicle_id UUID NOT NULL REFERENCES patrol_vehicles(patrol_vehicle_id),
    event_id UUID REFERENCES anomaly_events(event_id),
    decision_id UUID REFERENCES operator_decisions(decision_id),
    source VARCHAR(20) NOT NULL CHECK (source IN ('OPERATOR', 'AI', 'SYSTEM')),
    command_type VARCHAR(30) NOT NULL
        CHECK (command_type IN ('START_PATROL', 'START_TRACKING', 'STOP_TRACKING', 'RETURN_TO_PATROL', 'CHANGE_ROUTE', 'EMERGENCY_STOP')),
    command_status VARCHAR(20) NOT NULL DEFAULT 'PENDING'
        CHECK (command_status IN ('PENDING', 'SENT', 'ACKNOWLEDGED', 'EXECUTING', 'COMPLETED', 'FAILED', 'CANCELLED')),
    route_id UUID REFERENCES patrol_routes(route_id),
    target_track_id VARCHAR(100),
    command_payload JSONB NOT NULL DEFAULT '{}'::jsonb,
    requested_at TIMESTAMPTZ NOT NULL DEFAULT now(),
    sent_at TIMESTAMPTZ,
    acknowledged_at TIMESTAMPTZ,
    expires_at TIMESTAMPTZ NOT NULL,
    completed_at TIMESTAMPTZ,
    failed_at TIMESTAMPTZ,
    failure_reason TEXT,
    CHECK (source <> 'OPERATOR' OR decision_id IS NOT NULL),
    CHECK (command_type NOT IN ('START_PATROL', 'CHANGE_ROUTE', 'RETURN_TO_PATROL') OR route_id IS NOT NULL),
    CHECK (command_type NOT IN ('START_TRACKING', 'STOP_TRACKING') OR event_id IS NOT NULL),
    CHECK (command_type <> 'START_TRACKING' OR target_track_id IS NOT NULL)
);

CREATE TABLE command_status_histories (
    command_status_history_id BIGINT GENERATED ALWAYS AS IDENTITY PRIMARY KEY,
    command_id UUID NOT NULL REFERENCES vehicle_commands(command_id),
    previous_status VARCHAR(20),
    new_status VARCHAR(20) NOT NULL
        CHECK (new_status IN ('PENDING', 'SENT', 'ACKNOWLEDGED', 'EXECUTING', 'COMPLETED', 'FAILED', 'CANCELLED')),
    detail_message TEXT,
    changed_at TIMESTAMPTZ NOT NULL DEFAULT now()
);

CREATE TABLE dispatches (
    dispatch_id UUID PRIMARY KEY DEFAULT gen_random_uuid(),
    event_id UUID NOT NULL REFERENCES anomaly_events(event_id),
    decision_id UUID NOT NULL UNIQUE REFERENCES operator_decisions(decision_id),
    station_code VARCHAR(50),
    station_name VARCHAR(100),
    dispatch_status VARCHAR(20) NOT NULL DEFAULT 'REQUESTED'
        CHECK (dispatch_status IN ('REQUESTED', 'ASSIGNED', 'EN_ROUTE', 'ARRIVED', 'HANDED_OVER', 'CANCELLED', 'FAILED')),
    requested_at TIMESTAMPTZ NOT NULL DEFAULT now(),
    dispatched_at TIMESTAMPTZ,
    arrived_at TIMESTAMPTZ,
    handed_over_at TIMESTAMPTZ,
    ended_at TIMESTAMPTZ,
    end_reason TEXT,
    updated_at TIMESTAMPTZ NOT NULL DEFAULT now()
);

CREATE TABLE dispatch_status_histories (
    dispatch_status_history_id BIGINT GENERATED ALWAYS AS IDENTITY PRIMARY KEY,
    dispatch_id UUID NOT NULL REFERENCES dispatches(dispatch_id),
    previous_status VARCHAR(20),
    new_status VARCHAR(20) NOT NULL
        CHECK (new_status IN ('REQUESTED', 'ASSIGNED', 'EN_ROUTE', 'ARRIVED', 'HANDED_OVER', 'CANCELLED', 'FAILED')),
    detail_message TEXT,
    changed_at TIMESTAMPTZ NOT NULL DEFAULT now()
);

CREATE TABLE event_status_histories (
    event_status_history_id BIGINT GENERATED ALWAYS AS IDENTITY PRIMARY KEY,
    event_id UUID NOT NULL REFERENCES anomaly_events(event_id),
    status_kind VARCHAR(20) NOT NULL CHECK (status_kind IN ('DETECTION', 'CASE')),
    previous_status VARCHAR(20),
    new_status VARCHAR(20) NOT NULL,
    source VARCHAR(20) NOT NULL CHECK (source IN ('OPERATOR', 'AI', 'SYSTEM')),
    decision_id UUID REFERENCES operator_decisions(decision_id),
    reason TEXT,
    changed_at TIMESTAMPTZ NOT NULL DEFAULT now(),
    CHECK (
        (status_kind = 'DETECTION' AND new_status IN ('SUSPECTED', 'CONFIRMED'))
        OR (status_kind = 'CASE' AND new_status IN ('OPEN', 'CLOSED', 'DISMISSED', 'ABORTED'))
    ),
    CHECK (
        previous_status IS NULL
        OR (status_kind = 'DETECTION' AND previous_status IN ('SUSPECTED', 'CONFIRMED'))
        OR (status_kind = 'CASE' AND previous_status IN ('OPEN', 'CLOSED', 'DISMISSED', 'ABORTED'))
    )
);

CREATE UNIQUE INDEX uq_patrol_sessions_active_vehicle
    ON patrol_sessions (patrol_vehicle_id)
    WHERE session_status IN ('CREATED', 'RUNNING');

-- 사건마다 종료되지 않은 출동은 하나만 허용한다.
CREATE UNIQUE INDEX uq_dispatches_active_event
    ON dispatches (event_id)
    WHERE dispatch_status IN ('REQUESTED', 'ASSIGNED', 'EN_ROUTE', 'ARRIVED');

CREATE INDEX idx_patrol_sessions_route ON patrol_sessions (current_route_id);
CREATE INDEX idx_anomaly_events_session ON anomaly_events (session_id);
CREATE INDEX idx_anomaly_events_case_status ON anomaly_events (case_status, created_at DESC);
CREATE INDEX idx_anomaly_event_features_event ON anomaly_event_features (event_id, measured_at);
CREATE INDEX idx_operator_decisions_event ON operator_decisions (event_id, decided_at);
CREATE INDEX idx_vehicle_commands_vehicle ON vehicle_commands (patrol_vehicle_id, requested_at DESC);
CREATE INDEX idx_vehicle_commands_event ON vehicle_commands (event_id, requested_at DESC);
CREATE INDEX idx_command_histories_command ON command_status_histories (command_id, changed_at);
CREATE INDEX idx_dispatches_event ON dispatches (event_id, requested_at DESC);
CREATE INDEX idx_dispatch_histories_dispatch ON dispatch_status_histories (dispatch_id, changed_at);
CREATE INDEX idx_event_histories_event ON event_status_histories (event_id, changed_at);

-- 서비스 트랜잭션 검증 규칙
-- 1. decision/event/command가 참조하는 session_id는 서로 같아야 한다.
-- 2. REQUEST_DISPATCH 결정만 dispatches를 생성할 수 있다.
-- 3. AI가 로직 서버에 직접 보낸 명령 기록을 BE가 다시 전송하지 않는다.
-- 4. 현재 상태 갱신과 상태 이력 추가는 한 트랜잭션으로 처리한다.
-- 5. updated_at은 UPDATE 시 애플리케이션 또는 DB 트리거에서 갱신한다.

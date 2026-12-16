-- ============================================================================
-- 이 파일은 "backend/specifications/erd(sql).sql" 의 스키마 부분 복사본이다.
-- 정본은 specifications 쪽이며, ERD가 바뀌면 이 파일도 함께 갱신한다.
-- 개발용 초기 데이터는 02_seed_dev.sql 이 맡는다 (고정 UUID).
--
-- postgres 컨테이너는 처음 기동될 때(볼륨이 비어 있을 때) 한 번만
-- /docker-entrypoint-initdb.d/*.sql 을 번호 순서대로 실행한다.
--   다시 실행하려면:  docker compose down -v  후  docker compose up -d
-- ============================================================================

-- ============================================================================
-- EagleEYE MVP PostgreSQL DDL  (테이블 6개)
-- ============================================================================
-- 원칙
--   1. DB에는 "순찰 중 일어난 중요한 일"만 남긴다.
--        순찰 세션, 이상 주행 확정과 그 근거, 관제 담당자의 결정, 순찰차에 보낸 명령
--   2. 실시간으로 계속 변하는 것은 저장하지 않는다.
--        영상, 영상 프레임, bbox, 모든 차량의 좌표, 확정 이후 매 순간 바뀌는 점수,
--        순찰차의 초 단위 속도·위치, heartbeat 샘플
--      단, 의심 진입 → 확정까지의 1초 단위 요약은 confirmation_evidence 에 한 번 저장한다.
--   3. 잘못된 데이터는 DB가 막는다.  FK(없는 것을 가리키지 마),
--        UNIQUE(같은 것을 두 번 만들지 마), CHECK(정해진 값만 넣어)
--   4. 닫힌 사건(closed_at 있음)은 다시 고치지 않는다. 모든 사건 UPDATE 는
--        WHERE closed_at IS NULL 을 붙인다.
--
-- 이 파일은 PostgreSQL 16에서 그대로 실행된다.
-- 마이그레이션 도구(Alembic / Prisma)의 기준 스키마로 사용한다.
-- API 명세는 api명세서_정리.md, TypeScript 행 타입은 erd(ts).ts를 본다.
-- ============================================================================

CREATE EXTENSION IF NOT EXISTS pgcrypto;

-- updated_at 자동 갱신 트리거 함수
CREATE OR REPLACE FUNCTION set_updated_at() RETURNS trigger AS $$
BEGIN
    NEW.updated_at = now();
    RETURN NEW;
END
$$ LANGUAGE plpgsql;

-- ----------------------------------------------------------------------------
-- 1. operators  관제 담당자
-- ----------------------------------------------------------------------------
CREATE TABLE operators (
    operator_id       UUID         PRIMARY KEY DEFAULT gen_random_uuid(),
    login_id          VARCHAR(50)  NOT NULL UNIQUE,
    password_hash     VARCHAR(255) NOT NULL,
    operator_name     VARCHAR(50)  NOT NULL,
    organization_name VARCHAR(100),
    is_active         BOOLEAN      NOT NULL DEFAULT TRUE,
    last_login_at     TIMESTAMPTZ,
    created_at        TIMESTAMPTZ  NOT NULL DEFAULT now(),
    updated_at        TIMESTAMPTZ  NOT NULL DEFAULT now()
);

COMMENT ON TABLE  operators                   IS '관제 담당자. 삭제하지 않고 is_active로 비활성화한다.';
COMMENT ON COLUMN operators.login_id          IS '로그인 ID. 중복 불가.';
COMMENT ON COLUMN operators.password_hash     IS '해시된 비밀번호. 원문은 어디에도 저장하지 않는다.';
COMMENT ON COLUMN operators.operator_name     IS '화면 상단에 표시되는 이름';
COMMENT ON COLUMN operators.organization_name IS '화면 상단에 표시되는 소속';

CREATE TRIGGER trg_operators_updated_at
    BEFORE UPDATE ON operators FOR EACH ROW EXECUTE FUNCTION set_updated_at();

-- ----------------------------------------------------------------------------
-- 2. patrol_vehicles  순찰차
-- ----------------------------------------------------------------------------
CREATE TABLE patrol_vehicles (
    patrol_vehicle_id UUID        PRIMARY KEY DEFAULT gen_random_uuid(),
    vehicle_code      VARCHAR(50) NOT NULL UNIQUE,
    vehicle_name      VARCHAR(50) NOT NULL,
    vehicle_model     VARCHAR(50) NOT NULL DEFAULT 'GV70',
    operating_status  VARCHAR(20) NOT NULL DEFAULT 'IDLE'
        CHECK (operating_status IN ('IDLE', 'PATROLLING', 'TRACKING', 'RETURNING', 'STOPPED', 'ERROR')),
    status_changed_at TIMESTAMPTZ NOT NULL DEFAULT now(),
    last_heartbeat_at TIMESTAMPTZ
);

COMMENT ON TABLE  patrol_vehicles                   IS '순찰차 기본 정보와 현재 작업 상태. 연결 상태(ONLINE/DEGRADED/OFFLINE)는 저장하지 않고 last_heartbeat_at으로 계산한다.';
COMMENT ON COLUMN patrol_vehicles.vehicle_code      IS '사람이 읽는 고정 식별자. 예: PV_001. 로직 서버·AI가 이 값으로 자기 차량을 가리킨다.';
COMMENT ON COLUMN patrol_vehicles.operating_status  IS 'IDLE 대기 / PATROLLING 순찰 중 / TRACKING 추적 중 / RETURNING 순찰 복귀 중 / STOPPED 정지 / ERROR 오류';
COMMENT ON COLUMN patrol_vehicles.status_changed_at IS 'operating_status가 바뀐 시각. 화면의 "현재 상태 경과 시간" 계산에 쓴다.';
COMMENT ON COLUMN patrol_vehicles.last_heartbeat_at IS '마지막 heartbeat 수신 시각. 서버 메모리가 원본이고 DB에는 연결 상태가 바뀔 때만 기록한다.';

-- ----------------------------------------------------------------------------
-- 3. patrol_routes  순찰 루트 (A~E)
-- ----------------------------------------------------------------------------
CREATE TABLE patrol_routes (
    route_id    UUID         PRIMARY KEY DEFAULT gen_random_uuid(),
    route_code  VARCHAR(50)  NOT NULL UNIQUE,
    route_name  VARCHAR(100) NOT NULL,
    scenario_id VARCHAR(100),
    estimated_duration_minutes INTEGER CHECK (estimated_duration_minutes > 0),
    estimated_distance_meters INTEGER CHECK (estimated_distance_meters > 0),
    patrol_areas TEXT[] NOT NULL DEFAULT '{}',
    preview_map_name VARCHAR(100),
    preview_points JSONB,
    CONSTRAINT patrol_routes_preview_pair CHECK ((preview_map_name IS NULL) = (preview_points IS NULL)),
    is_active   BOOLEAN      NOT NULL DEFAULT TRUE,
    created_at  TIMESTAMPTZ  NOT NULL DEFAULT now(),
    updated_at  TIMESTAMPTZ  NOT NULL DEFAULT now()
);

COMMENT ON TABLE  patrol_routes             IS '선택 가능한 순찰 루트. preview_points는 관제 지도용 좌표이며 로직 서버 주행 경로는 route_code로 별도 선택한다.';
COMMENT ON COLUMN patrol_routes.preview_map_name IS 'preview_points와 같은 좌표계의 지도 이름. 화면 지도와 일치할 때만 경로를 그린다.';
COMMENT ON COLUMN patrol_routes.preview_points IS '관제 지도 미리보기용 [x,y] 배열. 실제 경로를 확인한 뒤 채운다.';
COMMENT ON COLUMN patrol_routes.route_code  IS '로직 서버에 보내는 값. 예: ROUTE_A';
COMMENT ON COLUMN patrol_routes.route_name  IS '화면에 표시되는 이름. 예: A 루트';
COMMENT ON COLUMN patrol_routes.scenario_id IS 'BE가 순찰 시작 시 로직 서버에 함께 넘겨야 할 때만 사용. 필요 없으면 NULL.';
COMMENT ON COLUMN patrol_routes.is_active   IS '선택 가능한 루트인지. "지금 순찰 중"이 아니다.';

CREATE TRIGGER trg_patrol_routes_updated_at
    BEFORE UPDATE ON patrol_routes FOR EACH ROW EXECUTE FUNCTION set_updated_at();

-- ----------------------------------------------------------------------------
-- 4. patrol_sessions  순찰 세션 (순찰 시작 버튼 ~ 순찰 종료)
-- ----------------------------------------------------------------------------
CREATE TABLE patrol_sessions (
    session_id        UUID        PRIMARY KEY DEFAULT gen_random_uuid(),
    patrol_vehicle_id UUID        NOT NULL REFERENCES patrol_vehicles(patrol_vehicle_id),
    route_id          UUID        NOT NULL REFERENCES patrol_routes(route_id),
    operator_id       UUID        NOT NULL REFERENCES operators(operator_id),
    session_status    VARCHAR(20) NOT NULL DEFAULT 'CREATED'
        CHECK (session_status IN ('CREATED', 'RUNNING', 'COMPLETED', 'CANCELLED', 'FAILED')),
    started_at        TIMESTAMPTZ,
    ended_at          TIMESTAMPTZ,
    end_reason        TEXT,
    created_at        TIMESTAMPTZ NOT NULL DEFAULT now(),
    updated_at        TIMESTAMPTZ NOT NULL DEFAULT now(),
    CHECK (ended_at IS NULL OR started_at IS NULL OR ended_at >= started_at)
);

COMMENT ON TABLE  patrol_sessions                IS '순찰 한 번. 세션 상태는 순찰차가 실제로 한 일을 따라간다(명령 COMPLETED 시점에 바뀜).';
COMMENT ON COLUMN patrol_sessions.operator_id    IS '순찰 시작 버튼을 누른 담당자';
COMMENT ON COLUMN patrol_sessions.session_status IS 'CREATED 요청만 됨 / RUNNING 실제 순찰 중 / COMPLETED 정상 종료 / CANCELLED 출발 전 취소 / FAILED 실패';
COMMENT ON COLUMN patrol_sessions.started_at     IS '로직 서버가 출발을 보고한 시각. 요청 시각이 아니다. 출발 전에는 NULL.';
COMMENT ON COLUMN patrol_sessions.ended_at       IS '순찰이 실제로 끝난 시각';
COMMENT ON COLUMN patrol_sessions.end_reason     IS '종료 이유. 예: NORMAL, CANCELLED_BY_OPERATOR, FORCE_STOPPED_BY_OPERATOR, START_FAILED: ...';
COMMENT ON COLUMN patrol_sessions.created_at     IS '순찰 시작 버튼을 누른 시각';

-- 한 순찰차에 진행 중(CREATED/RUNNING) 세션은 하나만 허용
CREATE UNIQUE INDEX uq_sessions_active_vehicle
    ON patrol_sessions (patrol_vehicle_id)
    WHERE session_status IN ('CREATED', 'RUNNING');

CREATE INDEX idx_sessions_created ON patrol_sessions (created_at DESC);

CREATE TRIGGER trg_patrol_sessions_updated_at
    BEFORE UPDATE ON patrol_sessions FOR EACH ROW EXECUTE FUNCTION set_updated_at();

-- ----------------------------------------------------------------------------
-- 5. anomaly_events  이상 주행 사건 (확정된 것만)
-- ----------------------------------------------------------------------------
CREATE TABLE anomaly_events (
    event_id               UUID             PRIMARY KEY,
    session_id             UUID             NOT NULL REFERENCES patrol_sessions(session_id),
    track_id               VARCHAR(100)     NOT NULL,
    confirmed_score        DOUBLE PRECISION NOT NULL CHECK (confirmed_score BETWEEN 0 AND 100),
    location_label         VARCHAR(200),
    confirmed_at           TIMESTAMPTZ      NOT NULL,
    confirmation_evidence  JSONB,
    operator_decision      VARCHAR(20)
        CHECK (operator_decision IN ('WITHDRAW', 'DISPATCH')),
    decided_by_operator_id UUID             REFERENCES operators(operator_id),
    decided_at             TIMESTAMPTZ,
    outcome                VARCHAR(30)
        CHECK (outcome IN ('WITHDRAWN', 'HANDED_OVER', 'TARGET_LOST', 'UNRESOLVED')),
    closed_at              TIMESTAMPTZ,
    created_at             TIMESTAMPTZ      NOT NULL DEFAULT now(),
    updated_at             TIMESTAMPTZ      NOT NULL DEFAULT now(),
    -- 종료 = outcome 과 closed_at 이 함께 채워진다
    CHECK ((outcome IS NULL) = (closed_at IS NULL)),
    -- 결정 = decision, decided_by, decided_at 이 함께 채워진다
    CHECK ((operator_decision IS NULL) = (decided_at IS NULL)),
    CHECK ((operator_decision IS NULL) = (decided_by_operator_id IS NULL)),
    CHECK (decided_at IS NULL OR decided_at >= confirmed_at),
    CHECK (closed_at IS NULL OR closed_at >= confirmed_at),
    -- 근거는 JSON 객체이고 64KB 를 넘지 않는다 (1Hz 약속을 어긴 데이터를 거절)
    CHECK (confirmation_evidence IS NULL OR jsonb_typeof(confirmation_evidence) = 'object'),
    CHECK (confirmation_evidence IS NULL OR octet_length(confirmation_evidence::text) <= 65536)
);

COMMENT ON TABLE  anomaly_events                        IS '이상 주행이 확정된 사건. 의심 단계·확정 이후 실시간 점수는 저장하지 않는다. 사건 상태는 사람의 결정을 따라간다(버튼 누르면 바로 바뀜). 닫힌 사건은 다시 고치지 않는다.';
COMMENT ON COLUMN anomaly_events.event_id               IS 'AI가 생성해 보낸 UUID를 그대로 PK로 쓴다. 서버가 만들지 않는다. 재전송 시 같은 값이 와야 중복이 생기지 않는다.';
COMMENT ON COLUMN anomaly_events.track_id               IS 'AI 트래커의 차량 ID. MORAI에는 번호판이 없어 이 값이 차량 번호를 대신한다. 세션마다 리셋되므로 전역 UNIQUE가 아니다.';
COMMENT ON COLUMN anomaly_events.confirmed_score        IS '확정 당시 점수(0~100). confirmation_evidence.timeline 마지막 샘플의 score 와 같다. 이후 점수 변화로 덮어쓰지 않는다.';
COMMENT ON COLUMN anomaly_events.location_label         IS '팝업에 표시할 발생 위치 이름. AI가 만들 수 없으면 NULL.';
COMMENT ON COLUMN anomaly_events.confirmed_at           IS 'AI가 확정 판정한 시각. confirmation_evidence.timeline 마지막 샘플의 시각과 같다. 화면의 추적 경과 시간은 이 값을 기준으로 센다. 순찰차의 추종 자체는 이보다 window_sec 앞선 의심(OBSERVE) 진입 때 이미 시작돼 있다.';
COMMENT ON COLUMN anomaly_events.confirmation_evidence  IS '의심 진입 → 확정까지 AI 근거. summary(임계값·비율·주 사유)와 timeline(1초당 점수, 임계 초과 초에는 사유). 확정 때 한 번 저장하고 갱신하지 않는다. 상세 조회에만 포함한다. 구조는 api명세서 5.1.';
COMMENT ON COLUMN anomaly_events.operator_decision      IS 'WITHDRAW 철회 / DISPATCH 출동. NULL은 아직 결정 전. DISPATCH 뒤 WITHDRAW 로 덮어쓸 수 있다(경찰이 오지 않아 철회).';
COMMENT ON COLUMN anomaly_events.outcome                IS 'WITHDRAWN 철회 / HANDED_OVER 경찰 인계 완료 / TARGET_LOST 대상 놓침 / UNRESOLVED 순찰 종료 시점에 결정 없이 열려 있던 사건을 강제로 닫음. 넷 중 하나로 한 번만 정해지고 바뀌지 않는다.';
COMMENT ON COLUMN anomaly_events.closed_at              IS 'NULL이면 진행 중, 값이 있으면 종료된 사건. 열림/닫힘 판단의 기준.';

-- 같은 세션·같은 차량에 "열린" 사건은 하나만. 종료된 뒤 다시 확정되는 것은 허용.
CREATE UNIQUE INDEX uq_events_open_target
    ON anomaly_events (session_id, track_id)
    WHERE closed_at IS NULL;

CREATE INDEX idx_events_session ON anomaly_events (session_id, confirmed_at);
CREATE INDEX idx_events_open    ON anomaly_events (confirmed_at DESC) WHERE closed_at IS NULL;

CREATE TRIGGER trg_anomaly_events_updated_at
    BEFORE UPDATE ON anomaly_events FOR EACH ROW EXECUTE FUNCTION set_updated_at();

-- ----------------------------------------------------------------------------
-- 6. vehicle_commands  순찰차에 보낸 명령
-- ----------------------------------------------------------------------------
CREATE TABLE vehicle_commands (
    command_id     UUID        PRIMARY KEY DEFAULT gen_random_uuid(),
    session_id     UUID        NOT NULL REFERENCES patrol_sessions(session_id),
    event_id       UUID        REFERENCES anomaly_events(event_id),
    command_type   VARCHAR(30) NOT NULL
        CHECK (command_type IN ('START_PATROL', 'RETURN_TO_PATROL', 'STOP_PATROLLING')),
    command_status VARCHAR(20) NOT NULL DEFAULT 'PENDING'
        CHECK (command_status IN ('PENDING', 'COMPLETED', 'FAILED')),
    requested_at   TIMESTAMPTZ NOT NULL DEFAULT now(),
    completed_at   TIMESTAMPTZ,
    failed_at      TIMESTAMPTZ,
    failure_reason TEXT,
    CHECK (command_type <> 'RETURN_TO_PATROL' OR event_id IS NOT NULL),
    CHECK (completed_at IS NULL OR completed_at >= requested_at),
    CHECK (failed_at IS NULL OR failed_at >= requested_at),
    CHECK (NOT (completed_at IS NOT NULL AND failed_at IS NOT NULL)),
    CHECK (command_status <> 'COMPLETED' OR completed_at IS NOT NULL),
    CHECK (command_status <> 'FAILED'    OR failed_at    IS NOT NULL)
);

COMMENT ON TABLE  vehicle_commands                IS 'BE가 로직 서버에 보낸 명령과 그 결과. 자동 추적(START_TRACKING)은 AI가 ROS 2로 직접 하므로 여기 없다. 사건의 추적 종료 시각 = 그 사건의 RETURN_TO_PATROL 명령 completed_at.';
COMMENT ON COLUMN vehicle_commands.event_id       IS 'RETURN_TO_PATROL이면 어떤 사건 때문인지 필수. 나머지는 NULL.';
COMMENT ON COLUMN vehicle_commands.command_type   IS 'START_PATROL 순찰 시작 / RETURN_TO_PATROL 추적 멈추고 순찰 복귀 / STOP_PATROLLING 순찰 종료';
COMMENT ON COLUMN vehicle_commands.command_status IS 'PENDING 만들었고 결과 기다리는 중 / COMPLETED 차량이 실행 완료 / FAILED 실패 또는 timeout';
COMMENT ON COLUMN vehicle_commands.failure_reason IS '실패 이유. 예: TIMEOUT, SERVER_RESTARTED, VEHICLE_OFFLINE, 로직 서버가 보낸 메시지';

-- 같은 세션에 같은 종류의 PENDING 명령은 하나만. 버튼 두 번 클릭을 DB에서 막는다.
CREATE UNIQUE INDEX uq_commands_pending_session
    ON vehicle_commands (session_id, command_type)
    WHERE command_status = 'PENDING';

CREATE INDEX idx_commands_session ON vehicle_commands (session_id, requested_at DESC);
CREATE INDEX idx_commands_pending ON vehicle_commands (requested_at) WHERE command_status = 'PENDING';

-- ============================================================================
-- 서비스 코드에서 지켜야 하는 규칙 (DB 제약으로 표현하지 않은 것)
-- ============================================================================
-- 1. vehicle_commands.event_id가 가리키는 사건의 session_id는 command.session_id와 같아야 한다.
-- 2. AI 사건 등록은 event_id로 멱등 처리한다.
--      같은 event_id + 같은 (session_id, track_id)  → 기존 사건 반환(200). 아무것도 바꾸지 않는다.
--      같은 event_id + 다른 내용                    → 409
-- 3. 사건 UPDATE 는 항상 WHERE closed_at IS NULL 을 붙인다. 0행이면 409 INVALID_STATE.
-- 4. 명령 결과에 따른 자동 갱신은 한 트랜잭션으로 처리한다.
--      START_PATROL COMPLETED     → session RUNNING, started_at
--      START_PATROL FAILED        → session FAILED, end_reason
--      RETURN_TO_PATROL COMPLETED → 사건에는 쓰지 않는다. 명령의 completed_at 이 곧 추적 종료 시각이다.
--      STOP_PATROLLING COMPLETED  → session COMPLETED, ended_at. 열린 사건 모두 outcome=UNRESOLVED, closed_at.
-- 5. PENDING 명령은 timeout이 지나면 FAILED(TIMEOUT)로 바꾼다. 서버 재시작 시 남아 있는 PENDING도 정리한다.
-- 6. 연결 상태는 last_heartbeat_at과 현재 시각 차이로 계산한다. 저장하지 않는다.
-- 7. confirmation_evidence 는 API 응답 중 GET /anomaly-events/{event_id} 상세에만 포함한다.
--      목록, 스냅샷, WebSocket 메시지에는 넣지 않는다.
-- 8. 추종/추적 시각은 컬럼으로 두지 않고 아래에서 읽는다.
--      추종 시작(차가 따라붙음, 판단노드 OBSERVE 진입)
--        = confirmation_evidence.summary.observation_started_at
--        = confirmed_at - (summary.window_sec)초  ← timeline 의 t:0 시점
--      화면의 "추적 경과 시간" = now - confirmed_at  (확정 기준. 팝업이 뜬 시점부터 센다)
--      추종 종료 = 그 사건의 RETURN_TO_PATROL 명령 completed_at
--      차가 실제로 TRACKING 상태인지 = patrol_vehicles.operating_status 로 라이브 확인

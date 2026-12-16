# AI 협업 구조 및 ERD 연동 결정

- 결정일: 2026-09-14
- 적용 범위: AI 학습·평가·공통 전처리와 ROS 2/관제 경계
- 관련 Story: `S15P21A205-58 [AI][PRE] 차량 센서 매핑 파트 간 연동 계획 수립`
- 모델 실행 기준: [`ai/README.md`](../README.md)와 [`active_model.yaml`](../configs/pipelines/active_model.yaml)

## 1. 현재 모델 계약

실시간 입력과 학습 설정은 각각 `ai/configs/pipelines/active_model.yaml`, `ai/configs/anomaly/tcn_reconstruction.json`을 따른다. 외부 연동 형식은 `docs/spec/06-토픽인터페이스ICD.md`, `docs/spec/12-AI계약.md`, `docs/spec/14-API계약.md`를 따른다.

| 항목 | 기준 |
|---|---|
| 입력 센서 | Camera, 3D LiDAR, GPS, IMU, MGeo. 2D LiDAR는 제외한다. |
| 차량 상태와 피처 | 센서 기준 상태 시각으로 5 Hz 생성한다. |
| 모델 입력 | 최근 5초의 연속된 25개 시점 × 7개 피처. 운영 추론은 유효한 창이 찬 뒤 매 틱 수행한다. |
| 입력 순서 | `d`, `v_long`, `v_lat`, `a_long`, `a_lat`, `heading_error`, `lane_curvature` |
| 모델 | 정상 주행 복원형 TCN. 앞의 6개 피처를 복원하고, `lane_curvature`는 도로 조건 입력으로 사용한다. |
| 학습·평가 | 정상 주행 자료를 중심으로 학습하고 이상 자료는 평가와 임계값 검증에 사용한다. 분할 단위는 run이다. |
| 운영 입력 | 센서 추정 궤적만 사용한다. GT, 시나리오 명령, 행동 정답은 모델 입력에서 제외한다. |

입력 피처의 정의와 단위, 점수 및 보조 행동 분류의 의미는 [`ai/README.md`](../README.md)의 이상주행 모델 확정 기준을 따른다. 유효하지 않은 시점이나 1틱 누락은 차량별 창을 초기화한다. 예측 시점의 허용 나이와 위치 불확실성은 활성 설정을 따른다. 학습용 창 생성 간격과 운영 추론 간격은 별도로 관리한다.

## 2. AI와 판단 노드의 책임

AI는 차량별 이상점수와 모델 근거를 만든다. 의심 관찰, 확정, evidence 보존과 사건 UUID 발급은 `decision_node`가 맡는다. `comm_node`는 확정 사건을 API 형식으로 변환하고 재전송한다. Backend는 운영자 결정과 사건 수명주기를 소유한다.

## 3. 재현과 변경 기준

원시·가공 데이터, 실행 결과, 가중치는 로컬 또는 공유 스토리지에 두고 Git에는 manifest, 계약, 설정, 모델 메타데이터를 둔다. 피처 순서나 크기를 바꾸면 설정, 학습 데이터, scaler, 체크포인트, 생산자·소비자 테스트를 함께 검증한다. 현재 입력의 세부 계산과 모델 학습 절차는 [`TCN 복원모델 구현과 학습 가이드`](TCN_복원모델_구현과_학습_가이드.md)를 따른다.

## 4. ERD 변경이 AI에 미치는 영향

첨부된 ERD는 의심 단계의 모든 frame을 DB에 저장하지 않고 **확정 시점에만** `anomaly_events`를 생성하는 구조다. 이 결정은 학습 코드나 Feature 구조를 바꾸지 않는다. 바뀌는 부분은 AI 결과를 사건으로 만드는 ROS 2 판단·관제 adapter 경계다.

### 4.1 책임 경계

```mermaid
flowchart LR
    A[AI model<br/>5 Hz score·behavior class] --> B[decision_node<br/>OBSERVE·CONFIRM·ring buffer]
    B --> C[comm_node<br/>ConfirmedEvent v1·재전송]
    C --> D[Backend<br/>anomaly_events 저장]
```

- AI 모델은 DB에 연결하지 않고 `session_id`, 운영자 결정, 사건 종료 상태를 관리하지 않는다.
- `decision_node`가 위험도 누적, OBSERVE/CONFIRM 전이, 사건 UUID 생성, evidence ring buffer를 소유한다.
- `comm_node`가 ROS 값과 API/ERD 단위 변환, idempotent 재전송을 담당한다.
- Backend가 운영자 결정, outcome, close 시각을 소유한다.

### 4.2 ERD 필드별 소유자

| ERD 필드 | 값의 소유자·규칙 |
|---|---|
| `event_id` | `decision_node`가 확정 순간 UUID를 한 번 생성한다. 재전송에도 같은 값을 사용한다. |
| `session_id` | 순찰 세션을 소유한 comm/Backend가 차량 런타임에 주입한다. 모델 입력으로 사용하지 않는다. |
| `track_id` | mapping이 발급한 세션 내 track instance ID다. 영구 차량 ID로 해석하지 않는다. |
| `confirmed_score` | 확정 순간의 `final_risk`를 0~100으로 저장한다. 원본 AI score는 evidence 안에 0~1로 보존한다. 이후 갱신하지 않는다. |
| `location_label` | 확정 시점 map 좌표를 comm/Backend가 사람이 읽는 위치로 변환한다. |
| `confirmed_at` | DB 저장시각이 아니라 `decision_node`가 확정한 source timestamp다. |
| `operator_decision`, `decided_by_operator_id`, `decided_at` | Backend/관제 소유다. AI가 쓰지 않는다. |
| `outcome`, `closed_at` | Backend 사건 수명주기 소유다. AI가 쓰지 않는다. |
| `confirmation_evidence` | `decision_node`의 ring buffer를 compact JSON으로 만든다. raw sensor나 전체 Feature 배열은 넣지 않는다. |

### 4.3 confirmation_evidence v1

확정 대기시간과 증거 보존시간을 분리한다. 현재 동결된 판단 기준인 `risk ≥ 65`, 관찰 10초 이상, 서로 다른 evidence 2종 이상을 CONFIRM 조건으로 사용한다. ERD 메모의 3분은 확정 지연시간으로 사용하지 않고 **확정 전 증거 ring buffer의 최대 보존시간**으로 사용한다.

```json
{
  "schema_version": "confirmation-evidence-v1",
  "model_version": "<checkpoint-model-version>",
  "observation_started_at": "2026-09-11T10:38:00+09:00",
  "confirmed_at": "2026-09-11T10:38:12+09:00",
  "evidence_codes": ["ZIGZAG", "LANE_CROSS"],
  "summary": {
    "ai_score_at_confirm": 0.73,
    "final_risk_at_confirm": 68.0,
    "peak_ai_score": 0.86
  },
  "timeline": [
    {"offset_ms": -2000, "ai_score": 0.69, "final_risk": 62.0, "codes": ["ZIGZAG"]},
    {"offset_ms": 0, "ai_score": 0.73, "final_risk": 68.0, "codes": ["ZIGZAG", "LANE_CROSS"]}
  ]
}
```

timeline은 변화점, peak, 확정 근처 표본을 중심으로 축약하고 JSON 직렬화 크기를 64 KiB 이하로 제한한다. 전체 5 Hz score와 센서 자료는 로컬 run/S3 산출물로 연결하고 JSONB에 중복 저장하지 않는다.

### 4.4 Backend와 맞춰야 할 ERD 항목

첨부 ERD와 저장소의 `backend/specifications/erd(sql).sql`은 현재 서로 다르다. Backend가 첨부 ERD를 반영할 때 아래 결정을 함께 적용해야 한다.

1. `track_id UNIQUE` 단독 제약을 쓰지 않는다. 최소 `(session_id, track_id)`로 한정하고, 같은 track의 재확정이 필요하면 active event에만 부분 unique를 둔다.
2. 재현 조회를 위해 `model_version VARCHAR(100)`을 top-level column으로 추가한다. `confirmation_evidence` 안에도 동일 값을 보존한다.
3. `confirmed_score`는 최종 위험도 0~100으로 명시하고 AI 원점수 0~1과 구분한다.
4. 확정 event만 저장한다면 SUSPECTED/OBSERVE 상태는 차량 메모리와 로그에만 존재한다. Backend API가 미확정 event 생성을 요구해서는 안 된다.
5. `event_id`를 idempotency key로 사용해 네트워크 재전송이 중복 row를 만들지 않게 한다.
6. `scenario_id`는 데이터셋 manifest와 평가 집계에는 남기되 모델 Feature에는 넣지 않는다. 시나리오 정답 누출을 막는다.

이 항목은 AI 디렉터리 변경과 별개인 동결 계약/DB 변경이다. Backend Story와 AI·SIM·BE 공동 리뷰로 반영한다.

## 5. 내부 계약

각 단계는 다른 단계의 클래스나 내부 파일을 직접 참조하지 않고 `ai/contracts/`의 버전 계약만 주고받는다.

| 계약 | 생산자 | 소비자 | 핵심 내용 |
|---|---|---|---|
| `MappedTrackBatch v1` | fusion_mapping | features, evaluation | 상태 시각, track lifecycle, map 위치·속도·방향, LaneContext, sensor age, covariance, validity |
| `FeatureFrame v1` | features | anomaly, evaluation | 고정 순서 7개 값, `[7]` validity, track/map/model 전처리 버전 |
| `FeatureWindow v1` | anomaly window builder | TCN | `[25,7]` values, 연속성·유효성, window start/end, scaler version |
| `AnomalyPrediction v1` | TCN adapter | decision/evaluation | score, 주요 복원 오차 피처, 보조 행동 분류, evaluated_at, model_version, validity |
| `ConfirmedEvent v1` | decision | comm/Backend | event/session/track ID, confirmed score/time, 위치, compact evidence |

계약 변경 규칙:

- optional field 추가는 minor version, 이름·단위·의미·필수 여부 변경은 major version을 올린다.
- producer와 consumer가 각각 contract fixture를 읽는 테스트를 통과해야 한다.
- 계약 MR은 생산자와 소비자 양쪽 리뷰를 받는다.
- JSON 결측은 `null`, 고정 숫자 타입은 별도 validity/mask로 표현한다. `0`을 결측값으로 쓰지 않는다.

## 6. 디렉터리 구조와 소유권

```text
ai/
├── pyproject.toml
├── README.md
├── contracts/                 # AI 내부 단계 간 버전 계약
│   └── v1/
│       ├── schemas/
│       └── examples/
├── configs/
│   ├── detection/
│   ├── lane/
│   ├── fusion_mapping/
│   ├── features/
│   ├── anomaly/
│   └── pipelines/             # active_model.yaml 단일 활성 기준
├── src/eagleeye_ai/
│   ├── common/                # 시간·좌표·수학, 도메인 정책 금지
│   ├── ingest/                # raw/replay reader와 manifest 검증
│   ├── detection/             # Camera 차량 검출·시각 track
│   ├── lane/                  # 차선 인식·map geometry
│   ├── fusion_mapping/        # 센서 연결·Ego 보정·map track
│   ├── features/              # Frenet Feature와 causal window 전처리
│   ├── anomaly/               # 학습·calibration·추론 core
│   ├── evaluation/            # GT 매칭·지표·리포트
│   └── pipelines/             # 모듈 조립만 담당
├── scripts/                   # 얇은 CLI entrypoint
├── tests/
│   ├── unit/                  # src 구조를 그대로 mirror
│   ├── contracts/             # producer/consumer fixture 호환성
│   ├── integration/           # 작은 synthetic run으로 단계 연결
│   └── fixtures/              # 작고 익명화된 Git 추적 fixture
├── data_catalog/              # dataset manifest·split·checksum만 Git 추적
├── model_catalog/             # model/scaler/config/metric 메타데이터만 Git 추적
├── datasets/                  # 로컬 데이터, Git ignore
│   ├── raw/
│   ├── interim/
│   └── processed/
├── runs/                      # 로컬 실험 결과, Git ignore
├── weights/                   # 로컬 가중치, Git ignore
└── docs/
```

### 6.1 병렬 개발 규칙

| 경로 | 주 소유 역할 | 병합 충돌을 줄이는 규칙 |
|---|---|---|
| `detection/` | 차량 검출·추적 담당 | 출력은 contract 객체로 끝내고 mapping 내부를 import하지 않는다. |
| `lane/` | 차선 담당 | LaneContext geometry를 제공하고 Feature 값을 직접 계산하지 않는다. |
| `fusion_mapping/` | 센서 매핑 담당 | 이상 점수와 Feature 파생값을 계산하지 않는다. |
| `features/` | Feature 담당 | 센서 parser나 tracker를 직접 호출하지 않는다. |
| `anomaly/` | 모델 담당 | MGeo·센서 파일을 직접 읽지 않고 FeatureWindow만 받는다. |
| `evaluation/` | 평가 담당 | GT 사용 코드는 이 경계 안에 두고 운영 pipeline에서 import하지 않는다. |
| `pipelines/` | 통합 담당 | 모듈을 조립하되 계산 로직을 넣지 않는다. |
| `contracts/`, `common/`, `active_model.yaml` | 공유 | 관련 producer/consumer 리뷰 없이는 변경하지 않는다. |

모든 작업은 Story 1개, 담당자 1명, 모듈 1개를 기본으로 한다. 공용 계약 변경이 필요하면 먼저 contract MR을 작게 머지한 뒤 각 담당자가 같은 fixture를 기준으로 자기 모듈을 개발한다. 대용량 샘플 대신 synthetic fixture를 Git에 올려 각 브랜치가 다른 팀원의 로컬 데이터 없이도 테스트되게 한다.

## 7. 데이터·모델 재현 규칙

- 로컬 데이터 루트는 `EAGLEEYE_AI_DATA_ROOT` 환경변수로 덮어쓸 수 있게 하고 기본값만 `ai/datasets`로 둔다.
- manifest에는 절대 경로를 넣지 않는다. `dataset_id`, run 목록, checksum, MORAI build, map/calibration version, scenario/seed, 수집 commit SHA를 기록한다.
- split manifest를 먼저 만들고 그 뒤 window를 생성한다. frame/window 단위 무작위 분할은 금지한다.
- 모델 카탈로그에는 weight 파일 대신 weight checksum·외부 저장 위치·학습 config·dataset/scaler ID·평가 결과를 기록한다.
- 개인 실험 config를 공용 활성 config에 덮어쓰지 않는다. 비교 실험은 별도 파일과 run ID를 사용한다.

## 8. 병합 전 검증 게이트

1. `active_model.yaml`의 `window_seconds × feature_hz == timesteps`가 성립한다.
2. Feature 이름·순서·단위가 schema, fixture, scaler, 모델 metadata에서 일치한다.
3. GT 파일을 제거한 replay에서도 운영 pipeline 출력이 생성된다.
4. 최대 5 tracks에서 새 추론 5 Hz와 track당 p95 80 ms 이내를 측정한다.
5. 누락·track 재발급·차로 변경 fixture에서 mask와 window reset 정책을 검증한다.
6. `/ai/anomaly` score 범위, evidence code, model version, timestamp를 contract test로 검사한다.
7. ConfirmedEvent 재전송이 같은 `event_id`로 DB 한 건만 생성되는지 통합 검증한다.

정확도·임계값 변경은 validation 결과가 있어야 한다. 측정하지 않은 성능은 `NOT_TESTED`, 데이터가 부족한 평가는 `BLOCKED_DATA`로 기록한다.

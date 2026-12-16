# Eagle Eye 프론트엔드

Vue 3, TypeScript, Vite로 만든 자율순찰 관제 화면이다. 이 문서는 현재 라우터에서 접근 가능한 구현을 기준으로 한다. 백엔드 계약의 전체 기능 목록이 아니다. 화면별 배치와 상호작용은 [UI/UX 구현 현황](./UI_UX_README.md)에 정리했다.

## 실행과 검증

- 요구 환경: Node.js `^22.18.0 || >=24.12.0`, pnpm
- 설치: `pnpm install --frozen-lockfile`
- 개발 서버: `pnpm dev`, 기본 주소 `http://localhost:5173`
- 타입 검사: `pnpm run type-check`
- 단위 테스트: `pnpm run test:unit -- --run`
- 프로덕션 빌드: `pnpm run build`
- 린트 확인 시 `pnpm run lint`는 자동 수정을 수행하므로 변경 사항을 먼저 확인한다.

Vite는 `/api`를 `http://localhost:3000`으로 프록시한다. REST 기본 경로는 `VITE_API_BASE_URL` 또는 `/api/v1`이다. 현재 `.env.development`는 `VITE_USE_MOCK_AUTH=true`이므로 개발 서버에서는 백엔드가 아닌 프론트 모의 데이터를 사용한다. 실제 백엔드 연동을 확인하려면 `VITE_USE_MOCK_AUTH=false`로 바꾸고 개발 서버를 다시 시작해야 한다. 운영 빌드에서는 모의 인증이 활성화되지 않는다.

## 현재 화면

| 경로 | 구현 |
| --- | --- |
| `/login` | 로그인, 토큰 저장, 로그인 상태 복원 |
| `/` | 메인 대시보드. 활성 순찰이 있으면 `현황 보기`, 없으면 `순찰 시작하기` 표시 |
| `/?view=monitoring` | 순찰 중 영상과 지도, 순찰 차량 현황, 주변 차량 또는 이상 알림 상세 로그 |
| `/patrol/setup` | 순찰 경로와 차량 선택, 시작 확인 |
| `/patrol/history` | 순찰 목록, 세션 상세, 사건과 명령 이력 |

`/patrol/monitoring`과 `/events/:eventId`는 현재 별도 화면이 아니라 `/`로 리다이렉트된다. 로그인 후 활성 순찰이 있어도 대시보드를 먼저 보여주며, 순찰 설정에서 시작하면 `/?view=monitoring`으로 이동한다. 시스템 설정 화면과 `/settings` 라우트는 제거했다.

## 데이터 연결

- 인증: `POST /auth/login`, `GET /auth/me`. JWT는 `sessionStorage`의 `eagleeye_access_token`에 저장하고 REST 요청에 Bearer 토큰으로 첨부한다.
- 순찰: 활성 세션, 경로, 차량, 시작, 종료, 이력은 `src/services/patrol.ts`의 REST 호출을 사용한다. 모의 인증 시에는 같은 서비스의 프론트 모의 데이터를 사용한다.
- 이상 알림: 사건 상세, 철회, 현장 출동, 현장 인계는 `src/services/anomaly.ts`를 사용한다. 알림 팝업을 닫아도 사건은 처리되지 않으며, 열린 사건은 차량 현황의 미처리 알림에서 다시 열 수 있다.
- 실시간: `src/services/monitoring.ts`가 Socket.IO `/ws/monitoring`에 연결한다. 현재 활성 화면은 `monitoring.snapshot`, `target.risk_updated`, `anomaly.confirmed`와 차량 연결 상태 변경을 반영한다. `session.updated`와 `command.updated`는 종료 상태 확인에 사용한다. 다른 서버 이벤트 전체를 처리하는 것은 아니다.
- 종료: 일반 종료는 확인 팝업을 거쳐 차량에 `STOP_PATROLLING` 복귀 명령을 요청한다. 명령 접수만으로 순찰이 끝난 것으로 표시하지 않고, `GET /vehicle-commands/:commandId`를 3초 간격으로 확인해 완료 후 대기 화면으로 전환한다. 대기 중에는 종료 버튼에 로딩 표시와 `종료 요청 중`만 보여주며 순찰 상태는 `순찰 중`으로 유지한다. 30초 안에 완료되지 않거나 명령이 실패하면 `종료 요청에 실패했습니다.`라는 붉은 강조 효과의 작은 반투명 알림을 3초간 표시하고 버튼을 `종료 요청`으로 바꾼다. 프론트 타임아웃은 세션을 비정상 종료로 변경하지 않으며 활성 순찰과 차량 점유 상태도 유지한다. 차량이 완료 결과를 보내지 않는 배포 환경 문제는 [백엔드 후속 점검](./BACKEND_FOLLOWUP.md)을 참고한다.
- 연결 상태: 초기 차량 응답과 실시간 `vehicle.connection_changed`를 사용해 `ONLINE`, `DEGRADED`, `OFFLINE`을 각각 정상 연결, 연결 불안정, 연결 끊김으로 표시한다.
- 이상 점수: 상세 로그의 현재 점수는 동일한 `track_id`와 차량 코드의 `target.risk_updated`에서 갱신한다. 10초간 새 값이 없으면 `신호 대기`로 전환한다. 그래프는 사건 상세 API의 저장된 `confirmation_evidence.timeline`이며 실시간 그래프가 아니다.
- 영상: 차량 응답에 `stream_url`이 있으면 WHEP로 WebRTC 영상을 연결한다. 스트림이 없거나 연결에 실패하면 대기 또는 오류 상태를 표시한다. 모의 환경의 개발용 영상 영역은 실제 영상이 아니다.
- 지도: 외부 SDK를 쓰지 않고 `/maps/sangam.json` 정적 데이터를 Canvas로 그린다. `route_points`가 있으면 순찰 경로를 표시한다. 현재 활성 화면은 차량 텔레메트리 좌표를 지도에 연결하지 않으므로 차량 현재 위치 표시는 아직 구현되지 않았다.
- 탐지 위치: 사건의 `location_label` 문자열을 표시하고 값이 없으면 경로명을 대신 표시한다. 정확한 GPS 좌표로 계산한 위치가 아니다.
- 최근 알림: 브라우저 `localStorage`에 최대 5건을 보관한다. 브라우저별 기록이며 서버의 전체 사건 이력과 다르다.
- 이력 상세: 순찰 목록을 선택하면 화면 중앙에 각진 흰색 반투명 상세창을 열고, 굵은 글씨와 구분선으로 세션, 사건, 명령 이력을 보여준다.
- 이력 표시명: 원본 세션 UUID 대신 `순찰일_시작시간_순찰루트명_순찰기록` 형식의 읽기 쉬운 이름을 목록에 표시한다. 실제 UUID는 조회 식별자로 유지하고, 검색은 표시명과 UUID를 모두 지원한다.
- 이력 담당자: 세션 목록과 상세 응답의 `operator_name`을 사용한다. 로그인한 계정이 아닌 담당자의 기록도 이름으로 표시하며, 이름이 없는 이전 백엔드 응답은 `담당자 정보 없음`으로 표시한다. 모든 담당자 이름을 보려면 이번 프론트와 백엔드를 함께 배포해야 한다.

## 정리 대상과 주의점

현재 라우터에서 사용하지 않는 이전 구현이 저장소에 남아 있다. `PatrolMonitoringView.vue`는 이전 관제 화면이며 해당 화면의 테스트에서 직접 import한다. `FeaturePlaceholderView.vue`와 그 안에서 쓰는 `AppHeader.vue`도 현재 라우트에서는 사용하지 않는다. `/maps/k-city.json`은 현행 상암 지도에서 참조하지 않는다. 활성 화면의 일부 CSS에는 이전 레이아웃 선택자와 후속 덮어쓰기 규칙이 공존한다. 정적 검사에서는 `MGeoMapCanvas.vue`의 미사용 `viewWidth` 변수 한 건이 확인됐다. 또한 빌드에 포함되는 흰색 로고 PNG가 약 1.34 MB이므로 이미지 최적화 후보이다. 이들은 현재 화면의 근거로 취급하지 않으며, 파일 삭제와 CSS 통합은 관련 테스트와 참조를 확인한 후 진행해야 한다. 이번 문서 개정에서는 삭제하거나 리팩터링하지 않았다.

## 관련 문서

- [UI/UX 구현 현황](./UI_UX_README.md)
- [REST, WebSocket 계약](../docs/spec/14-API계약.md), 백엔드 계약 기준
- [관제 웹 배포](../docs/spec/15-관제웹-배포.md)

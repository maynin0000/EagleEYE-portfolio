# Story 167 운영 배포 구성 검증

검증일: 2026-09-16. 대상: `chore/S15P21A205-167-ec2-deployment`.
아래 로컬 검사는 개발 PC에서 직접 실행했다. EC2 검사는 운영자가 실행한 출력과 확인 결과를 전달받아 기록했다. 이 문서를 작성하면서 EC2에 직접 접속하지는 않았다.

## 검증 환경

Windows Docker Desktop의 Linux 컨테이너, 운영 Node 22 이미지, PostgreSQL 16,
Nginx HTTPS 프록시. Compose project는 `eagleeye-167-check`로 분리했다.
로컬 검사는 기존 개발 DB나 EC2에서 실행하지 않았다.
시험용 공개 포트는 localhost 18067/18467이며 DB/API 포트는 공개하지 않았다.
로컬에서 생성한 1일짜리 시험 인증서를 신뢰 저장소에 추가하여 검사했으며 TLS 검증을 끄지 않았다.

## 통과한 검사

| 검사 | 결과 |
|---|---|
| 운영 Compose 문법 검사 | 통과 |
| Node 22 운영 이미지 빌드 및 TypeScript 타입 검사 | 통과 |
| DB/API 컨테이너 healthcheck | healthy |
| 신규 운영 DB 초기화 | 계정 0개로 시작, 차량 1대·루트 5개 |
| 운영 관제 계정 생성 | 테스트 계정 생성 성공 |
| 같은 계정 생성 재실행 | 기존 비밀번호·활성 상태 보존 |
| HTTPS health / DB health | 200, success=true |
| HTTPS 로그인·내 정보·루트·차량 조회 | 통과 |
| 인증 없는 조회 | 401 |
| 개발 계정 operator01 로그인 | 401 |
| 운영 REST Mock 경로 | 404 |
| Nginx 경유 관제 Socket.IO | WebSocket 및 HTTP polling 인증·snapshot 통과 |
| 차량 Socket.IO | 잘못된 토큰 거절, 올바른 토큰 접속·heartbeat 전송 |
| HTTP 리다이렉트 | HTTPS로 308 |
| 인증서 최초 발급용 Nginx | 설정 검사 통과, 일반 API 경로 503 |
| DB/API 외부 공개 포트 | Docker PortBindings가 모두 빈 객체 |
| 비밀 설정 생성 | 파일 권한 600, 재실행 시 덮어쓰기 거절 |
| 셸 스크립트 | bash -n 통과 |
| Git 비밀파일 제외 | .env.production, .deploy-test, backups 제외; 예시 파일은 추적 가능 |
| DB 백업 및 별도 DB 복원 | pg_dump/pg_restore 성공, 계정 1개·루트 5개 확인 |
| DB/API 재시작 및 API 이미지 교체 후 | HTTPS·로그인·snapshot 재검사 통과 |
| 전체 회귀 테스트 | 9/9 통과, 실패 0 (별도 eagleeye_regression DB) |
| npm audit --omit=dev | 검사 시점 알려진 취약점 0건 |

의존성 검사에서 발견한 Express/qs 중간 등급 취약점은 package.json의 호환 범위 안에서
lockfile을 갱신하여 해소했다(Express 4.22.3, qs 6.16.0). 메이저 버전 변경은 없다.

회귀 테스트는 builder 이미지의 의존성과 실제 PostgreSQL을 사용해
`node tests/run-session-tests.cjs`로 실행했다. 운영 프록시 검사는
`node tests/deployment-smoke.cjs`로 수행했다.

## EC2 수동 배포 확인 — 운영자 실행·보고

| 항목 | 확인 내용 |
|---|---|
| 운영 DB/API | `dc ps` 출력에서 두 컨테이너가 각각 healthy, 5432/3000은 컨테이너 내부 포트로 표시 |
| 운영 계정 | 개발 기본 계정 대신 별도로 정한 관제 계정 생성 완료 메시지 확인. 로그인 ID·비밀번호는 기록하지 않음 |
| UFW | `active`, SSH 22·HTTP 80·HTTPS 443 허용 출력 확인 |
| Nginx | `nginx -t`의 `syntax is ok` 및 `test is successful` 출력 확인 |
| HTTPS 외부 접근 | 운영자가 자기 PC 브라우저에서 `/health`, `/health/db`를 인증서 경고 없이 확인했다고 보고 |
| API 및 독립 Mock | 운영자가 로그인·차량·루트 조회 후, PC Mock 연결과 순찰 시작을 확인했다고 보고 |
| 순찰 완료 | 운영자가 세션 `RUNNING`, 차량 `PATROLLING`, 종료 후 세션 `COMPLETED`를 확인했다고 보고 |
| 인증서 갱신 연습 | Certbot 출력의 `all simulated renewals succeeded`, Nginx 설정 검사·reload 성공 확인 |
| 자동 갱신 예약 | 운영자가 timer의 `enabled`·`active`를 확인했다고 보고 |

이 검증은 **백엔드 수동 배포**의 확인이다. 아직 develop 머지와 자동 배포를 뜻하지 않는다.

## 아직 확인하지 않은 것

- 프론트 화면과 다른 팀원 PC에서의 통합 사용.
- EC2 운영 DB의 백업 파일을 별도 저장소에 보관하고 복구해 보는 실습. 로컬의 별도 DB 복원 시험과 구분한다.
- 실제 MORAI 제어, SQLite 영속 중복 방지, 영상, 장애 후 실제 차량 상태 정합성.
- develop 머지 후 EC2 갱신, Jenkins/GitLab CI를 이용한 자동 배포.

위 항목을 백엔드 수동 배포 성공으로 대체하지 않는다. Story 167은 MR 검토·develop 머지 전까지 진행 중이다.
검증용 컨테이너는 검증 종료 후 정지·제거하며 DB/인증서 볼륨은 보존한다.

# S15P21A205

> **포트폴리오 공개용 사본입니다.** SSAFY 특화 프로젝트(6인 팀)의 원본 저장소는 비공개이고, 여기에는 커밋 기록 없이 최종 기준 코드만 올렸습니다.
> 본인 담당: 관제 백엔드 설계(REST API·실시간 채널·순찰/사건/출동 기록과 중복 방지 DB 제약), Jenkins·Docker 자동 배포와 AWS EC2 서버 운영, 차선 기준 주행 특징과 시계열 이상탐지 모델.
> MORAI 지도 데이터(`morai/`)와 MORAI 예제 코드, 제출용 문서(`exec/`)는 라이선스와 공개 범위 때문에 제외했습니다.

음주 의심 차량 조기 발견 · 현장 인계 지원 자율주행 순찰 플랫폼

## 구성

| 디렉터리 | 내용 | 실행 위치 |
|---|---|---|
| [ros2/](ros2/README.md) | 차량 SW (ROS 2 Humble) — 인지·판단·제어·관제연동·시나리오 | 로직 기계(인지 · AI 포함) |
| `morai/` (공개본 제외) | MGeo 맵 데이터 — 주행 기준선·좌표 변환의 기준 | 참조 데이터 |
| [ai/](ai/README.md) | 모델 학습 · 연구 (ROS 런타임 코드 아님) | 학습 GPU 서버 |
| [backend/](backend/README.md) | 관제 서버 (Node.js · PostgreSQL) | AWS EC2 |
| [frontend/](frontend/README.md) | 관제 웹 (Vue 3, TypeScript, Vite), [현재 UI/UX](frontend/UI_UX_README.md) | 개발 서버 또는 배포 호스트 |
| [tools/](tools/morai-grpc-tester/README.md) | 개발용 도구 — MORAI SIM gRPC 메시지 테스터 | 로컬 |

시뮬레이터(MORAI SIM 26.R1.H3)는 Windows 기계에서 따로 돌린다. 지금 배치(시뮬 · 로직 두 기계 + EC2)는 [기획서 §3](docs/프로젝트-기획서.md), 명세의 3대 배치 계획은 [§2.2](docs/spec/02-아키텍처.md).

## 문서

- **기획서 — 지금 기준을 한 곳에**: [docs/프로젝트-기획서.md](docs/프로젝트-기획서.md) · 문서 목록은 [docs/README.md](docs/README.md)
- 시스템 명세서(계획): [docs/spec/](docs/spec/README.md) — v0.8 초안
- 시스템 아키텍처(설계 배경·대안 비교): [docs/architecture/](docs/architecture/시스템아키텍처.md)
- Git 작업 규칙: [docs/git_convention.md](docs/git_convention.md)
- 지라(Epic/Story) 작성 규칙: [docs/jira_convention.md](docs/jira_convention.md)
- Story 192 ROS 카메라 WebRTC·ICE-TCP 전환 및 성능 기록:
  [ros2/eagleeye_video_bridge/README.md](ros2/eagleeye_video_bridge/README.md)

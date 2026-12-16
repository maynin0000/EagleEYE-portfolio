# Git 작성 / 사용 가이드

## 0. 구조

```
Epic ─ 기능 영역. 사용자 시나리오를 여기에 적음
 └ Story ─ 담당자 1명의 작업 단위

Story 1개 = 담당자 1명 = 분야 1개 = 브랜치 1개 = MR 1개
```

Story와 Epic에 대한 상세 규칙은 [jira_convention.md](jira_convention.md) 참고.

리포지토리는 파트별 영역으로 나뉜다. 한 브랜치는 원칙적으로 **한 영역만** 건드린다.

| 디렉터리 | 내용 | 분야 |
|---|---|---|
| [`ros2/`](../ros2/) | 차량 SW (ROS 2 Humble 워크스페이스) | SIM |
| [`morai/`](../morai/) | MGeo 맵 데이터 (MORAI 설치본에서 추출) | SIM |
| [`ai/`](../ai/) | 모델 학습 · 실험 · 가중치 산출 | AI |
| [`backend/`](../backend/) | 관제 서버 (Node.js + Socket.IO) | BE |
| [`frontend/`](../frontend/) | 관제 웹 (React + Vite) | FE |
| [`docs/`](.) | 시스템 명세서, 컨벤션, 학습일지 | DOCS |
| 리포지토리 루트 | 디렉터리 골격, 훅, `.gitignore`, CI, docker compose | INFRA |

발표자료 · UCC · 포트폴리오 등 **제출 산출물(PT)** 은 아직 리포지토리에 자리를 잡지 않았다. 파일로 관리하기로 하면 위치를 먼저 정하고 이 표에 추가한다.

---

## 1. 세팅 (클론 후 1회)

**Git Bash 또는 PowerShell**에서 아래 4줄 실행. cmd(명령 프롬프트)는 마지막 줄이 깨지므로 금지.

```bash
git config core.hooksPath .githooks
git config --global push.autoSetupRemote true
git config --global alias.mrp "push -o merge_request.create -o merge_request.target=develop -o merge_request.merge_when_pipeline_succeeds -o merge_request.remove_source_branch"
git config --global alias.start '!f() { git switch develop && git pull && git switch -c $1/S15P21A205-$2-$3; }; f'
```

- 마지막 줄은 **작은따옴표 그대로**. 큰따옴표로 바꾸면 `$1`이 사라져 별칭이 깨진다
- `git config core.hooksPath` 실행 시 `.githooks` 가 나오면 정상
- `user.name` / `user.email` 은 GitLab 프로필과 일치해야 지라에 본인 활동으로 기록된다
- Git 2.37 이상 필요

**Windows / Ubuntu 혼용 팀이므로 줄바꿈에 주의한다.** 셸 스크립트가 CRLF로 저장되면 Ubuntu(PC-A/PC-B)에서 `bad interpreter` 로 실행되지 않는다. `.githooks/**` 와 모든 `.sh` · `.bash` 는 [`.gitattributes`](../.gitattributes)로 LF가 강제되므로, `ros2/` 등에 새 스크립트를 추가할 때 줄바꿈을 신경 쓸 필요는 없다.

**다른 확장자의 실행 스크립트를 추가하면 `.gitattributes` 에 규칙을 먼저 넣는다.** Windows 쪽은 보통 `core.autocrlf=true` 라, 규칙이 없으면 체크아웃 때 CRLF로 바뀐다.

---

## 2. 브랜치

```
master    시연/릴리즈용
develop   통합 브랜치. 모든 작업의 목적지
{type}/*  작업 브랜치. 항상 develop에서 분기
```

```
{type}/{이슈키}-{영문-slug}

feat/S15P21A205-45-lane-deviation
fix/S15P21A205-51-morai-bridge-timeout
```

- type : `feat` `fix` `refactor` `test` `chore` `docs` `style` — 커밋과 동일한 7개
- slug는 소문자 영문 + 하이픈
- **반드시 Story 키로 만든다. Epic 키 금지**
- 생성은 `git start <type> <번호> <slug>` 한 줄로 (develop 최신화 포함)

훅이 강제하는 것

- develop, master 에서는 **커밋 자체가 거부된다**
- 브랜치명이 형식에 안 맞으면 커밋이 거부된다

---

## 3. 커밋

```
{이슈키} {type}({scope}): {한글 요약}

S15P21A205-45 feat(perception): 차선 횡편차 산출 로직 추가
```

- **이슈 키는 훅이 자동으로 붙인다. 직접 쓰지 않는다**
- type : 브랜치와 동일한 7개 · `(scope)`는 선택
- 형식이 틀리면 커밋이 거부된다
    - type 또는 콜론(`:`) 누락 거부
    - 설명 5자 미만 거부
    - `수정` `작업` `업데이트` 로 끝내면 거부
    - 마침표로 끝내면 거부
- 머지 커밋(`Merge ...`)과 리버트(`Revert ...`)는 검사 대상이 아니다
- 동작을 확인한 시점마다 커밋. Story당 3~7개가 정상
- 하루 마무리 전 반드시 push

### 3.1 type

| type | 사용 시점 |
|---|---|
| `feat` | 기능 추가 (노드·API·화면·모델 학습 스크립트) |
| `fix` | 버그 수정 |
| `refactor` | 동작 변화 없는 구조 개선 |
| `test` | 테스트·rosbag 회귀 스크립트 추가·수정 |
| `chore` | 빌드·의존성·설정·훅·CI |
| `docs` | 문서, 명세서, 학습일지 |
| `style` | 포맷·린트 (동작 변화 없음) |

### 3.2 scope

`(scope)`는 **어느 모듈을 건드렸는지**를 나타낸다. 선택이지만, 아래 목록에 있는 작업이면 붙인다. ROS 패키지는 `eagleeye_` 접두어를 뗀 이름을 그대로 쓴다.

| 분야 | scope | 대상 |
|---|---|---|
| SIM | `msgs` | `eagleeye_msgs` — **양 팀 공용, 변경 시 리뷰 필수** |
| SIM | `perception` | 인지 노드 |
| SIM | `decision` | 판단 노드 (상태머신 · 위험도) |
| SIM | `control` | 제어 노드 |
| SIM | `comm` | 관제 연동 노드 |
| SIM | `scenario` | NPC 이상주행 시나리오 (SC-00~06, Ghost NPC) |
| SIM | `bringup` | launch, param yaml, 순찰 경로 waypoint |
| SIM | `morai` | MORAI 어댑터(`morai_io`), 브리지, 맵 |
| AI | `anomaly` | 이상주행 판정 — 모델 및 `eagleeye_anomaly` 노드 |
| AI | `detect` | 차량 검출 · 추적 (YOLOv8 + ByteTrack) |
| AI | `lane` | 차선 세그멘테이션 |
| AI | `dataset` | 데이터셋 수집 · 라벨 · 전처리 |
| AI | `eval` | 성능 측정, baseline 비교표 |
| BE | `api` | REST 엔드포인트 |
| BE | `ws` | Socket.IO 실시간 채널 |
| BE | `db` | 스키마 · 마이그레이션 · 쿼리 |
| BE | `auth` | JWT · 차량 토큰 · 권한 |
| BE | `media` | S3 클립 업로드 · presigned URL |
| FE | `dashboard` | 관제 대시보드 |
| FE | `event` | 이벤트 목록 · 상세 |
| FE | `map` | 지도 · 마커 · 궤적 |
| FE | `video` | 영상 뷰어 · bbox 오버레이 |
| INFRA | `repo` | 디렉터리 골격, `.gitignore`, `.gitattributes`, 커밋 훅 |
| INFRA | `deploy` | Docker, docker compose, CI, EC2 |
| DOCS | `spec` | 시스템 명세서 |
| DOCS | `ai` | AI 모델 내부 설계 문서 (`docs/ai/`) |
| DOCS | `learning-log` | 개인 학습일지 |
| PT | `pt` | 발표자료, UCC, 포트폴리오, 제출 산출물 |

예)

```
S15P21A205-31 feat(scenario): SC-03 지그재그 궤적 파라미터 추가
S15P21A205-47 feat(ws): 텔레메트리 중계 채널 구현
S15P21A205-52 fix(decision): ABORT 전이 후 순찰 경로 미복귀 문제 해결
S15P21A205-60 docs(spec): ICD v1.0 QoS 항목 보강
S15P21A205-24 chore(repo): 파트별 디렉터리 골격 추가
```

### 3.3 커밋하지 않는 것

Git 리포지토리에 넣지 않는다. 필요하면 팀 공유 드라이브나 S3로 전달하고, 경로만 문서에 남긴다.

- 모델 가중치 (`*.pt`, `*.onnx`, `*.engine`) — `model_version` 문자열로 추적한다
- rosbag (`*.bag`, `*.db3`), 캡처 영상, 이벤트 클립
- MORAI 시뮬레이터 · 런처 설치물
- `.env`, AWS 키, JWT 시크릿 — **한 번 커밋되면 히스토리에서 지우기 어렵다**

> **MGeo 맵 데이터([`morai/MGeoData/`](../morai/))는 예외로 커밋한다.** 주행 기준선을 링크
> 기하에서 다시 만들 때([`mgeo_path.py --dump`](../tools/morai-grpc-tester/scenarios/mgeo_path.py)) 원본이 필요하고,
> 팀원마다 MORAI 설치본에서 직접 복사하게 하면 맵 판본이 갈린다. 맵이 바뀔 때만 갱신된다.

---

## 4. MR

**develop (일상 작업)**

```bash
git mrp
```

이 한 줄로 push → MR 생성 → 자동 머지 → 원격 브랜치 삭제까지 끝난다.

**squash는 쓰지 않는다.** 커밋을 뭉개면 브랜치의 커밋이 develop에 하나로 합쳐지는데, 그 합쳐진 메시지는 GitLab 서버에서 만들어지므로 [커밋 훅](../.githooks/)을 거치지 않는다. 이슈 키 자동 부착도 형식 검사도 걸리지 않아 develop 히스토리가 3의 형식을 벗어난다. squash를 끄면 훅을 통과한 커밋이 그대로 남고, "동작을 확인한 시점마다 커밋"(3)한 기록도 보존된다.

> GitLab 프로젝트 설정에서도 꺼야 한다 — `Settings → Merge requests → Squash commits when merging` 을 **Allow** 또는 **Do not allow** 로 둔다. `Require` 로 되어 있으면 MR 생성 화면에서 체크가 잠겨 위 별칭과 무관하게 squash된다.

아래 경우는 `git push` 로 올리고 MR을 직접 만들어 **리뷰어를 지정한다.**

- **동결 대상 변경** — `eagleeye_msgs` / [토픽 ICD](spec/06-토픽인터페이스ICD.md) / [API 계약](spec/14-API계약.md) / [AI 계약](spec/12-AI계약.md).
  차량·AI·관제가 동시에 깨지는 지점이므로 **관련된 양쪽 파트 리뷰 필수**
- DB 스키마 · Prisma 마이그레이션 변경
- `eagleeye_bringup` launch·param, `docker-compose`, CI 등 공통 설정 변경
- 다른 사람 코드를 건드린 경우

**master (시연/릴리즈)**

- 수동 머지, 리뷰어 1명 이상
- 제목 : `[S15P21A205-45] [BE] 이벤트 생성 API 구현`
- 머지 후 태그를 찍는다 (`v1.0`)
- 마일스톤(M1~M3) 시점에만 머지한다

MR 머지 시 지라 상태가 자동 전환된다. 자세한 내용은 [jira_convention.md](jira_convention.md) 참고.

---

## 5. 요약

```bash
# 세팅 (클론 후 1회, Git Bash/PowerShell)
git config core.hooksPath .githooks
git config --global push.autoSetupRemote true
git config --global alias.mrp "push -o merge_request.create -o merge_request.target=develop -o merge_request.merge_when_pipeline_succeeds -o merge_request.remove_source_branch"
git config --global alias.start '!f() { git switch develop && git pull && git switch -c $1/S15P21A205-$2-$3; }; f'

# 1. 브랜치 생성
git start feat 45 lane-deviation

# 2. 커밋 (이슈 키는 자동)
git add .
git commit -m "feat(perception): 차선 횡편차 산출 로직 추가"

# 3. push + MR + 자동 머지
git mrp

# 4. 정리
git switch develop
git pull
git branch -d feat/S15P21A205-45-lane-deviation
```

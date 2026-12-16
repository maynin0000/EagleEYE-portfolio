# 로컬 실행 가이드

서버(`api`)와 DB(`db`)를 Docker로 한 번에 띄운다. Node.js나 PostgreSQL을 컴퓨터에 직접 설치하지 않아도 된다.

## 준비물

- Docker Desktop (실행 중이어야 한다)
- Git

## 처음 한 번만

```bash
cd backend
cp .env.example .env
docker compose up -d --build
```

> 세 줄 모두 **VS Code 터미널**(`Ctrl` + `` ` ``)에 친다. Docker Desktop은 켜 둔 상태여야 한다.

`docker compose up` 한 줄이 하는 일은 네 가지다.

1. PostgreSQL 16 컨테이너를 띄운다.
2. **볼륨이 비어 있으면** `db/init/*.sql`을 번호 순서대로 실행한다. 테이블 13개, `updated_at` 트리거, 개발용 기본 데이터가 이때 만들어진다.
3. DB가 `healthy` 가 될 때까지 기다린다.
4. 그다음에 API 서버 컨테이너를 띄운다.

## 명령을 어디에 치는가

**VS Code 안의 터미널**에 친다. `Ctrl` + `` ` `` (숫자 1 왼쪽의 백틱) 을 누르면 아래쪽에 열린다.
터미널 앞에 표시된 폴더가 `backend` 인지 먼저 확인한다. 아니면 `cd backend` 를 친다.

VS Code가 필수는 아니다. PowerShell·Windows Terminal·Git Bash 어디서 쳐도 똑같이 동작한다.
VS Code는 편집기와 터미널이 한 창에 있어서 편할 뿐이다.

**Docker Desktop은 실행 중이어야 한다.** 명령은 Docker Desktop에게 일을 시키는 것이라,
Docker Desktop이 꺼져 있으면 `cannot connect to the Docker daemon` 이 뜬다.
Docker Desktop 자체에는 아무것도 입력하지 않는다. 켜 두기만 한다.

## 잘 떴는지 확인

가장 확실한 방법은 **브라우저 주소창에 `http://localhost:3000/health` 를 넣는 것**이다.

터미널로 확인한다면 Windows PowerShell 에서는 `curl` 이 아니라 **`curl.exe`** 를 쓴다.
PowerShell의 `curl` 은 `Invoke-WebRequest` 의 별칭이라 결과가 다르게 나온다.

```bash
curl.exe -s http://localhost:3000/health
```

```json
{"success":true,"data":{"status":"ok","service":"eagleeye-backend","checkedAt":"..."}}
```

DB까지 확인하려면 아래를 부른다. `publicTableCount` 가 6이면 정상이다.

```bash
curl.exe -s http://localhost:3000/health/db
```

> Git Bash·macOS·Linux 에서는 그냥 `curl` 로 쓰면 된다. `.exe` 는 Windows PowerShell 전용 회피책이다.

## 매일 쓰는 명령

| 하고 싶은 것 | 명령 |
|---|---|
| 켜기 | `docker compose up -d` |
| 끄기 (데이터 유지) | `docker compose down` |
| 서버 로그 보기 | `docker compose logs -f api` |
| DB 로그 보기 | `docker compose logs -f db` |
| DB에 SQL 직접 실행 | `docker compose exec db psql -U eagleeye -d eagleeye` |
| 컨테이너 안에 들어가기 | `docker compose exec api sh` |
| **DB 완전 초기화** | `docker compose down -v` 후 `docker compose up -d` |

`src/` 아래 `.ts` 파일을 저장하면 서버가 **자동으로 재시작**된다. 컨테이너를 다시 띄울 필요 없다.

## 개발용 계정

| login_id | password | role |
|---|---|---|
| `operator01` | `eagleeye1234` | OPERATOR |
| `operator02` | `eagleeye1234` | ADMIN |

`db/init/03_seed.sql`에 있다. **운영 환경에는 올리지 않는다.**

고정 UUID도 함께 넣어 뒀다. FE·AI·로직 팀이 개발 중에 그대로 하드코딩해 쓸 수 있다.

| 대상 | UUID |
|---|---|
| operator01 | `00000000-0000-4000-8000-000000000001` |
| 순찰 1호차 (PV-001) | `00000000-0000-4000-8000-000000000101` |
| 순찰 2호차 (PV-002) | `00000000-0000-4000-8000-000000000102` |
| ROUTE-A | `00000000-0000-4000-8000-000000000201` |
| ROUTE-B | `00000000-0000-4000-8000-000000000202` |

## 자주 막히는 곳

### 포트가 이미 쓰이고 있다고 나온다

`.env`에서 `PORT` 또는 `POSTGRES_PORT` 값을 바꾼다. 로컬에 PostgreSQL을 따로 깔아 뒀다면 5432가 겹친다.

### 패키지를 추가했는데 컨테이너가 `not found` 라고 한다

`node_modules`는 익명 볼륨에 들어 있어서 이미지를 다시 빌드해도 옛날 것이 남는다. 볼륨까지 새로 만든다.

```bash
docker compose up -d --build --force-recreate --renew-anon-volumes api
```

### `db/init/*.sql`을 고쳤는데 반영이 안 된다

init 스크립트는 **볼륨이 비어 있을 때 딱 한 번만** 실행된다. 이미 만들어진 DB에는 다시 돌지 않는다.

```bash
docker compose down -v
docker compose up -d
```

`-v`는 DB 데이터를 전부 지운다. 지워도 되는지 확인하고 쓴다.

### 코드를 고쳐도 서버가 재시작되지 않는다

컨테이너는 `dev:docker` 스크립트로 뜬다. nodemon 폴링 방식이라 Windows에서도 동작한다. `docker compose logs -f api`에 `[nodemon] restarting due to changes...`가 찍히는지 본다.

## ERD를 바꿨을 때

정본은 `명세서 모음/specifications/erd(sql).sql`이다. 순서대로 한다.

1. 명세서의 `erd(sql).sql`을 고친다.
2. `backend/db/init/01_schema.sql`에 복사한다. 파일 맨 위 주석 블록은 그대로 둔다.
3. `docker compose down -v && docker compose up -d` 로 DB를 새로 만든다.
4. `npm run db:pull` 로 `prisma/schema.prisma`를 다시 만든다.
5. `npm run db:generate` 로 타입을 갱신한다.

`prisma/schema.prisma`의 `model` 블록은 **손으로 쓰지 않는다.** 항상 DB에서 읽어 온다.

> Prisma는 `CHECK` 제약을 스키마 파일에 표현하지 못한다. `db pull` 할 때 경고가 뜨는 것은 정상이며, 제약 자체는 DB에 그대로 살아 있다.

## 파일 구조

```
backend/
├── docker-compose.yml      api + db 를 함께 정의
├── Dockerfile              dev / prod 2단계 빌드
├── .env.example            환경변수 서식 (.env 는 커밋하지 않는다)
├── db/init/                DB 최초 기동 시 자동 실행
│   ├── 01_schema.sql         테이블 13개 (erd(sql).sql 복사본)
│   ├── 02_triggers.sql       updated_at 자동 갱신
│   └── 03_seed.sql           개발용 계정·순찰차·루트
├── prisma/schema.prisma    db pull 로 자동 생성
├── docker/entrypoint.dev.sh
└── src/
    ├── index.ts            서버 시작·종료
    ├── app.ts              라우터 등록, 404·에러 처리
    ├── config/env.ts       환경변수 읽기
    ├── lib/prisma.ts       Prisma 클라이언트 (앱 전체에서 하나)
    └── routes/health.ts    GET /health, GET /health/db
```

## 다음에 할 일

API 명세서 §14 구현 순서를 따른다. 라우터는 `src/app.ts`의 주석 자리에 붙인다.

라우트 하나를 만들 때는 3층으로 나눈다.

- `routes/` — 경로와 HTTP만 다룬다.
- `services/` — 검증과 업무 규칙. 명세서 §13의 구현 규칙이 여기 들어간다.
- `repositories/` — Prisma로 DB에 넣고 꺼낸다.

## 구현된 API

지금 동작하는 것. 나머지는 `specifications/api명세서_정리.md` §9 순서대로 붙인다.

| 기능 | 요청 |
|---|---|
| 로그인 | `POST /api/v1/auth/login` |
| 내 정보 | `GET /api/v1/auth/me` |
| 순찰차 목록 | `GET /api/v1/patrol-vehicles` |
| 순찰차 상세 | `GET /api/v1/patrol-vehicles/{id}` |
| 루트 목록 | `GET /api/v1/patrol-routes` |

로그인해서 토큰을 받고 조회하는 흐름은 이렇다.

```bash
curl.exe -s -X POST http://localhost:3000/api/v1/auth/login -H "Content-Type: application/json" -d "{\"login_id\":\"operator01\",\"password\":\"eagleeye1234\"}"
```

응답의 `access_token` 을 복사해서 다음 요청의 헤더에 붙인다.

```bash
curl.exe -s http://localhost:3000/api/v1/patrol-routes -H "Authorization: Bearer <붙여넣기>"
```

브라우저로는 토큰 헤더를 붙일 수 없으니 조회 API는 Postman 이나 VS Code 의 Thunder Client 를 쓴다.

## DB를 처음부터 다시 세우기

ERD가 바뀌면 `db/init/` 파일을 고친 뒤 볼륨까지 지우고 다시 올린다.
`docker compose restart` 로는 초기화 스크립트가 다시 실행되지 않는다.

```bash
docker compose down -v
docker compose up -d
```

`.env` 에 환경변수를 추가했을 때도 재시작만으로는 반영되지 않는다. 컨테이너를 다시 만든다.

```bash
docker compose up -d --force-recreate api
```

스키마를 바꾼 뒤에는 Prisma 타입도 다시 뽑는다.

```bash
docker compose exec api npx prisma db pull
docker compose exec api npx prisma generate
```

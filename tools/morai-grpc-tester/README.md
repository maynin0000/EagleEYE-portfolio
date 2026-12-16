# MORAI SIM gRPC 메시지 테스터

MORAI SIM 이 제공하는 gRPC 메시지를 **전부** 브라우저에서 하나씩 눌러 볼 수 있는 테스터.
서비스·RPC·메시지 정의를 protobuf 디스크립터에서 읽어오므로, RPC 가 늘어나도 코드를
고칠 필요 없이 목록이 자동으로 갱신된다.

- 좌측에서 RPC 선택 → **필드별 입력 폼**이 자동 생성 → 전송 → 응답 JSON 확인
- 각 RPC 와 필드가 무슨 일을 하는지 설명이 폼에 그대로 붙는다 (단위·유효 조건 포함)
- enum 은 드롭다운, bool 은 체크박스, repeated 는 항목 추가/삭제, 중첩 메시지는 접히는 그룹
- 원본 JSON 을 손대고 싶으면 **JSON** 탭으로 전환 (폼 ⇄ JSON 양방향)
- **일괄 점검** 탭에서 선택한 RPC 를 한 번에 돌려 응답 코드만 표로 확인
- 시뮬레이터가 없어도 목(mock) 서버로 UI/메시지 형태를 확인 가능

```
tools/morai-grpc-tester/
├─ app.py                 # UI + HTTP API 서버 (엔트리포인트)
├─ catalog.py             # 디스크립터 로딩 · RPC 카탈로그 · 폼 스키마/설명 생성
├─ client.py              # 스텁 없이 임의 RPC 를 호출하는 범용 gRPC 클라이언트
├─ mock_server.py         # MORAI SIM 흉내 목 서버
├─ selftest.py            # 목 서버 상대로 전 경로 자체 점검
├─ fetch_descriptors.py   # MORAI 공개 저장소에서 디스크립터 추출
├─ presets.json           # RPC 별 자주 쓰는 요청 프리셋
├─ docs.json              # 서비스·RPC·필드 설명 (폼에 그대로 표시된다)
├─ descriptors/morai.desc # 추출된 FileDescriptorSet (9 services / 93 rpcs)
├─ scenarios/             # 메시지를 순서대로 보내는 실행 스크립트
│  ├─ follow_drunk.py     #   Ego 2대 — 이상주행 차량 + 추종 순찰차
│  ├─ disturb_lab.py      #   Ego 1대 차선 유지 + 웹 UI 로 외란·고장 주입
│  ├─ probe_control.py    #   ControlVehicle 이 먹히는 조건 찾기
│  └─ README.md           #   실행 옵션 전체 정리
└─ static/                # index.html · app.js · style.css
```

## 실행

```bash
pip install -r requirements.txt

# 1) 시뮬레이터에 바로 붙기 (PC-A 에서 MORAI SIM 실행 중이어야 함)
python app.py --target 127.0.0.1:7789

# 2) 시뮬레이터 없이 UI 부터 보기
python mock_server.py --port 7789      # 터미널 1
python app.py --target 127.0.0.1:7789  # 터미널 2

# 3) UI 없이 시나리오 한 번에 돌리기 (아래 '시나리오 스크립트')
python scenarios/follow_drunk.py --target 127.0.0.1:7789
```

브라우저가 `http://127.0.0.1:8800` 으로 자동으로 열린다. 다른 PC 의 시뮬레이터에 붙을
때는 상단 입력창의 주소만 바꾸면 되고, `--target` 은 초기값일 뿐이다.

터미널에서만 확인할 일이 있으면:

```bash
python app.py --list                                   # 서비스/RPC 전체 목록
python app.py --describe morai_sim_api.actor.VehicleCtrlCmd   # 요청 템플릿 JSON
python selftest.py                                     # 자체 점검 (목 서버 사용)
```

## 사용법

| 화면 | 하는 일 |
|---|---|
| 상단 시뮬레이터 주소 | `호스트:포트`. **연결 확인** 으로 채널만 먼저 열어 본다 (기본 포트 7789) |
| 좌측 RPC 목록 | 서비스별 RPC. 검색창(`Ctrl+K`)에 RPC·메시지 이름 일부를 넣어 필터 |
| 요청 폼 | 필드마다 이름·타입·설명이 붙은 입력칸. `기본값` 으로 초기화, `프리셋…` 으로 자주 쓰는 값 불러오기 |
| 폼 / JSON | 같은 요청을 폼으로 채우거나 JSON 으로 직접 쓴다. 탭을 옮기면 편집 내용이 그대로 따라간다 |
| 전송 | `Ctrl+Enter`. 마지막 요청은 RPC 별로 브라우저에 저장돼 다음에 그대로 뜬다 |
| 응답 패널 | 상태 코드·소요 시간·응답 JSON. 스트리밍 RPC 는 "스트림 최대 수신" 만큼 받고 끊는다 |
| 응답 필드 정의 | 응답 메시지의 필드 타입·enum 후보값·설명 |
| 호출 기록 | 최근 50건. 클릭하면 그 요청 그대로 복원 |
| 일괄 점검 | 체크한 RPC 를 기본 템플릿으로 순서대로 호출. 기본 선택은 상태를 바꾸지 않는 `Get*` 계열 |

RPC 를 고르면 주소창 해시(`#패키지.서비스/메서드`)가 바뀐다. 그 링크를 그대로 공유하면
같은 RPC 화면이 열린다.

JSON 탭에서 쓰는 표기는 protobuf JSON 매핑을 따른다. 필드 이름은 `snake_case`(proto 원본)와
`camelCase`(JSON 이름) 둘 다 받는다. enum 은 `"LONG_CMD_TYPE_SPEED"` 처럼 이름 문자열로,
`int64` 는 문자열로 넣어도 된다.

## 시나리오 스크립트 — `scenarios/follow_drunk.py`

UI 는 메시지를 하나씩 눌러 보는 도구라 폐루프 제어를 못 한다. 반복 호출이 필요한
시나리오는 `client.py` / `catalog.py` 를 그대로 재사용하는 스크립트로 돌린다.

```bash
python scenarios/follow_drunk.py --target 127.0.0.1:7789
```

Ego-0(순찰차)이 Ego-1(이상주행 차량)을 목표 간격으로 추종하고, Ego-1 은 시드 고정
음주 거동 모델로 사행·급감속을 재현한다. 시뮬 시작 → 스폰 → 센서 부착 → 주행 →
정리까지 한 번에 끝나며, Ctrl+C 로 끊어도 스폰한 차량과 시뮬레이션을 되돌린다.

**두 차량 모두 `ControlVehicle` 로 스크립트가 직접 조종한다.** MORAI 내장 자율주행
(`VEHICLE_CONTROL_AUTO_MODE`)을 켜면 외부 지령이 무시되므로 제어 모드는 건드리지 않는다.
종방향은 **`LONG_CMD_TYPE_THROTTLE` 만 먹으므로**(`SPEED`·`ACCELERATION` 은 이 빌드에서
무시된다) 목표 속도 → throttle 폐루프를 스크립트가 돌린다.

**옵션 41개 전체와 실행 예시·문제 해결은 [scenarios/README.md](scenarios/README.md) 에 있다.**
자주 쓰는 것만 추리면:

| 옵션 | 기본값 | 뜻 |
|---|---|---|
| `--map` | `R_KR_PR_Sangam_NoBuildings` | 맵 이름 |
| `--ego0-pos` | `582.78,-69.90,2.04` | 순찰차 스폰 위치(m). 비우면 맵 기본 시작점 |
| `--ego0-rot` | `-0.277,-0.168,148.430` | 순찰차 스폰 자세(deg) — `roll,pitch,yaw` |
| `--severity` | `2` | 이상주행 강도 0~3. **0 은 정상 주행**이라 오탐 검증에 그대로 쓴다 |
| `--seed` | `20260930` | 거동 난수 시드. 같은 시드면 같은 궤적이다 |
| `--suspect-drive` | `ctrl` | `ctrl`=스크립트 직접 조종 · `auto`=크루즈 시도 후 폴백 · `cruise`=시뮬레이터에 맡김 |
| `--control-mode` | `none` | `SetVehicleControlMode` 값. `none` 이면 호출하지 않는다 |
| `--gap` / `--speed` | `40` m / `40` km/h | 유지 간격과 이상주행 차량 속도 |
| `--duration` / `--rate` | `120` s / `20` Hz | 주행 시간과 제어 주기 |
| `--night` | 꺼짐 | 야간 조건으로 설정 |
| `--no-start` | 꺼짐 | 이미 실행 중인 시뮬에 붙는다 |
| `--keep` | 꺼짐 | 끝나도 차량·시뮬을 지우지 않는다 (화면 확인용) |
| `--connect-timeout` | `180` s | 시뮬레이터가 gRPC 에 응답하기 시작할 때까지 기다리는 시간 |
| `--start-timeout` | `600` s | 맵 로딩과 Ego-0 등장을 기다리는 시간 |

시뮬레이터 부팅과 맵 로딩은 느리다. 스크립트는 그 구간에서 `DEADLINE_EXCEEDED` 를
실패로 보지 않고 **차량이 실제로 뜨는지**로 판정하며, 남은 대기 시간을 화면에 표시한다.
그래도 모자라면 위 두 값을 늘린다.

주행 기록은 `runs/<시각>/` 에 남는다 — `states.csv`(매 틱 위치·속도·간격)와
`events.jsonl`(실측 가속도·요레이트에서 재계산한 `HARD_BRAKE`·`SWERVE`).
명령 궤적이 아니라 **실측에서 재계산**하는 것은 §3.10-(4) 때문이다.

거동 모델(반응 지연 + 과보정 + 저주파 드리프트)의 severity 별 횡편차는
0: 0.14 m · 1: 0.41 m · 2: 0.68 m · 3: 1.20 m (최대) 이고 사행 주기는 8~9초다.
실측 없이 정한 1차값이므로 첫 실행 후 조정하는 것을 전제로 한다.

## 메시지 정의는 어디서 오나

MORAI 는 `.proto` 원본을 공개하지 않지만, 공개 예제 저장소
[MORAI-Autonomous/MORAI-DriveExample_GRPC](https://github.com/MORAI-Autonomous/MORAI-DriveExample_GRPC)
의 생성 C# 코드 안에는 `FileDescriptorProto` 가 base64 로 들어 있다.
`fetch_descriptors.py` 가 이를 긁어 `descriptors/morai.desc` 로 합쳐 둔 것이 기본 소스다.

```bash
python fetch_descriptors.py            # 저장소가 갱신됐을 때 다시 뽑기
```

시뮬레이터 버전이 달라 필드가 맞지 않으면 상단 **소스 변경** 에서 다른 소스를 고른다.

| 소스 | 언제 | 지정 방법 |
|---|---|---|
| descriptor set | 기본값 | `--desc path.desc` |
| `.proto` 디렉터리 | 해당 버전 proto 를 MORAI 에서 받은 경우 | `--proto-dir C:/MORAI/protos` (grpcio-tools 필요) |
| 서버 리플렉션 | 시뮬레이터가 리플렉션을 켠 경우 | `--reflection` (`pip install grpcio-reflection`) |

현재 디스크립터에 들어 있는 서비스:

| 서비스 | RPC | 주요 내용 |
|---|---:|---|
| `Actor` | 38 | 차량/보행자/장애물 생성·제거, 차량 제어, 상태 조회, 경로·기어·고장 주입 |
| `Simulation` | 16 | Start/Stop/Pause/Resume, 동기 모드, Tick, 리심 기록·재생 |
| `Environment` | 9 | 시간·날씨·계절·노면 마찰·시정 |
| `Sensor` | 9 | 센서 부착/해제/설정, 센서 데이터 조회·저장 |
| `Simulator` | 7 | 버전·타임스탬프·맵 목록·오브젝트 목록·렌더링 모드 |
| `Infrastructure` | 5 | 신호등 상태 조회/변경, 교차로 현시·스케줄 |
| `Scenario` | 5 | MORAI 시나리오 로드, 스폰 포인트, 마찰 제어 구역 |
| `Map` | 3 | MGeo 조회, 인접 링크 조회, 링크 위 차량 조회 |
| `Util` | 1 | RayCast |

> 문서에 나오는 `MoraiOpenScenarioBaseService` 계열(`SetEgoCtrlCmd`, `SendMultiEgoCtrlCmd`,
> `LoadMap` 등)은 구버전 API 다. 쓰는 시뮬레이터가 그쪽이면 해당 `.proto` 를 받아
> `--proto-dir` 로 지정하면 이 테스터가 그대로 동작한다.

## 메시지 설명은 어디서 오나

MORAI 가 배포하는 디스크립터에는 주석이 남아 있지 않다. 그래서 서비스·RPC·필드 설명을
[docs.json](docs.json) 에 따로 적어 두고 UI 가 그것을 읽는다. 현재 93개 RPC 전부에 설명이
달려 있고, 자주 쓰는 메시지는 필드 단위로 단위(km/h·rad·m/s²)와 유효 조건까지 적어 두었다.

```jsonc
"morai_sim_api.actor.VehicleCtrlCmd.velocity":
  "목표 속도(km/h). long_cmd_type=SPEED 일 때만 유효."
```

설명을 고치거나 추가하려면 docs.json 만 손보고 새로고침하면 된다. 반대로 주석이 달린
`.proto` 를 `--proto-dir` 로 물리면 그 주석이 우선 적용되므로 docs.json 없이도 동작한다.

## 참고

- [gRPC API](https://help-morai-sim-en.scrollhelp.site/morai-sim-standard-en/grpc-api)
- [gRPC API Docs](https://help-morai-sim-en.scrollhelp.site/morai-sim-standard-en/grpc-api-docs)

## 주의

- 인증 없는 평문(insecure) 채널로 붙는다. 사내망/실습망 전용이다.
- UI 서버는 기본적으로 `127.0.0.1` 에만 바인딩한다. 팀원과 공유하려면 `--host 0.0.0.0`
  을 쓰되, 이 UI 를 통해 접속자가 시뮬레이터를 제어할 수 있다는 점을 감안할 것.
- `Set*` / `Spawn*` / `Destroy*` 계열은 시뮬레이터 상태를 실제로 바꾼다. 일괄 점검의
  기본 선택에서 제외해 둔 이유다.

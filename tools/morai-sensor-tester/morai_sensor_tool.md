# morai_sensor_tool.py

MORAI UDP 센서 연결을 점검하고, 원시 데이터그램을 **가공 없이 그대로** 녹화·해독하는 도구.

- 관련 Story: `S15P21A205-36` — [AI][PRE] MORAI 전 센서 UDP 원시 데이터 수집
- 외부 패키지 의존 없음 (표준 라이브러리만). 세 도구 중 유일하게 단독 실행 가능

```
morai_sensor_tool.py {probe|record|inspect} [options]
```

| 서브커맨드 | 역할 |
|---|---|
| `probe` | 카메라 UDP 패킷이 이 PC까지 도달하는지 확인 |
| `record` | 여러 센서 스트림을 동시에 `.mraw`로 녹화 |
| `inspect` | 녹화된 `.mraw`에서 앞부분 레코드를 해독해 출력 |

---

## 사전 준비

MORAI SIM에서 **센서별 UDP 목적지 IP/Port를 이 PC로** 설정해야 합니다. 기본 포트는 아래와 같습니다.

| 센서 | 기본 포트 | 기본 활성 | 비고 |
|---|---|---|---|
| Camera | `9092` | ✓ | JPEG 청크 (`MOR` 헤더) |
| GPS | `9094` | ✓ | NMEA0183 텍스트 |
| 3D LiDAR | `2368` | ✓ | VLP-16 계열, 1206 B 패킷 |
| 2D LiDAR | `9093` | — | `--enable-lidar2d` |
| IMU | `9195` | — | `--enable-imu` |
| Radar | — | — | `--enable-radar` (UDP 아님, 아래 참고) |

**Radar는 MORAI 26.R1에서 UDP 송출을 지원하지 않습니다.** `--enable-radar`를 주면 UDP 수신기 옆에서 `ros2 bag record`를 별도 프로세스로 띄웁니다. `ros2` 실행 파일이 PATH에 있어야 합니다.

---

## probe — 연결 점검

녹화 전에 패킷이 실제로 들어오는지 확인합니다.

```powershell
.\.venv\Scripts\python.exe .\tools\morai-sensor-tester\morai_sensor_tool.py probe --port 9092
```

| 옵션 | 기본값 | 설명 |
|---|---|---|
| `--host` | `0.0.0.0` | 로컬 bind 주소 |
| `--port` | `9090` | MORAI가 보내는 목적지 포트 |
| `--timeout` | `10.0` | 대기 초 |

**종료 코드로 원인을 구분합니다.**

| 코드 | 의미 | 조치 |
|---|---|---|
| `0` | 패킷 수신 + `MOR` 헤더 확인 | 정상 |
| `1` | 패킷이 하나도 안 옴 | MORAI 목적지 IP/Port, 방화벽 확인 |
| `2` | UDP는 오는데 `MOR` 헤더가 없음 | 카메라가 아닌 다른 센서 포트를 보고 있음 |

> `--port` 기본값은 `9090`이지만 카메라 기본 포트는 `9092`입니다. 카메라를 점검할 때는 `--port 9092`를 명시하세요.

---

## record — 다중 센서 동시 녹화

센서마다 스레드 하나가 붙어 UDP 데이터그램을 **변형 없이** `.mraw`에 적재합니다. 진행 중 수신 상태(packets, pps, MB/s, state)를 주기적으로 출력합니다.

```powershell
# 기본 3종(Camera/GPS/3D LiDAR) 15초 녹화
.\.venv\Scripts\python.exe .\tools\morai-sensor-tester\morai_sensor_tool.py record

# 전 센서 + Radar, 세션 이름 지정, Ctrl+C까지 무한 녹화
.\.venv\Scripts\python.exe .\tools\morai-sensor-tester\morai_sensor_tool.py record `
    --enable-lidar2d --enable-imu --enable-radar `
    --duration 0 --session-name cam_lidar_3cars_02
```

| 옵션 | 기본값 | 설명 |
|---|---|---|
| `--duration` | `15.0` | 녹화 초. `0`이면 Ctrl+C까지 |
| `--output-root` | `ai/datasets/raw` | 세션 폴더의 부모 디렉터리 |
| `--session-name` | (현재 시각) | 미지정 시 `YYYYMMDD_HHMMSS` |
| `--enable-lidar2d` / `--enable-imu` / `--enable-radar` | off | 옵트인 센서 |
| `--radar-topic` | `/radar/scan` | rosbag에 담을 토픽 |
| `--receive-buffer-mb` | `16` | 센서별 UDP 수신 버퍼 요청량 |
| `--host` · `--camera-port` · `--gps-port` · `--lidar2d-port` · `--lidar3d-port` · `--imu-port` | 위 표 참고 | bind 대상 |

**동작 규칙**

- 활성 센서의 포트가 겹치면 시작 전에 거부합니다 (종료 코드 `2`)
- 세션 폴더가 이미 있으면 **덮어쓰지 않고 거부**합니다
- 기본 출력 위치 `ai/datasets/`는 `.gitignore`에 걸려 있어 커밋되지 않습니다

**출력 구조**

```
<output-root>/<session-name>/
  metadata.json     녹화 시작 시 기록 — 포트 구성, .mraw 레이아웃 설명
  summary.json      종료 시 기록 — 센서별 통계, 첫 패킷 샘플 해독
  camera.mraw
  gps.mraw
  lidar3d.mraw
  lidar2d.mraw      --enable-lidar2d 일 때
  imu.mraw          --enable-imu 일 때
```

`summary.json`의 `sensors.<name>.sample`에 첫 패킷 해독 결과가 들어갑니다. 녹화가 제대로 됐는지 판단하는 가장 빠른 방법입니다.

```json
"camera": { "port": 9092, "packets": 101, "packets_per_second": 9.99,
            "sample": { "protocol": "MORAI camera JPEG chunk", "chunk_index": 0,
                        "payload_size": 44467, "last_chunk": true } }
```

`packets: 0` 이면서 `error: null` 이면 그 센서는 MORAI 쪽 송출 설정이 안 된 상태입니다.

---

## inspect — 녹화 파일 해독

```powershell
.\.venv\Scripts\python.exe .\tools\morai-sensor-tester\morai_sensor_tool.py inspect `
    .\ai\datasets\raw\cam_lidar_test_01\gps.mraw --limit 3
```

| 옵션 | 기본값 | 설명 |
|---|---|---|
| `path` | (필수) | `.mraw` 파일 하나 |
| `--limit` | `5` | 출력할 레코드 수 |
| `--sensor` | 파일명에서 추론 | `camera` `gps` `imu` `lidar2d` `lidar3d` |
| `--hex-bytes` | `32` | payload 앞부분 hex 덤프 길이 |

센서별 해독 수준이 다릅니다.

| 센서 | 해독 내용 |
|---|---|
| `camera` | `MOR` 헤더 파싱 — `sim_time_s`, `chunk_index`, `payload_size`, `last_chunk` |
| `gps` | NMEA0183 문장을 텍스트로 |
| `imu` | 구조체 필드 |
| `lidar2d` | 구조체 필드 |
| `lidar3d` | **해독하지 않고 hex만** — 모델별 드라이버가 필요 |

레코드가 하나도 없으면 종료 코드 `1`.

---

## `.mraw` 파일 포맷

```
[ magic 8 B ]  "MORAW01\n"
[ record ] * N
```

레코드 헤더는 리틀엔디언 `struct "<QI4sH"` (18 B), 그 뒤에 **원본 UDP 데이터그램 바이트가 그대로** 붙습니다.

| 필드 | 타입 | 의미 |
|---|---|---|
| `received_time_ns` | `uint64` | 호스트 수신 시각 (epoch nanoseconds) |
| `payload_size` | `uint32` | payload 바이트 수 |
| `sender_ip` | `4 B` | IPv4 |
| `sender_port` | `uint16` | 송신 포트 |

수신 시각이 패킷마다 보존되므로, 카메라와 LiDAR처럼 주기가 다른 센서를 **호스트 타임스탬프 기준으로** 사후 정렬할 수 있습니다. `morai_fusion_tool.py`가 이 값을 사용합니다.

`read_raw_records(path)` 제너레이터로 읽으며, 이 함수는 `morai_fusion_tool.py`가 import해 재사용합니다.

---

## 관련 파일

| 파일 | 설명 |
|---|---|
| `ai/tests/test_morai_multi_sensor_recorder.py` | 이 도구의 단위 테스트 |
| `ai/tests/test_morai_tool_cli.py` | 세 도구의 서브커맨드 계약 검사 |
| [`morai_camera_tool.md`](../morai-camera-tester/morai_camera_tool.md) | 라이브 추적·이미지 수집 |
| [`morai_fusion_tool.md`](../morai-fusion-tester/morai_fusion_tool.md) | 녹화물 융합·변환 |
| `ai/docs/MORAI_26R1H3_센서_YOLO_실행_가이드.md` | 전체 실행 절차 |

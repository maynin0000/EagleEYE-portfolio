# ROS 2 카메라 → WebRTC 관제 영상 개발 기획서

> 작성일: 2026-09-17 · 상태: 구현을 위한 제안서
> 요청 범위: MORAI 카메라 → ROS 2 영상 → H.264 인코딩 → WHIP 송출 → EC2 MediaMTX → WHEP → Vue 관제 화면 실시간 재생
> 이 문서는 현재 코드·계약과 제안 변경을 구분한다. 기존 동결 계약을 자동으로 개정하거나 팀 리뷰가 끝났다고 선언하지 않는다.

## 구현 현황

| 단계 | 상태 | 근거 |
|---|---|---|
| V01 기획·계약 대조 | 작성 완료, 팀 리뷰 대기 | 이 문서 |
| V02 ROS 카메라 입력 검증 도구 | **완료** — 로컬 MORAI/WSL에서 A01 통과 | [`eagleeye_video_bridge`](../ros2/eagleeye_video_bridge/README.md)의 `camera_probe` |
| V03 MediaMTX·WHIP/WHEP 경로 | **로컬 완료, EC2 미착수** | MediaMTX 1.21.0에서 테스트 패턴 WHIP→WHEP 브라우저 재생 확인 |
| V04 실제 카메라 송출 | **로컬 완료 — A03 통과** | `camera_whip`: 최신 프레임 버퍼·H.264 Baseline·입력 중단 후 자동 재게시와 실제 MORAI 브라우저 재생 확인 |
| V05 이후 BE·FE·EC2 통합 | 미착수 | 로컬 실제 카메라 A03 통과 후 진행 |

2026-09-17 로컬 실측: Windows MORAI 26.R1 카메라가 WSL2의
`127.0.0.1:9090` rosbridge에 연결됐고, `/eagleeye/image`에서 98초 동안
980개 JPEG를 수신했다. 해상도 640×480, 평균 10.01fps, 평균 약 61.7KiB,
invalid 0건이었다. publisher/subscriber는 모두
`sensor_msgs/msg/CompressedImage`, BEST_EFFORT, VOLATILE로 매칭됐다.

같은 날 MediaMTX 1.21.0과 FFmpeg 8.1.2의 WHIP muxer를 로컬 WSL2에
고정 설치했다. 640×480 10fps H.264 Baseline 테스트 패턴을
`/pv_001/whip`으로 게시하고 Windows 브라우저가 `/pv_001`의 WHEP 영상을
실제로 재생하는 것을 확인했다. 이는 로컬 프로토콜 경로의 검증이며 EC2의
HTTPS·공인 ICE·인증 수용 기준 A02를 통과했다는 뜻은 아니다.

MORAI 재연결 후 `camera_whip`이 입력 복구를 감지해 FFmpeg WHIP publisher를
자동 재시작했다. 안정 구간 60.0초 동안 ROS 수신과 FFmpeg 전달이 각각
600프레임 증가해 10.0fps였고 추가 최신 프레임 드롭은 0건이었다. MediaMTX는
H.264 Baseline 640×480과 Opus 트랙, Windows WebRTC reader 1개 및
`inboundFramesInError=0`을 보고했다. 브라우저에서 실제 차량 전방 영상의
비율과 색상을 확인해 로컬 A03을 통과 처리했다.
관련 ROS 패키지 테스트는 101개가 통과했다.

## 1. 목표와 완료 범위

관제 담당자가 로그인 후 순찰차를 선택하면 해당 차량의 전방 카메라 센서 영상을 실시간으로 확인한다. 영상 연결이 끊기면 화면에 이를 표시하고, 송출이 복구되면 자동으로 다시 재생한다. 영상 기능 장애가 인지·판단·제어를 중단시키지 않게 한다.

첫 범위는 차량 `PV_001`, 카메라 1개, 스트림 `pv_001`, 관제 브라우저 3개까지다. 입력은 ROS 2를 사용하며 새 UDP 수신기나 OBS 창 캡처를 구현하지 않는다. 화면 캡처가 아닌 센서 시야를 송출한다. 여기서 원본 영상은 오버레이 없는 센서 영상이라는 뜻이며 H.264 압축으로 픽셀까지 무손실 보존하는 것은 아니다.

포함: ROS 구독, JPEG 디코딩/픽셀 변환, H.264 인코딩, WHIP 송출, EC2 배포 설정, WHEP 플레이어, 연결 상태·복구, 접근 인증, 성능 검증.

후속: bbox 시간 동기화, 다중 카메라, 오디오, 녹화·S3 클립, ABR/다중 화질, 영상 기반 원격 운전. WEB-01의 영상 부분을 이행하는 단계이며 bbox를 포함한 WEB-01 전체 완료로 처리하지 않는다.

## 2. 읽은 약속과 현재 저장소의 사실

과거 대화의 FastAPI·신규 camera-stream API·720p/15fps 안을 그대로 적용하지 않는다. 현재 코드를 확인한 결과 다음을 기준으로 한다.

| 근거 | 확인한 내용 | 이번 개발에서 지킬 사항 |
|---|---|---|
| [Git 규칙](git_convention.md), [Jira 규칙](jira_convention.md) | Story 1개 = 담당 1명 = 분야 1개 = 브랜치 1개 = MR 1개. SP는 1/2/3/5 | SIM·BE·FE·INFRA·DOCS 분리. 실존 Story 키로 브랜치를 만들고 동결·공통 설정 변경은 관련 파트 리뷰 |
| [API 계약 v1.0](spec/14-API계약.md) §1·2·7·11 | Express + Prisma + Socket.IO, 미디어는 BE/DB를 통과하지 않음. `stream_url` 제공 | 기존 API와 Socket.IO 경로 유지. 새 영상 조회 REST API 불필요 |
| [env.ts](../backend/src/config/env.ts), [vehicleView.ts](../backend/src/services/vehicleView.ts) | `STREAM_URLS`를 읽어 `stream_url: string \| null` 반환 | 차량 목록·상세 및 snapshot에서 기존 필드 소비. URL을 DB에 저장하지 않음 |
| [실시간 서버](../backend/src/realtime/server.ts) | `/ws/monitoring`, `/ws/vehicle`는 Socket.IO의 path | 순수 WebSocket 클라이언트로 대체하지 않음. 영상 상태를 차량 heartbeat로 추정하지 않음 |
| [FE package](../frontend/package.json), [관제 화면](../frontend/src/views/PatrolMonitoringView.vue) | Vue 3 + Vite + TypeScript + Pinia. 관제 화면과 직접 작성한 `startWhep()`가 이미 존재 | 새 앱/플레이어를 만드는 작업이 아니라 기존 Vue WHEP 수신기의 수명주기·인증·복구를 보강 |
| [FE 실시간 서비스](../frontend/src/services/monitoring.ts), [순찰 서비스](../frontend/src/services/patrol.ts) | Socket.IO snapshot/event와 활성 순찰 REST를 사용하고 `stream_url` 타입이 구현됨 | 기존 데이터 흐름 유지. WHEP URL은 활성 순찰의 차량 응답에서 가져오고 snapshot 변경과의 정합을 보완 |
| [FE 테스트](../frontend/src/__tests__/patrol-monitoring.spec.ts) | 관제 화면·target bbox·종료 흐름 테스트 존재. 실제 WHEP 협상·복구 테스트는 없음 | 기존 테스트를 유지하고 RTCPeerConnection/fetch/session 정리 테스트 추가 |
| [ROS README](../ros2/README.md) | Humble/Ubuntu 22.04, domain 0, CycloneDDS. 구명세는 개정 중 | 실행 코드와 패키지 실측 문서를 우선 대조. 과거 domain 205를 복사하지 않음 |
| [인지 README](../ros2/eagleeye_perception/README.md), [토픽 정의](../ros2/eagleeye_perception/eagleeye_perception/morai_topics.py) | 카메라는 `/eagleeye/image`, `sensor_msgs/msg/CompressedImage` | 기존 토픽의 추가 구독자로 개발. 새로운 카메라 토픽 발행 요구 없음 |
| [센서 브리지](../ros2/eagleeye_perception/eagleeye_perception/sensor_bridge_node.py) | rosbridge의 카메라 JSON을 ROS 2 CompressedImage로 발행. `qos_profile_sensor_data` 사용 | BEST_EFFORT로 구독. 기존 센서 브리지에 인코딩을 넣지 않음 |
| [DDS 번호 관리](../ros2/eagleeye_common/eagleeye_common/dds_env.py) | 노드별 ParticipantIndex 중앙 관리, 신규 번호 16부터 | 공용 파일에 영상 노드 번호를 배정하고 rclpy 초기화 전에 적용. 번호 복제 금지 |
| [인지 실측 문서](../ros2/eagleeye_perception/README.md) | 카메라 640×480, 약 10Hz | 2026-09-17 현재 PC에서 640×480, 10.01fps, invalid 0건으로 재확인 |
| 기존 영상 스트리밍 현황 검토 기록 | 화면 캡처·LAN 우선안, 계약 충돌·UDP 수집 영향·담당 공백 기록 | 위험 분석 참고. 이번 요청의 ROS 2·WHIP·EC2 선택을 반영해 대체 설계. 당시 Jira/PC 실측은 현재 상태로 단정하지 않음 |

현재 `frontend/`에는 Vue 3 애플리케이션과 관제 화면, WHEP offer/answer 코드가 구현되어 있다. 다만 현재 코드는 ICE gathering 완료 대기, MediaMTX WHEP 세션 `Location` 추적과 DELETE, 인증 헤더, 자동 재연결, decoded-frame 기반 정지 판정, WHEP 단위 테스트가 없다. 이를 새 구현이 아니라 보강 대상으로 잡는다. `backend/docker-compose.yml`은 db/api 구성으로, MediaMTX는 신규 배포 작업이다. `eagleeye_comm` 부재와 차량→관제 업무 데이터 연결은 별도 과제다. 영상은 이를 기다리지 않고 검증할 수 있지만, 영상 성공을 전체 관제 연동 성공으로 보고하지 않는다.

추가로 현재 FE 문서에는 `VITE_SOCKET_URL` 사용이 적혀 있지만 [monitoring.ts](../frontend/src/services/monitoring.ts)는 같은 origin으로만 연결하며, Vite 개발 프록시는 `/api`만 설정되어 있다. EC2 same-origin 배포에서는 문제가 없지만 로컬에서 BE를 분리 실행하면 `/ws/monitoring` 연결 경로를 별도로 맞춰야 한다. Mock 차량 코드는 `PV-001`, 실제 계약·시드는 `PV_001`이므로 영상 경로와 target 필터 검증에 실제 식별자를 사용하도록 정합화한다.

기존 [안전·성능 명세](spec/11-안전규칙-성능예산.md)의 센서→제어 180ms 및 [요구사항](spec/16-요구사항.md)의 이벤트 표출 2초는 영상 지연과 다른 지표다. 구명세 수치의 현행 유효성은 담당자와 확인하고, 영상 작업으로 기존 판단·제어 동작을 변경하지 않는다.

## 3. 실제 입력 경로와 목표 아키텍처

저장소의 [센서 연동 기록](../ros2/eagleeye_perception/센서연동-구현.md)은 MORAI 네이티브 ROS 2 카메라 데이터가 나오지 않아 rosbridge를 사용한 경위를 기록한다. 따라서 첫 구현은 아래 실재 경로를 사용한다. ROS 2를 사용한다는 이유로 MORAI가 직접 `sensor_msgs/msg/Image`를 발행한다고 가정하지 않는다.

```mermaid
flowchart LR
    M["MORAI 카메라 센서"]
    SB["기존 sensor_bridge"]
    V["신규 video_bridge\nROS 수신·변환·H.264"]
    MTX["EC2 MediaMTX"]
    F["Vue PatrolMonitoringView\n기존 WHEP 수신기"]
    BE["기존 Express·Socket.IO"]
    M -->|"rosbridge /image_jpeg/compressed"| SB
    SB -->|"ROS 2 /eagleeye/image · CompressedImage"| V
    V -->|"WHIP/HTTPS 협상 + WebRTC 미디어"| MTX
    MTX -->|"WHEP/HTTPS 협상 + WebRTC 미디어"| F
    BE -->|"기존 차량 응답·snapshot: stream_url"| F
    BE -->|"Socket.IO 위치·위험도·알림"| F
```

- ROS 호스트: 현재 sensor_bridge가 실행되는 PC-B/Ubuntu 환경을 첫 후보로 한다. 여유 자원 확인 후 배치하고, 부하가 크면 PC-C 등 별도 호스트로 이동한다. 기존 ROS 네트워크를 그대로 사용하며 DDS를 EC2 인터넷에 노출하지 않는다.
- 새 영상 브리지: `ros2/eagleeye_video_bridge/`에 독립 프로세스로 제안한다. 기존 인지 패키지의 내부 클래스에 의존하지 않고 표준 sensor_msgs 토픽을 소비한다.
- EC2: MediaMTX와 TLS 리버스 프록시. H.264 인코딩은 ROS 호스트에서 수행하고 EC2에서 다시 인코딩하지 않는다.
- Vue: 기존 `PatrolMonitoringView.vue`의 WHEP 수신 스트림을 `<video>`의 `srcObject`에 연결하는 구조를 유지하고 연결 수명주기를 분리·보강한다.
- 백엔드: 기존 URL 공급과 업무 데이터 중계 유지. 그림의 FastAPI 표기는 Express로 정정한다.

WHIP/WHEP는 각각 송출/수신의 연결 협상 방식이다. HTTP 응답으로 JPEG 프레임이 계속 오는 구조가 아니며, 협상 후 실제 영상은 별도 WebRTC 미디어 연결로 전송된다.

## 4. ROS 입력·인코딩·송출 설계

### 4.1 입력 계약

| 항목 | 기본 제안 |
|---|---|
| `input.topic` | `/eagleeye/image` |
| `input.type` | `compressed` → `sensor_msgs/msg/CompressedImage` |
| QoS | BEST_EFFORT / VOLATILE / KEEP_LAST depth 1 |
| 확장 입력 | `raw` → `sensor_msgs/msg/Image`; 실제 publisher 확인 후 topic/type 설정 교체 |
| 공통 데이터 | 카메라 ID, 로컬 프레임 순번, 센서 stamp, 수신 monotonic 시각, 해상도·픽셀 형식·영상 |
| 처리 큐 | 최신 프레임 1개, 이미 처리 중인 프레임과 합쳐 최대 2개. 밀리면 과거 대기 프레임 폐기 |

콜백은 입력 검증·소유권 확보·최신 프레임 교체까지만 수행한다. JPEG 디코딩·GStreamer push·네트워크 대기는 worker에서 처리한다. GStreamer appsrc 및 내부 queue도 개수/시간을 제한하고 backpressure 때 오래된 프레임을 폐기한다. Python 큐만 작게 만들어 전체 지연이 제한된다고 가정하지 않는다.

CompressedImage는 `format` 및 디코딩 성공을 검사한다. raw Image는 `encoding`, `step`, 데이터 길이와 RGB/BGR 변환을 검증하고 미지원 형식은 이유를 남겨 버린다. 변경된 해상도는 기존 caps에 억지로 넣지 않고 파이프라인 재구성 대상으로 처리한다.

센서 stamp는 동기화·진단용으로 보존한다. 기존 sensor_bridge는 원본 stamp가 0이면 노드 시각으로 대체하므로 원본 촬영 시각의 신뢰성을 별도로 점검한다. 송출 PTS는 파이프라인 running time에 맞춘 monotonic 기준으로 만들고, sim time 리셋이 음수 PTS나 장시간 대기로 이어지지 않게 한다. sim time과 UTC를 직접 빼서 E2E 지연으로 보고하지 않는다.

### 4.2 인코더

GStreamer 기반 구성으로 제안한다. 아래는 실행 명령이 아닌 파이프라인 구성도다.

```text
ROS callback → latest-frame slot → worker
  → JPEG decode 또는 raw pixel conversion
  → appsrc (live, bounded) → videoconvert → I420
  → x264enc (zerolatency, ultrafast, B-frame 0)
  → H.264 baseline → 필요 시 h264parse → whipclientsink
```

초기값: 640×480, 최대 10fps, 1Mbps(튜닝 범위 0.5~1.5Mbps), IDR 간격 약 1초, 오디오 없음. 입력이 10Hz이면 프레임을 복제해 30fps를 만들지 않는다. 입력 크기·비율을 유지하고 강제 720p 확대를 하지 않는다. 목표 bitrate의 단위는 노드 설정과 encoder 속성 간 변환을 명시한다.

소프트웨어 인코더로 기준을 잡되 자원 사용량을 측정한다. CPU 예산을 넘으면 fps/bitrate/해상도를 조정하거나 영상 호스트를 분리한다. 하드웨어 인코더는 GPU 여유·지원 profile·AI 영향 확인 후 별도 최적화한다.

**의존성 선행 게이트:** MediaMTX 공식 GStreamer 가이드는 WHIP에 1.22 이상과 `whipclientsink`를 안내한다. 버전 숫자만 충족해도 rswebrtc 플러그인이 설치되는 것은 아니다. Ubuntu 기본 패키지가 충족한다고 가정하지 말고 다음을 실제 ROS 호스트에서 확인한다.

```bash
gst-launch-1.0 --version
gst-inspect-1.0 appsrc
gst-inspect-1.0 x264enc
gst-inspect-1.0 whipclientsink
```

core·plugins·Python GI의 호환 조합을 고정하고 H.264 입력 caps·WHIP 인증 헤더 지원까지 시험한다. ROS 공용 시스템 라이브러리를 임의 교체하지 않고, 별도 prefix나 검증된 런타임 이미지 등 재현 가능한 설치안을 마련한다. 이미지 사용 시 DDS 도달성과 ParticipantIndex를 함께 시험한다. WHIP 설치가 막혔다고 RTSP를 최종안으로 조용히 바꾸지 않는다.

### 4.3 연결 수명과 복구

`WAITING_INPUT → CONNECTING → STREAMING → RECONNECTING/ERROR` 상태를 로그·진단값으로 남긴다. ROS 입력이 2초 이상 없으면 송출 중지/세션 종료로 전환하여 오래된 프레임이 새 라이브 프레임처럼 반복되지 않게 한다. 입력 복구 시 최신 프레임으로 새 세션을 시작한다.

네트워크/서버 오류는 1·2·4·8초, 최대 10초의 backoff+jitter로 재접속한다. 401/403은 무한 고속 재시도하지 않고 인증 오류로 분리한다. 재시작 시 기존 pipeline·WHIP 세션을 정리하며 동일 스트림의 publisher는 1개만 둔다. sensor_bridge 자체 재시작 시 MORAI 센서 Disconnect→Connect가 수동으로 필요할 수 있으므로, 자동 복구 목표와 별개인 운영 절차로 남긴다.

## 5. MediaMTX·EC2·인증 설계

### 5.1 주소와 기존 계약

도메인은 아직 지정되지 않았으므로 아래는 예시다.

```text
WHIP publish: https://stream.example.com/pv_001/whip
WHEP read:    https://stream.example.com/pv_001/whep
BE 설정:      STREAM_URLS="PV_001=https://stream.example.com/pv_001/whep"
```

`PV_001`은 차량 코드이고 `pv_001`은 스트림 경로다. 대소문자를 임의로 바꾸거나 `PV-001`을 사용하지 않는다. `stream_url=null`이면 FE는 미설정 상태를 표시하고 URL을 추측하지 않는다. URL이 있다는 것만으로 스트림이 송출 중이거나 인증되었다고 판단하지 않는다.

MediaMTX 이미지 버전/digest와 FE의 WHEP 구현 기준을 고정한다. 공식 reader.js를 도입할지 현재 직접 구현을 보완할지는 V06 착수 때 하나로 결정하고 두 구현을 병존시키지 않는다. 녹화와 불필요한 RTSP/RTMP/HLS listener는 첫 배포에서 비활성화하고 관리 API·metrics는 내부 전용으로 둔다. 기존 backend 개발 compose를 EC2 운영 설정으로 그대로 노출하지 않고, INFRA 소유 배포 파일을 별도로 작성한다.

### 5.2 네트워크

| 포트/경로 | 용도 | 계획 |
|---|---|---|
| TCP 443 | HTTPS WHIP/WHEP | Nginx → MediaMTX 8889. POST/OPTIONS/PATCH/DELETE 및 세션 경로 전달 검증 |
| 내부 TCP 8889 | MediaMTX HTTP | 공인 직접 공개하지 않고 프록시에서 접근 |
| UDP 8189 | WebRTC ICE 미디어 | EC2 보안그룹·호스트 방화벽·Docker 포트 매핑 정합 |
| 선택 TCP 8189 | ICE TCP 경로 | UDP 차단망 시험 결과에 따라 활성화 |
| 선택 TURN listener/relay 범위 | 제한망 중계 | coturn 도입 시 별도 포트·인증·비용 계획 확정 |

`webrtcAdditionalHosts`에 실제 공인 도달 주소를 설정한다. HTTPS 프록시만 구성해도 UDP 영상까지 전달되는 것은 아니다. 세션 `Location`·`Link`·`ETag` 등 클라이언트가 사용하는 헤더, CORS 허용 origin 및 노출 헤더를 고정한 reader와 함께 검증한다. HTTPS 관제 페이지에서 HTTP WHEP를 호출하지 않는다.

ROS 호스트의 WHIP 업로드와 브라우저의 WHEP 다운로드는 별도 ICE 연결이다. 학내망→EC2 송출과 핫스팟 브라우저→EC2 수신을 각각 검증한다. UDP를 막는 환경에서 TCP/TURN을 시험하며, TURN이 필요하면 WHIP 클라이언트에도 ICE 서버가 적용되는지 확인한다. TURN/TLS 443이 필요할 경우 기존 HTTPS 443과 같은 IP:port에 단순 중복 바인딩할 수 없으므로 별도 주소/호스트 또는 검증된 분기 구성을 설계한다.

### 5.3 영상 접근 인증 — EC2 공개 배포에 포함하는 제안

현행 §13은 영상 인증을 보류한다. 이번 EC2 배포에서는 다음 방식을 제안하며 BE·FE·INFRA 리뷰 대상으로 기록한다.

- FE는 기존 관제 JWT를 WHEP `Authorization` 헤더에 전달한다. URL query에 토큰을 넣지 않는다.
- MediaMTX는 내부 HTTP 인증 콜백으로 BE에 `token`, `action`, `path` 검증을 요청한다. 기존 `verifyOperatorToken`을 재사용해 read 권한을 확인한다. 현재 차량별 ACL이 없다면 로그인한 관제자의 등록 차량 조회 허용을 명시하고 미구현 ACL이 있다고 쓰지 않는다.
- WHIP publisher는 관제 JWT 및 업무용 `X-Internal-Token`과 분리한 영상 송출 전용 자격증명으로 `publish:pv_001`만 허용한다. 다른 경로 publish/read는 거부한다.
- 내부 인증 콜백은 공인 API로 노출하지 않는다. MediaMTX 익명 read/publish 허용 기본값을 제거하고 콜백 실패는 거부 처리한다.
- 기존 차량 조회 API 응답은 그대로 유지한다. 내부 인증 경로만 새로 제안하며 실제 경로는 계약 리뷰에서 확정한다.
- 최초 인증의 JWT 만료가 이미 연결된 미디어 세션을 자동 종료한다고 가정하지 않는다. FE는 로그아웃·만료 때 reader를 종료하고, 서버 강제 만료가 필요하면 MediaMTX 세션 종료 연동을 별도로 검증한다. 그 전까지 신규 연결 거부와 기존 세션 회수의 차이를 운영 문서에 명시한다.

## 6. FE 재생과 화면 상태

현재 [PatrolMonitoringView.vue](../frontend/src/views/PatrolMonitoringView.vue)의 `startWhep()`는 `RTCPeerConnection` 생성, recvonly video offer, WHEP POST, answer 적용, `srcObject` 연결까지 이미 구현한다. 이 코드를 기준으로 다음을 보강한다.

1. WHEP 연결 코드를 view에서 `services/whep.ts` 또는 composable로 분리해 테스트 가능하게 만든다.
2. offer 생성 뒤 ICE gathering 완료를 기다려 최종 SDP를 POST한다. trickle ICE를 쓸 경우에는 서버가 반환한 `Location`·`ETag`를 보존하고 PATCH 계약까지 구현한다. 둘을 섞지 않는다.
3. 성공 응답의 WHEP session URL을 보관하고 차량 전환·unmount·로그아웃 때 DELETE한다. PeerConnection 종료, 재접속 timer 취소, `<video>.srcObject = null`도 함께 처리한다.
4. 기존 관제 JWT를 Authorization 헤더에 넣는다. CORS preflight와 `Location` 등 노출 헤더를 MediaMTX/Nginx 설정과 함께 검증한다.
5. `ontrack` 발생만으로 `playing`으로 바꾸지 않고 실제 decoded frame 증가를 확인한 뒤 LIVE로 전환한다. connection state가 `disconnected`인 순간 즉시 영구 오류로 확정하지 않고 짧은 grace time 뒤 재연결한다.
6. 최초 REST 응답의 `stream_url`만 보지 않고 snapshot에서 현재 차량의 URL이 변경되거나 활성 차량이 바뀔 때 기존 세션을 닫고 새 URL로 연결한다. 동일 URL 이벤트에는 중복 연결하지 않는다.

`<video src=".../whep">` 방식은 사용하지 않는다. 기존 `<video autoplay muted playsinline>`과 `srcObject` 구조는 유지한다.

| 상태 | 표시/행동 |
|---|---|
| UNCONFIGURED | URL 없음. 영상 미설정 표시, 접속하지 않음 |
| CONNECTING | 영상 연결 중 |
| LIVE | 실제 디코딩 프레임 증가가 확인된 상태 |
| STALLED | 2초간 새 디코딩 프레임 없음. 마지막 영상 위에 수신 중단 표시 |
| RECONNECTING | WHEP session/peer 정리 후 제한된 backoff로 재연결 |
| UNAUTHORIZED | 인증 오류 표시. 재로그인 흐름으로 이동, 무한 재시도 금지 |

화면 변화량으로 정지를 판정하지 않는다. 정차 중에도 정상 영상은 새 프레임이 디코딩된다. `requestVideoFrameCallback` 또는 WebRTC stats의 framesDecoded 증가로 확인한다. 첫 프레임 대기 timeout은 10초로 제안한다.

차량 전환·컴포넌트 unmount·로그아웃 때 WHEP session DELETE, peer close, timer 취소, srcObject 해제를 수행하고 이전 연결의 늦은 콜백이 새 차량 영상을 덮지 못하게 한다. 화면에는 카메라 영상 상태와 차량 ONLINE/OFFLINE 상태를 구분한다. 현재 화면은 bbox overlay를 이미 렌더링하므로 기능을 삭제하지 않되, 실제 영상과 동일 프레임임이 보장되기 전에는 bbox 정합 완료로 판정하지 않는다. 프레임 해상도·stamp 계약을 후속 동결 변경으로 다룬다.

## 7. 개발 Story와 순서

아래 V-번호는 이 문서의 작업 식별자이며 Jira 키가 아니다. 담당 이름과 과거 티켓 진행 상태를 추정해 확정하지 않는다. 각 Story 등록 시 소유자 1명과 실제 키를 배정한다. 전체는 병렬 가능한 팀 기준 7~10근무일의 가안이며 기존 업무·인력 가용성에 따라 재산정한다.

Epic 제안: **순찰차 카메라 실시간 관제**. 사용자 시나리오: 차량 선택 후 영상 확인 / 중단 식별 / 복구 후 재생 / 로그인 권한으로 접근. 기존 요구사항 연결은 SIM-01·WEB-01(영상 부분)·NFR-06·NFR-07이며, 아래 A-번호는 제안서 수용 기준이다.

| ID | Story / 분야 | 소유 역할 | SP | 선행 | 산출물·완료 조건 |
|---|---|---|---:|---|---|
| V01 | [DOCS] ROS 카메라·WHIP·EC2 영상 계약 정합 | 계약 담당 | 3 | 없음 | §9 변경표 반영안, 영향 파트 리뷰. 구현 전 기준 확정 |
| V02 | [SIM][PRE] 카메라 ROS 입력과 WHIP 실행환경 검증 | ROS 담당 | 3 | 없음 | 토픽 실제 데이터 60초, 버전·plugin·DDS 기록, A01 |
| V03 | [INFRA] EC2 MediaMTX와 TLS·ICE 경로 구성 | 인프라 담당 | 5 | V01 | 설정·배포 파일, 테스트 패턴 WHIP→WHEP, A02 |
| V04 | [SIM] ROS 카메라 H.264 WHIP 송출 노드 구현 | 영상 브리지 담당 | 5 | V02 | 독립 노드·bounded queue·입력 변환·재연결, A03 |
| V05 | [BE] 기존 스트림 URL 검증과 미디어 인증 연동 | BE 담당 | 3 | V01 | 기존 응답 유지, 내부 인증 콜백, A07 |
| V06 | [FE] 기존 Vue WHEP 플레이어 수명주기·인증·복구 보강 | FE 담당 | 5 | V01 | `PatrolMonitoringView`의 WHEP 코드 분리, ICE 완료·session DELETE·JWT·재접속·decoded-frame 상태, A04·A05·A07 |
| V07 | [SIM] 주행 병행·입력 중단·송출 복구 검증 | ROS 담당 | 3 | V03~V05 | 실제 카메라 통합, A06·A08·A09 |
| V08 | [INFRA] 외부망·다중 시청·EC2 부하 검증 | 인프라 담당 | 3 | V03~V06 | 학내망·핫스팟·30분 3명 시험, A06·A10 |
| V09 | [DOCS] 기동·진단·복구 절차 및 결과 정리 | 문서 담당 | 2 | V07~V08 | 설치 고정값, 시험 결과, 알려진 한계, 운영 인계 |

V03/V04는 테스트 패턴·로컬 서버로 서로 기다리지 않고 개발한다. V06은 테스트 스트림으로 진행한다. 공통 launch 변경은 ROS 소유자, compose/CI 변경은 인프라 소유자의 리뷰를 받는다. 기존 티켓에 흡수 가능한지는 보드 확인 후 결정하고 이 문서에서 생성·배정하지 않는다.

실행 순서: 입력·의존성 검증 → 테스트 패턴 WHIP/WHEP → 실제 ROS 카메라 송출 → 기존 stream_url 연결 → 인증·복구 → 주행 병행·부하 시험. 첫 2근무일에 테스트 패턴의 EC2 재생이 안 되면 codec/HTTPS/ICE를 분리 진단하고 일정을 재산정한다. 녹화본을 사용하게 되면 반드시 녹화본으로 표시하고 실시간 기능 완료로 보고하지 않는다.

## 8. 검증과 수용 기준

다음 수치는 측정 결과가 아닌 초기 목표다. 시험 로그에는 날짜·호스트·버전·입력 주기·네트워크를 기록한다.

| ID | 시험 | 통과 기준 |
|---|---|---|
| A01 | ROS 입력 | `/eagleeye/image` 실제 JPEG 60초 수신·디코딩, type/QoS/해상도/Hz 기록. 토픽 목록에 보이는 것만으로 통과 금지 |
| A02 | EC2 경로 | HTTPS 관제 origin에서 WHIP 테스트 패턴→MediaMTX→WHEP 첫 프레임 성공, 협상 응답·선택 ICE 경로 기록 |
| A03 | 실제 카메라 | 640×480/입력 약 10Hz에서 유효 재생 평균 9fps 이상, 비율·색상 확인. 낮은 입력 Hz는 원인으로 구분 |
| A04 | 첫 프레임 | 정상 송출 중 신규 접속 20회, 클릭→첫 디코딩 프레임 p95 5초 이내 |
| A05 | FE 정리 | 차량 전환·화면 진입/이탈 20회, 이전 영상 혼입 없음, 불필요한 peer/timer 누적 없음 |
| A06 | 지연 | 정상 네트워크·입력 지속 시 최소 100개 표본, 센서 장면→브라우저 표시 p95 1초 이내. 정상 1명/3명 각각 기록 |
| A07 | 인증 | 익명·만료·잘못된 역할·다른 경로 publish 거부. 정상 관제 read/지정 publisher publish 성공 |
| A08 | 장애 | 영상 노드/MediaMTX 종료, 10초 네트워크 단절, 입력 중단 시험. FE는 마지막 새 프레임 후 2초 기준으로 중단 표시 |
| A09 | 복구·격리 | 입력과 네트워크 및 서버가 모두 정상화된 뒤 15초 이내 재생. 영상 노드만 재시작해 센서/제어 재시작 불필요 |
| A10 | 지속·부하 | 브라우저 3개로 30분, 크래시·시간에 따라 늘어나는 지연·지속적 메모리 증가 없음. CPU/RSS/네트워크 기록 |
| A11 | 주행 회귀 | 동일 시나리오의 영상 OFF/ON 비교. 제어 주기·지터·인지 지연을 기록하고 기존 테스트 통과 및 새 주행 실패 없음 |

E2E는 센서 영상 안의 식별 가능한 변화/시험 타임코드와 브라우저 표시를 함께 촬영해 비교하거나, 검증된 동일 시계·프레임 매핑을 사용한다. 송출 직전에 넣은 시각은 브리지 이전 지연을 포함하지 않으므로 해당 측정은 '브리지→화면'으로 별도 표시한다. WebRTC RTT는 E2E 영상 지연의 대체값이 아니다. 센서 재연결 수동 조작이 필요한 경우 그 시간을 자동 복구 시간에 섞지 않는다.

유닛 검증은 최신 프레임 폐기, 잘못된 JPEG/raw 형식, PTS 역행 방지, 재접속·종료를 중심으로 한다. 통합 검증은 실제 GStreamer와 MediaMTX로 수행한다. FE는 null URL·401·중단·전환·unmount를 시험한다. BE는 기존 인증/차량 API 회귀와 미디어 인증 action/path를 시험한다. 실제 MORAI/ROS/EC2 시험은 구현 단계이며 이 기획서 작성으로 통과한 것이 아니다.

## 9. 변경 대상과 충돌 해소

| 파일/영역 | 계획 | 계약/리뷰 |
|---|---|---|
| `ros2/eagleeye_video_bridge/` | 새 ROS 패키지, config/launch/tests/README | SIM |
| `ros2/eagleeye_common/.../dds_env.py` | `INDEX_VIDEO` 신규 할당(16 후보, 착수 시 충돌 재확인) | 공용 코드 리뷰 |
| `ros2/eagleeye_bringup/` | 영상 optional launch. 기존 주행 기동 기본값은 유지 | 공통 설정 리뷰 |
| `backend/src/config/env.ts`, `vehicleView.ts` | 기존 STREAM_URLS/stream_url 유지, 실제 URL 주입 검증 | 불필요한 API·DB 변경 없음 |
| `backend/src/` 인증 영역 | MediaMTX 내부 인증 콜백, 역할/path 검증 | BE·FE·INFRA, 인증 계약 추가 |
| `frontend/src/views/PatrolMonitoringView.vue` | 기존 `startWhep()`를 서비스/composable로 분리하고 화면 상태와 연결 | FE |
| `frontend/src/services/whep.ts` 또는 composable(제안) | ICE 완료, WHEP POST/session DELETE, JWT, peer 종료·재접속 구현 | FE; 최종 위치는 기존 구조에 맞춰 선택 |
| `frontend/src/__tests__/patrol-monitoring.spec.ts` 및 WHEP 단위 테스트 | 기존 화면 회귀 + offer/answer·정리·401·재접속 검증 | FE |
| `frontend/src/services/monitoring.ts`, `vite.config.ts` | local 분리 실행 시 Socket.IO 주소/프록시 정합. EC2 same-origin이면 설정 단순화 | FE·INFRA |
| 신규 `infra/media/` (제안 경로) | MediaMTX·Nginx·배포 문서·비밀 없는 env 예시 | INFRA. 실제 배포 파일 위치에 맞춰 최종 확정 |
| `docs/spec/14-API계약.md` §1·11·13 | OBS 화면→ROS 센서, 송출 WHIP, 배포 EC2, 인증 명시. 기존 WHEP URL 필드 유지 | 동결 변경: SIM·BE·FE·INFRA 관련 리뷰 |
| `docs/spec/06-토픽인터페이스ICD.md` | `/eagleeye/image` 실측 반영, 과거 `/perception/frame`의 보류/대체 명시 | 동결 변경: SIM·AI 리뷰. 기존 ICD 개정 작업과 통합 |
| `docs/spec/15-관제웹-배포.md`, `09-제어-관제연동.md`, `19-리스크.md` | JPEG/WebSocket 고정 문구·영상 comm 경유 제거, 새 경로·실패 대책 반영 | DOCS, 해당 소유 파트 검토 |
| `frontend/README.md` | 현재 Vue/WHEP 설명을 ROS 센서·WHIP 입력과 실제 복구/인증 동작에 맞게 갱신 | FE 영역 Story |
| 아키텍처 문서·다이어그램 | Express 표기, 센서 브리지/영상 브리지 구분, EC2 미디어 경로 | DOCS; 파생본도 함께 추적 |

동결 문서 변경을 리뷰 없이 자동 병합하지 않는다. 브랜치 형식은 저장소의 `{type}/{실제 Story 키}-{slug}`를 따른다. 비밀·.env·rosbag·캡처 영상은 Git에 넣지 않고 검증 결과에는 민감정보 없는 요약과 산출물 경로만 남긴다.

## 10. 착수 체크와 남은 확인

- [ ] 실제 ROS 호스트·담당 1명, 현재 Vue FE 담당, EC2 배포 담당 확인
- [x] `/eagleeye/image` 실제 수신, format·해상도·Hz·QoS 확인. stamp의 센서 기준 의미는 V04에서 PTS 계약과 함께 확정
- [ ] MORAI 카메라가 아직 UDP 수집에 사용 중이면 센서 설정 전환에 따른 수집 중단 범위와 전환 시간을 SIM·AI가 조정. 기획 단계에서 commType을 변경하지 않음
- [x] ROS_DOMAIN_ID=0·CycloneDDS·ParticipantIndex 16·WSL2 NAT/localhost 9090 전달을 현재 호스트에서 확인
- [x] 로컬 송출 런타임은 FFmpeg 8.1.2 WHIP muxer로 고정하고 H.264 Baseline 테스트 패턴 재생 확인. Ubuntu 22.04 기본 GStreamer 1.20은 `whipclientsink` 기준에 미달하여 첫 구현에서 제외
- [ ] EC2 배포 전 WHIP publish 인증 헤더 전달과 운영 바이너리/이미지 digest 고정
- [ ] EC2 공인 주소·도메인·TLS·SG·실제 서버 자원 확인
- [ ] 인증 callback 경로/권한, bbox 후속 범위와 WEB-01 단계 완료 기준 계약에 반영
- [ ] 영상 OFF/ON 주행 회귀의 기준 시나리오·현재 성능 기록

위 값이 미확인이어도 테스트 패턴·입력 어댑터·FE 상태 UI의 독립 개발은 가능하다. 실제 ROS 및 EC2 통합 완료 판정에는 확인 결과가 필요하다.

## 11. 외부 기술 근거

2026-09-17 확인. 설정 예시는 채택 버전에서 다시 검증하고 버전을 잠근다.

- [MediaMTX GStreamer 송출](https://mediamtx.org/docs/publish/gstreamer): WHIP 송출과 H.264 baseline 예제, GStreamer 버전 조건.
- [GStreamer whipclientsink](https://gstreamer.freedesktop.org/documentation/rswebrtc/whipclientsink.html): rswebrtc plugin과 지원 입력.
- [MediaMTX WebRTC 연결](https://mediamtx.org/docs/features/webrtc-specific-features): 코덱 제한, 공개 주소·UDP/TCP·TURN 경로.
- [MediaMTX 웹 플레이어](https://mediamtx.org/docs/read/web-browsers): reader.js, WHEP 주소, srcObject 연결·종료.
- [MediaMTX 인증](https://mediamtx.org/docs/features/authentication): 외부 HTTP 검증 및 action/path 기반 권한.

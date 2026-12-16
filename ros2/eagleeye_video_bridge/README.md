# eagleeye_video_bridge — ROS 카메라 WebRTC 송출

MORAI 카메라를 ROS 2 `/eagleeye/image`로 받아 H.264/WHIP으로 MediaMTX에
송출하는 패키지다. ROS 입력 검증과 GStreamer H.264/WHIP publisher가 구현되어
있다. callback은 용량 1의 최신 프레임 버퍼만 갱신하므로 인코더가 느려져도
과거 프레임이 누적되지 않는다.

현재 실제 입력 경로:

```text
MORAI /image_jpeg/compressed (rosbridge)
  → eagleeye_perception sensor_bridge
  → ROS 2 /eagleeye/image (sensor_msgs/CompressedImage, BEST_EFFORT)
  → eagleeye_video_bridge camera_whip
  → GStreamer H.264 Baseline / WebRTC WHIP
  → EC2 MediaMTX pv_001
```

## Story 192 전송 방식 변경 기록

### 처음 선택한 방식

첫 구현은 FFmpeg 8.1.2의 WHIP muxer를 사용했다.

```text
ROS 2 CompressedImage
  → 최신 JPEG 프레임 버퍼
  → FFmpeg image2pipe / x264 zerolatency
  → HTTPS WHIP SDP 교환
  → ICE-UDP 8189 / DTLS / SRTP
  → MediaMTX
```

로컬 WSL2에서는 이 경로로 실제 MORAI 전방 영상을 MediaMTX에 게시하고
Windows 브라우저에서 재생했다. 그러나 EC2 통합에서는 WHIP HTTP 요청은
성공했지만 FFmpeg가 미디어 전송 단계에서 `DTLS handshake timeout=5000ms`로
종료됐다. 즉 ROS 2나 H.264 인코딩 문제가 아니라, WHIP 협상 이후 사용하는
ICE 미디어 경로가 연결되지 않은 문제였다.

WHIP과 WHEP는 HTTP 기반 WebRTC 협상 규약이다. 영상 패킷 자체가 HTTPS POST
응답으로 계속 전송되는 것은 아니다. 따라서 `https://.../pv_001/whip`에
접근할 수 있어도 별도의 ICE 전송 경로가 막히면 영상은 게시되지 않는다.

### UDP 8189를 사용할 수 없었던 이유

2026-09-17에 다음을 순서대로 확인했다.

1. EC2 MediaMTX 컨테이너는 TCP와 UDP 8189를 모두 게시하고 있었다.
2. EC2의 `ss -lunp`에서 Docker proxy가 `0.0.0.0:8189/udp`를 정상 수신
   대기하고 있었다.
3. Docker nftables에는 UDP 8189를 MediaMTX 컨테이너로 전달하는 규칙이
   생성돼 있었다.
4. Windows에서 EC2 TCP 8189 연결은 성공했다.
5. Windows에서 UDP 8189 테스트 패킷을 반복 전송하면서 EC2
   `tcpdump -Q in`으로 확인했지만 인바운드 패킷이 출력되지 않았다.
6. nftables의 TCP 8189 규칙은 패킷 카운터가 증가했지만 UDP 8189 규칙은
   계속 `0 packets`였다.

따라서 UDP 패킷은 MediaMTX나 Ubuntu 방화벽에 도달하기 전에 AWS 공개
방화벽 계층에서 차단된 것으로 판단했다. 서버는 Lightsail 계열 Role인
`AmazonLightsailInstanceRole`을 사용하고 있었고, 제공받은 권한은 다음
조회에도 거부됐다.

```text
lightsail:GetInstances       → AccessDeniedException
ec2:DescribeSecurityGroups   → UnauthorizedOperation
```

제공받은 서버 주소와 PEM은 Ubuntu 내부 관리 권한만 제공한다. Lightsail
방화벽 조회·UDP 포트 개방·IAM 정책 변경 권한은 제공하지 않는다. UFW에
규칙을 추가하더라도 AWS 공개 방화벽에서 먼저 차단된 패킷을 복구할 수 없다.
ROS 2는 카메라 토픽을 로컬 프로세스 사이에서 전달하고, WebRTC ICE는 로컬
PC와 EC2 사이에서 미디어를 운반하므로 둘은 서로 다른 통신 계층이다.

### 최종 결정: GStreamer WHIP + ICE-TCP

WHIP URL과 MediaMTX, 프런트엔드 WHEP 계약은 유지하고 송출 구현만 변경했다.

```text
ROS 2 CompressedImage
  → 최신 JPEG 프레임 1개
  → GStreamer fdsrc / jpegparse / jpegdec
  → x264enc zerolatency / H.264 Baseline
  → rtph264pay / webrtcbin / libnice
  → HTTPS WHIP SDP 교환
  → ICE-UDP 비활성화 / ICE-TCP 8189 전용
  → MediaMTX → 관제 WHEP
```

Ubuntu 22.04 기본 GStreamer에는 최신 `whipclientsink`가 없으므로 프로젝트
helper가 WHIP POST와 SDP answer 적용, 세션 DELETE를 담당한다. 실제
ICE/DTLS/SRTP와 TCP 후보 선택은 `webrtcbin`과 libnice가 담당한다. TCP
8189는 기존 외부 연결 시험에서 성공했으므로 AWS 방화벽을 변경하지 않고
사용할 수 있다. 구현은 `ice-udp=false`, `ice-tcp=true`를 명시해 UDP 후보의
타임아웃을 기다리지 않는다. ROS 노드와 helper 사이의 JPEG는 multipart로
프레이밍하여 OS 파이프가 프레임을 분할·병합해도 경계를 잃지 않는다.

## 지금까지 수행한 조치

| 영역 | 조치 및 결과 |
|---|---|
| MORAI/ROS | MORAI 카메라를 rosbridge `:9090`에 연결하고 `/eagleeye/image` 발행 확인 |
| ROS QoS | `sensor_msgs/msg/CompressedImage`, BEST_EFFORT, VOLATILE로 송수신 정합 |
| DDS | ROS_DOMAIN_ID 0, CycloneDDS, 영상 노드 ParticipantIndex 16 적용 |
| 로컬 미디어 | MediaMTX 1.21.0 설치, `pv_001` WHIP→WHEP 실제 영상 재생 확인 |
| EC2 미디어 | MediaMTX 컨테이너 health, Nginx HTTPS 프록시, API/metrics smoke test 통과 |
| 접근 제어 | 당시 송출 공인 IP `<송출 PC 공인 IP>/32`를 publish 허용 목록에 반영 |
| 네트워크 | TCP 8189 성공, UDP 8189 미도달, Docker UDP 카운터 0 확인 |
| AWS 권한 | Lightsail/EC2 조회 권한 부재 확인, PEM만으로 공개 방화벽 변경 불가 판정 |
| 송출기 | FFmpeg WHIP 프로세스를 GStreamer `webrtcbin` helper로 교체 |
| 지연 제어 | Python 최신 프레임 슬롯 1개와 GStreamer leaky queue 적용 |
| 복구 | 입력이 2초 중단되면 세션 종료, 다음 프레임에서 helper 재시작 |

AWS CLI 설치는 조사 목적으로만 수행했다. 개인 Access Key를 서버에 저장하거나
`aws configure`를 실행하지 않았으며, 인스턴스 Role의 읽기 권한만 시험했다.

## 성능 평가

### 측정 완료 항목

| 시험 | 결과 | 판정 |
|---|---:|---|
| MORAI ROS 입력 98초 | 980 JPEG, 평균 10.01fps | 통과 |
| 입력 프레임 | 640×480, 평균 약 61.7KiB, invalid 0 | 통과 |
| 기존 FFmpeg 로컬 안정 구간 60초 | ROS 수신 600, 인코더 전달 600, 추가 드롭 0 | 통과 |
| 기존 로컬 WebRTC | H.264 Baseline 640×480, 브라우저 reader 1, inbound frame error 0 | 통과 |
| 기존 FFmpeg EC2 송출 | WHIP 성공 후 DTLS 5초 timeout | 실패 — UDP 경로 |
| EC2 TCP 8189 | 외부 TCP 연결 및 Docker 카운터 증가 | 통과 |
| EC2 UDP 8189 | tcpdump 미수신, Docker 카운터 0 | 실패 — AWS 상위 방화벽 |
| GStreamer 설치 | 1.20.3, webrtcbin/x264enc/libnice/PyGObject 인식 | 통과 |
| 합성 JPEG → EC2 WHIP | SDP 교환, `connection-state=connected` | 통과 |
| ICE 전송 경로 | `172.23.111.241 → <EC2 공인 IP>:8189` TCP `ESTAB` | 통과 |
| ICE-TCP 연속 송출 | 640×480 10fps, 62초 연결 유지 | 통과 |
| 62초 시점 자원 | helper CPU 6.1%, RSS 약 55.9MiB | 참고값 |
| 62초 TCP 누계 | 송신 2,790,076B, 수신 8,848B | 참고값 |
| 운영 WHEP endpoint | HTTPS OPTIONS 204, SDP POST 지원 확인 | 통과 |
| 실제 MORAI → EC2 | MORAI 재연결 후 별도 측정 | 대기 |

기존 FFmpeg 로컬 결과는 카메라 입력·JPEG 처리·H.264 설정의 기준값으로
유효하지만, 새 GStreamer ICE-TCP의 EC2 성능을 대신하지 않는다.

### ICE-TCP 성능 판단

TCP는 손실 패킷을 재전송하고 순서를 보장하므로 깨진 프레임에는 유리하지만,
손실이 발생하면 뒤 패킷도 기다리는 head-of-line blocking 때문에 UDP보다
지연이 커질 수 있다. 현재 기준인 640×480, 10fps, 약 1Mbps, 단일 스트림은
TCP로 시연 가능한 부하로 판단한다. 이를 원격 운전용 초저지연 보장으로
해석하지 않으며, 차량 제어·상태 WebSocket은 영상 연결과 분리한다.

새 구현의 최종 통과 기준과 현재 상태는 다음과 같다.

- WebRTC `connected`와 로컬 TCP 8189 `ESTAB` 확인 — 통과
- EC2 `pv_001` 게시 상태 60초 이상 유지 — 합성 62초 통과, MORAI 대기
- 관제 브라우저 유효 재생 평균 9fps 이상
- 최신 프레임 드롭 수와 CPU·메모리 사용량 기록
- 입력 또는 네트워크 복구 후 15초 이내 재생 재개
- 영상 ON/OFF 비교에서 기존 인지·판단·제어 테스트 실패가 추가되지 않음

합성 입력 결과는 전송 구현과 네트워크를 검증하지만 실제 MORAI 검증을
대체하지 않는다. 위 대기 항목은 MORAI 카메라를 재연결한 뒤 같은 절차로
추가 기록한다. 시험 소스를 종료한 직후의 `connection-state=failed`는 원격
장애가 아니라 입력 프로세스 종료에 따른 세션 폐기 결과다.

## 1단계 실행

ROS 2 Humble 환경에서 리포지토리의 `ros2/`를 워크스페이스 루트로 사용한다.

```bash
cd <repo>/ros2
source /opt/ros/humble/setup.bash
source ~/morai_ws/install/setup.bash
source ~/eagleeye_msgs_ws/install/setup.bash 2>/dev/null || true
colcon build --packages-select eagleeye_common eagleeye_perception eagleeye_video_bridge --symlink-install
source install/setup.bash
```

터미널 1에서 기존 센서 브리지를 실행한다.

```bash
ros2 run eagleeye_perception sensor_bridge
```

MORAI의 Camera Sensor Settings에서 카메라를 `Disconnect → Connect`한다.
브리지 로그에 `image` 수신 건수가 증가해야 한다.

터미널 2에서 토픽과 진단 노드를 실행한다.

```bash
source <repo>/ros2/install/setup.bash
ros2 topic info -v /eagleeye/image
timeout 60 ros2 run eagleeye_video_bridge camera_probe
```

통과 기준:

- publisher와 subscription 타입이 `sensor_msgs/msg/CompressedImage`
- QoS가 BEST_EFFORT로 매칭
- 첫 유효 JPEG가 640×480으로 확인
- 60초 동안 평균 주기가 약 10fps이고 invalid frame이 0건
- 프레임 수신 중단 경고가 없음

화면을 먼저 보고 싶으면 다음 명령을 별도 터미널에서 사용할 수 있다.

```bash
ros2 run rqt_image_view rqt_image_view /eagleeye/image
```

`ros2 topic list`에 이름만 보이는 것은 통과가 아니다. 실제 프레임 수와 진단
로그가 증가해야 한다. RELIABLE 구독은 기존 BEST_EFFORT publisher와 매칭되지
않으므로 사용하지 않는다.

## 로컬 WebRTC 송출

Ubuntu 22.04에 GStreamer WebRTC 의존성을 먼저 설치한다.

```bash
cd <repo>
bash ros2/eagleeye_video_bridge/scripts/install_gstreamer_webrtc.sh
```

먼저 리포지토리 루트에서 MediaMTX를 실행한다.

```bash
~/.local/bin/mediamtx infra/media/mediamtx.local.yml
```

센서 브리지가 실행 중인 ROS 2 환경에서 다음 노드를 실행한다.

```bash
ros2 run eagleeye_video_bridge camera_whip
```

Windows 브라우저의 `http://<WSL_IP>:8889/pv_001` 또는 관제 프런트엔드의
WHEP URL `http://<WSL_IP>:8889/pv_001/whep`에서 재생한다. 입력이 2초 이상
끊기면 GStreamer 세션을 종료하고, 다음 유효 프레임이 들어올 때 자동
재시작한다. GStreamer `webrtcbin`의 libnice는 UDP를 비활성화하고 MediaMTX가
제공한 ICE-TCP 후보만 사용한다. 운영 EC2에는 TCP 8189가 열려 있어야 한다.

주요 파라미터:

- `whip_url`: MediaMTX publisher endpoint
- `python_binary`: GStreamer helper를 실행할 시스템 Python 경로
- `fps`, `gop_size`, `video_bitrate_kbps`: H.264 인코딩 설정
- `connect_timeout_sec`: WHIP HTTP 요청 제한 시간
- `stale_after_sec`: 입력 중단으로 판단할 시간

EC2 송출:

```bash
ros2 run eagleeye_video_bridge camera_whip --ros-args \
  -p whip_url:=https://j15a205.p.ssafy.io/pv_001/whip
```

성공 로그는 `WHIP SDP 교환 완료` 뒤
`WebRTC connection-state=connected` 또는 `connected` 이후 `completed`로
이어진다. `streaming=True`는 helper 프로세스가 실행 중이라는 뜻이므로,
연결 성공 여부는 반드시 위 WebRTC 상태와 MediaMTX 로그로 함께 확인한다.

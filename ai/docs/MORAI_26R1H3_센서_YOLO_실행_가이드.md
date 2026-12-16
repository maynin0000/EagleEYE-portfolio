# MORAI 26.R1.H3 센서·YOLO·데이터 수집 실행 가이드

> 작성 및 검증일: 2026-09-02
> 대상 프로젝트: `S15P21A205`
> 대상 환경: Windows + PowerShell + MORAI SIM: Drive 26.R1.H3
> 목적: 새 팀원이 같은 설정으로 센서 UDP 수신, YOLO 차량 탐지, 센서 원시 데이터 저장, 주·야간 이미지 수집까지 재현할 수 있게 한다.

---

## 0. 이 문서에서 재현하는 것

이 문서를 처음부터 순서대로 따르면 다음 작업을 수행할 수 있다.

1. 프로젝트용 Python 가상환경 생성
2. CUDA를 사용하는 YOLO 실행 환경 설치
3. MORAI의 Camera, 3D LiDAR, GPS, IMU 네트워크 설정과 선택적 2D LiDAR 설정
4. 전방 카메라 UDP 도달 여부 확인
5. YOLO11n으로 `car`만 실시간 탐지·추적
6. Camera, GPS, 3D LiDAR, IMU의 원시 UDP 데이터를 동시에 저장
7. 주간 10장, 야간 10장의 전방 카메라 이미지를 수집
8. NPC 차량 배치와 Ego 차량 위치 초기화
9. 흔히 발생한 포트 충돌, `Waiting for camera packets...`, CUDA, PowerShell 문제 해결

현재 구현에서 Radar는 예외다. MORAI 26.R1의 Radar는 UDP를 지원하지 않고 ROS/ROS2로만 전송한다. 따라서 기본 원시 데이터 저장 명령에서는 Radar를 제외하고, ROS2가 준비된 환경에서만 선택적으로 rosbag으로 저장한다.

---

## 1. 최종 구성 한눈에 보기

### 1.1 검증한 PC 및 패키지

| 구분 | 실제 검증 값 |
| --- | --- |
| 운영체제/터미널 | Windows, PowerShell |
| MORAI | SIM: Drive 26.R1.H3 |
| Python | 3.12.10 |
| GPU | NVIDIA GeForce RTX 4050 Laptop GPU |
| PyTorch | `2.13.0+cu130` |
| TorchVision | `0.28.0+cu130` |
| PyTorch CUDA 런타임 | 13.0 |
| Ultralytics | `8.4.137` |
| YOLO 모델 | `yolo11n.pt` |
| OpenCV | `5.0.0.93` |
| NumPy | `2.5.2` |
| lap | `0.5.13` |
| 추적기 | Ultralytics `botsort.yaml` |

위 버전은 이 PC에서 실제 동작을 확인한 조합이다. 팀원 PC의 NVIDIA 드라이버가 CUDA 13.0 빌드를 지원하지 않는다면 임의의 CUDA 패키지를 섞지 말고, PyTorch 공식 설치 선택기에서 해당 PC에 맞는 CUDA 빌드를 골라 `torch`와 `torchvision`을 함께 설치한다.

### 1.2 최종 포트 표

MORAI와 Python 프로그램을 **같은 Windows PC**에서 실행하는 기준이다.

| 센서 | 통신 | Host Sensor IP | Host Sensor Port | Destination IP | Destination Port | 현재 상태 |
| --- | --- | ---: | ---: | ---: | ---: | --- |
| Camera | UDP | `127.0.0.1` | `10092` | `127.0.0.1` | `9092` | 검증 완료 |
| 2D LiDAR | UDP | `127.0.0.1` | `10093` | `127.0.0.1` | `9093` | 선택 기능, 현재 미사용 |
| GPS | UDP | `127.0.0.1` | `10094` | `127.0.0.1` | `9094` | 검증 완료 |
| 3D LiDAR | UDP | `127.0.0.1` | `12368` | `127.0.0.1` | `2368` | 검증 완료 |
| IMU | UDP | `127.0.0.1` | `10195` | `127.0.0.1` | `9195` | 검증 완료 |
| Radar | ROS2 | 해당 없음 | 해당 없음 | 해당 없음 | `/radar/scan` | 선택 기능, 미검증 |

중요한 규칙은 다음과 같다.

- `Host Sensor Port`는 MORAI가 송신할 때 쓰는 **출발지 포트**다.
- `Destination Port`는 Python 수신 프로그램이 열어 기다리는 **목적지 포트**다.
- 같은 센서에서 Host와 Destination 포트를 같게 두지 않는다.
- 센서끼리도 포트를 겹치지 않는다.
- Python 명령의 `--port`에는 Host 포트가 아니라 **Destination Port**를 넣는다.
- 다른 PC로 데이터를 보내는 경우에만 `127.0.0.1` 대신 각 PC의 실제 IPv4 주소를 사용한다.

### 1.3 현재 제공되는 프로그램

| 파일 | 역할 |
| --- | --- |
| `tools/morai-sensor-tester/morai_sensor_tool.py` | `probe`로 UDP 연결 검사, `record`로 원시 센서 저장, `inspect`로 `.mraw` 확인 |
| `tools/morai-camera-tester/morai_camera_tool.py` | `yolo`로 차량 추적, `capture`로 주·야간 이미지 수집 |
| `tools/morai-fusion-tester/morai_fusion_tool.py` | `overlay`·`fuse`로 카메라–LiDAR 결합, `video`로 원시 카메라 영상 변환 |

실행은 모두 저장소 최상위 폴더에서 한다.

```powershell
Set-Location "자신의\S15P21A205\경로"
```

팀원 PC의 경로가 다르면 자신의 저장소 경로로 바꾼다.

---

## 2. 최초 1회: PowerShell과 Python 환경 준비

### 2.1 PowerShell을 사용하는 이유

이 프로젝트의 Windows 실행 명령은 PowerShell 기준이다. Git Bash에서는 `\.\`가 Windows 실행 경로로 처리되지 않아 다음과 같은 오류가 발생할 수 있다.

```text
bash: ..venvScriptspython.exe: command not found
```

VS Code 하단 터미널이 Git Bash라면 새 터미널을 열 때 프로필을 PowerShell로 선택한다. Git Bash를 꼭 사용해야 한다면 경로를 `./.venv/Scripts/python.exe`처럼 `/`로 써야 하지만, 팀 공통 명령은 PowerShell로 통일한다.

### 2.2 Python 확인

```powershell
py --version
py -0p
```

검증 환경은 Python 3.12.10이다. `py` 명령 자체가 없다면 먼저 Python 3.12를 설치하고, 설치 화면에서 **Add Python to PATH**를 활성화한다.

### 2.3 가상환경 생성

PowerShell 스크립트 실행이 막히는 경우 현재 터미널 프로세스에만 허용한다. 관리자 권한은 필요 없다.

```powershell
Set-ExecutionPolicy -Scope Process -ExecutionPolicy RemoteSigned
py -3.12 -m venv .venv
.\.venv\Scripts\Activate.ps1
```

명령줄 앞에 `(.venv)`가 표시되면 활성화된 것이다. 다만 이후 명령은 활성화 여부와 무관하게 정확한 인터프리터를 쓰도록 `\.venv\Scripts\python.exe`를 직접 지정한다.

### 2.4 패키지 설치

Windows 한글 터미널에서 `pip` 출력의 특수문자 때문에 CP949 인코딩 오류가 나는 것을 막기 위해 현재 터미널에서 UTF-8 모드를 켠다.

```powershell
$env:PYTHONUTF8 = "1"
.\.venv\Scripts\python.exe -m pip install --upgrade pip
```

현재 검증한 CUDA 조합을 설치한다.

```powershell
.\.venv\Scripts\python.exe -m pip install torch==2.13.0+cu130 torchvision==0.28.0+cu130 --index-url https://download.pytorch.org/whl/cu130
```

YOLO와 나머지 패키지를 설치한다.

```powershell
.\.venv\Scripts\python.exe -m pip install ultralytics==8.4.137 opencv-python==5.0.0.93 numpy==2.5.2 lap==0.5.13
```

`yolo11n.pt`가 PC에 없으면 첫 YOLO 실행 때 Ultralytics가 모델 파일을 내려받는다. 이때는 인터넷 연결이 필요하다. 다운로드가 막히는 환경이라면 팀에서 검증한 `yolo11n.pt`를 저장소 최상위에 직접 놓는다. 모델 파일과 수집 결과는 `.gitignore`에 의해 Git에 포함되지 않는다.

### 2.5 CUDA 확인

```powershell
.\.venv\Scripts\python.exe -c "import torch; print('torch=', torch.__version__); print('cuda runtime=', torch.version.cuda); print('available=', torch.cuda.is_available()); print('gpu=', torch.cuda.get_device_name(0) if torch.cuda.is_available() else 'CPU only')"
```

정상 예시는 다음과 같다.

```text
torch= 2.13.0+cu130
cuda runtime= 13.0
available= True
gpu= NVIDIA GeForce RTX 4050 Laptop GPU
```

`available=False`이면 YOLO 실행 전에 [11.4 CUDA가 False일 때](#114-cuda가-false일-때)를 확인한다.

### 2.6 설치 버전 확인

```powershell
.\.venv\Scripts\python.exe -c "import importlib.metadata as m; [print(f'{n}=={m.version(n)}') for n in ['torch','torchvision','ultralytics','opencv-python','numpy','lap']]"
```

---

## 3. MORAI 센서 공통 설정

### 3.1 센서 추가 및 네트워크 선택

1. MORAI에서 사용할 Ego 차량과 맵을 연다.
2. Ego 차량에 Camera, 2D LiDAR, 3D LiDAR, GPS, IMU 센서를 설치한다.
3. 각 센서를 선택하고 `Sensor Network`를 `UDP`로 바꾼다.
4. [1.2 최종 포트 표](#12-최종-포트-표)의 값을 입력한다.
5. 센서마다 `Connect`를 누른다.
6. Radar는 UDP가 없으므로 지금 단계에서는 연결하지 않는다.

같은 PC의 MORAI와 Python 사이에서는 다음 IP가 맞다.

```text
Host Sensor IP = 127.0.0.1
Destination IP = 127.0.0.1
```

### 3.2 권장 센서 속도

현재 노트북에서 기능 확인과 초기 데이터 수집에 사용한 값이다.

| 센서 | 권장 설정 | 비고 |
| --- | ---: | --- |
| Camera | 10 Hz | YOLO 테스트 및 이미지 수집에 충분 |
| GPS | 10 Hz | UDP 패킷은 RMC/GGA 두 문장이므로 약 20 packet/s로 보일 수 있음 |
| 2D LiDAR | 5 Hz | 실제 수신 약 4.8 Hz |
| 3D LiDAR | 5 Hz | 다수 UDP 패킷으로 쪼개져 초당 수백 packet이 정상 |
| IMU | 20 Hz | 실제 수신 약 20 Hz |
| Radar | 10 Hz | ROS2를 사용할 때의 시작값, 아직 미검증 |

설정값보다 실제 수신률이 낮을 수 있다. MORAI의 Target FPS, 현재 시뮬레이터 FPS, 장면 복잡도와 GPU 부하가 센서 전송률에 영향을 준다.

### 3.3 Camera 상세 설정

YOLO와 데이터 수집 단계에서는 다음 값으로 시작한다.

| 항목 | 값 |
| --- | --- |
| Model | `Camera` |
| Ground Truth | `None` (일반 RGB/Intensity 화면) |
| Frame Rate | `10 Hz` |
| Compression Ratio | `90` |
| Width | `640` |
| Height | `480` |
| Horizontal FOV | `90` |
| Viz Bounding Box 2D | Off |
| Viz Bounding Box 3D | Off |
| Sensor Network | UDP |
| Host Sensor IP / Port | `127.0.0.1` / `10092` |
| Destination IP / Port | `127.0.0.1` / `9092` |

`Viz Bounding Box 2D/3D`는 MORAI 화면에 검출 정답을 시각화하는 옵션이지 YOLO 실행에 필요한 옵션이 아니다. 성능을 위해 꺼 둔다.

### 3.4 나머지 센서 네트워크 값

#### 2D LiDAR

```text
Sensor Network     UDP
Host Sensor IP     127.0.0.1
Host Sensor Port   10093
Destination IP     127.0.0.1
Destination Port   9093
Rotation Rate      5 Hz
```

#### GPS

```text
Sensor Network     UDP
Host Sensor IP     127.0.0.1
Host Sensor Port   10094
Destination IP     127.0.0.1
Destination Port   9094
Data Rate          10 Hz
```

#### 3D LiDAR

```text
Sensor Network     UDP
Host Sensor IP     127.0.0.1
Host Sensor Port   12368
Destination IP     127.0.0.1
Destination Port   2368
Rotation Rate      5 Hz
```

3D LiDAR의 바이트 형식은 MORAI에서 선택한 LiDAR 모델에 따라 다르다. 현재 저장 프로그램은 datagram을 그대로 보존하며, 나중에 point cloud로 변환할 때는 선택한 MORAI LiDAR 모델과 일치하는 Velodyne 드라이버 설정을 사용해야 한다. 팀원은 데이터 수집 전에 선택한 모델명도 실험 기록에 남긴다.

#### IMU

```text
Sensor Network     UDP
Host Sensor IP     127.0.0.1
Host Sensor Port   10195
Destination IP     127.0.0.1
Destination Port   9195
Data Rate          20 Hz
```

혼동하기 쉬운 부분은 **Host가 10195, Destination이 9195**라는 점이다. 프로그램 실행 옵션도 `--imu-port 9195`다.

#### Radar

MORAI 26.R1 Radar는 ROS/ROS2만 지원한다. UDP 포트를 임의로 넣지 않는다.

```text
ROS2 message  morai_ros2_msgs/msg/RadarDetections
Topic         /radar/scan
QOS           Sensor Data
```

Radar까지 저장하려면 Windows와 별도로 ROS2가 정상 구성돼 있어야 하며, `ros2 topic list`에서 `/radar/scan`이 확인돼야 한다.

---

## 4. 가장 먼저 카메라 UDP 연결 검사

YOLO를 바로 실행하기 전에 작은 검사 프로그램으로 카메라 패킷이 오는지 확인한다. MORAI Camera의 Destination Port가 `9092`인지 확인하고 `Connect`를 누른 뒤 실행한다.

```powershell
.\.venv\Scripts\python.exe .\tools\morai-sensor-tester\morai_sensor_tool.py probe --port 9092 --timeout 10
```

정상이라면 수신한 datagram 수와 `camera_header_MOR` 수가 0보다 크게 표시된다. 이 검사는 이미지 탐지까지 하지 않고 UDP 도달 여부만 분리해서 확인한다.

중요: 한 포트는 한 번에 한 프로그램만 점유한다. `probe`, `yolo`, `capture`, `record` 중 카메라 `9092`를 사용하는 명령을 동시에 두 개 실행하지 않는다. 검사 명령이 끝난 뒤 다음 명령을 실행한다.

---

## 5. YOLO `car` 실시간 탐지·추적

### 5.1 기본 실행

MORAI를 실행하고 Camera UDP를 Connect한 상태에서 다음 명령을 실행한다.

```powershell
.\.venv\Scripts\python.exe .\tools\morai-camera-tester\morai_camera_tool.py yolo --port 9092 --device 0
```

- `--device 0`: 첫 번째 NVIDIA GPU 사용
- `--port 9092`: Camera Destination Port
- 창에서 `Q` 또는 `Esc`: 종료
- 기본 모델: `yolo11n.pt`
- 기본 신뢰도 임계값: `0.35`
- 기본 입력 크기: `640`
- 기본 추적기: `botsort.yaml`

현재 코드는 COCO class ID `2`, 즉 **`car`만** 모델에 전달한다. `truck`, `bus`, `motorcycle` 등은 표시하거나 저장하지 않는다.

### 5.2 화면의 파란색 선 의미

차량 박스 중앙을 따라 보이는 청록색/파란색 선은 BoT-SORT가 부여한 동일 차량 ID의 최근 이동 궤적이다. 기본적으로 최근 30개 중심점을 연결한다.

이 선은 다음을 의미하지 않는다.

- 음주운전 판정 결과가 아님
- 이상주행 판정 결과가 아님
- 차선 중심이나 주행 경로 정답이 아님

궤적을 사실상 끄려면 다음처럼 길이를 1로 둔다.

```powershell
.\.venv\Scripts\python.exe .\tools\morai-camera-tester\morai_camera_tool.py yolo --port 9092 --device 0 --trail-length 1
```

### 5.3 결과 CSV

기본 저장 위치는 다음과 같다.

```text
ai/runs/morai_tracks.csv
```

각 탐지/추적 행에는 다음 필드가 저장된다.

```text
sim_time_s, wall_time_unix_s, frame_id, track_id,
class_id, class_name, confidence,
x1, y1, x2, y2, center_x, center_y, width, height,
image_width, image_height
```

이 CSV의 `track_id`별 `center_x`, `center_y`, 박스 크기 변화를 시계열로 묶으면 이후 표적 차량 궤적 특징 추출의 입력으로 쓸 수 있다. 단, 이미지 픽셀 좌표만으로 실제 횡거리·속도·차선 이탈량을 바로 확정해서는 안 된다. LiDAR/Radar 거리와 차선 또는 HD Map 기준을 결합해야 한다.

### 5.4 유용한 실행 예시

CPU로 강제 실행:

```powershell
.\.venv\Scripts\python.exe .\tools\morai-camera-tester\morai_camera_tool.py yolo --port 9092 --device cpu
```

신뢰도와 입력 크기 변경:

```powershell
.\.venv\Scripts\python.exe .\tools\morai-camera-tester\morai_camera_tool.py yolo --port 9092 --device 0 --conf 0.45 --imgsz 640
```

첫 번째 검출 화면 저장:

```powershell
.\.venv\Scripts\python.exe .\tools\morai-camera-tester\morai_camera_tool.py yolo --port 9092 --device 0 --save-first ai\runs\first_yolo_frame.jpg
```

화면 없이 300 프레임 처리:

```powershell
.\.venv\Scripts\python.exe .\tools\morai-camera-tester\morai_camera_tool.py yolo --port 9092 --device 0 --no-display --max-frames 300
```

---

## 6. 사용 UDP 센서 원시 데이터 동시 저장

### 6.1 저장 전 확인

다음 센서를 MORAI에서 Connect한다.

- Camera
- GPS
- 3D LiDAR
- IMU

2D LiDAR가 필요한 경우에만 MORAI에서 Connect하고 실행 명령에 `--enable-lidar2d`를 추가한다.

YOLO, 카메라 촬영 프로그램, UDP probe 등 동일 포트를 사용하는 다른 Python 프로그램은 모두 종료한다. Radar는 이 단계에서 제외한다.

### 6.2 15초 테스트 저장

IMU는 기본 비활성화 옵션이므로 `--enable-imu`를 지정한다. Destination Port 기본값은 실제 검증값인 `9195`이며, MORAI 설정이 다를 때만 `--imu-port`로 재정의한다.

```powershell
.\.venv\Scripts\python.exe .\tools\morai-sensor-tester\morai_sensor_tool.py record --enable-imu --imu-port 9195 --duration 15
```

실행 중 각 센서별 packet 수, bytes, packet/s가 주기적으로 출력된다. 15초 후 자동으로 종료된다.

### 6.3 원하는 시간만큼 저장

60초 저장:

```powershell
.\.venv\Scripts\python.exe .\tools\morai-sensor-tester\morai_sensor_tool.py record --enable-imu --imu-port 9195 --duration 60
```

직접 종료할 때까지 저장:

```powershell
.\.venv\Scripts\python.exe .\tools\morai-sensor-tester\morai_sensor_tool.py record --enable-imu --imu-port 9195 --duration 0
```

`--duration 0` 실행은 `Ctrl+C`로 안전하게 종료한다. 프로그램이 종료 정리 단계를 수행해야 `summary.json`까지 정상 작성된다.

### 6.4 저장 결과

기본 결과 폴더는 다음 형식이다.

```text
ai/datasets/
└─ raw/
   └─ YYYYMMDD_HHMMSS/
      ├─ metadata.json
      ├─ summary.json
      ├─ camera.mraw
      ├─ gps.mraw
      ├─ lidar3d.mraw
      └─ imu.mraw
```

`--enable-lidar2d`를 사용한 세션에는 `lidar2d.mraw`도 생성된다.

가장 최근 세션 목록 확인:

```powershell
Get-ChildItem .\ai\datasets\raw | Sort-Object LastWriteTime -Descending
```

특정 세션의 설정과 결과 확인:

```powershell
Get-Content .\ai\datasets\raw\세션폴더명\metadata.json -Encoding UTF8
Get-Content .\ai\datasets\raw\세션폴더명\summary.json -Encoding UTF8
```

`metadata.json`은 어떤 포트와 옵션으로 수집했는지 남기며, `summary.json`은 센서별 packet 수, byte 수, 수신률과 첫 packet의 프로토콜 미리보기를 남긴다.

### 6.5 `.mraw` 파일 형식

`.mraw`는 MORAI UDP payload를 CSV 등으로 가공해 버리는 파일이 아니다. 수신한 각 UDP datagram의 경계를 유지하며 그대로 보존하는 프로젝트 전용 컨테이너다.

파일 시작 magic:

```text
MORAW01\n
```

각 record:

```text
uint64  receive_time_ns   little-endian
uint32  payload_size      little-endian
4 byte  sender IPv4
uint16  sender_port       little-endian
N byte  original UDP payload
```

Python에서 읽을 때는 `tools/morai-sensor-tester/morai_sensor_tool.py`의 `read_raw_records()`를 사용해 record별로 순회할 수 있다.

### 6.6 실제 성공 세션의 기준치

검증 세션 `20260902_150849`을 15초가량 수집했을 때의 결과다. PC 부하와 장면에 따라 정확한 수치는 달라지므로, 0 packet인지 또는 대략 같은 수준인지 판단하는 기준으로만 사용한다.

| 센서 | 실제 관찰 |
| --- | --- |
| Camera | 180 UDP packet, 복원 가능한 frame 151개, 약 10 fps |
| GPS | 301 packet, GPRMC 151 + GPGGA 150, 약 20 packet/s |
| 2D LiDAR | 73 packet, packet당 1107 byte, 약 4.8 Hz |
| 3D LiDAR | 10,951 packet, packet당 1206 byte, 약 722 packet/s |
| IMU | 301 packet, packet당 115 byte, 약 20 Hz |

3D LiDAR는 한 회전이 많은 UDP packet으로 나뉘므로 `packet/s`를 회전 Hz로 해석하면 안 된다. Camera도 큰 JPEG frame 하나가 여러 UDP chunk로 나뉠 수 있으므로 UDP packet 수와 이미지 frame 수가 같지 않을 수 있다.

### 6.7 센서별 raw payload 의미

| 센서 | 확인된 형태 | 주요 내용 |
| --- | --- | --- |
| Camera | `MOR` header의 JPEG chunk | 시뮬레이션 timestamp, chunk index, JPEG 부분 데이터, 마지막 chunk 표시 |
| GPS | NMEA0183 문자열 | `$GPRMC`, `$GPGGA`, 위도·경도·고도·시간 등 |
| 2D LiDAR | `#2DLidar$`, 총 1107 byte | 센서 위치/heading 보조값과 360방향 거리 payload |
| 3D LiDAR | 선택 모델별 Velodyne UDP | 거리·반사강도 등의 point packet, 모델별 decoder 필요 |
| IMU | `#IMUData$`, 총 115 byte | timestamp, quaternion, 각속도, 선가속도 |
| Radar | ROS2 `/radar/scan` | detection ID, x/y/z, azimuth, range rate, RCS |

IMU 공식 문서 표에는 size 값이 80으로 기재돼 있지만, 26.R1.H3 실제 packet은 총 115 byte이고 수신 packet의 size field가 88로 관찰됐다. 현재 프로그램은 raw payload를 변경하지 않으므로 이후 decoder를 만들 때 실제 수집본과 공식 필드 offset을 함께 검증한다.

### 6.8 나중에 Radar까지 저장하는 방법

아래 작업은 ROS2와 MORAI ROS2 메시지 패키지가 준비됐을 때만 한다.

```powershell
ros2 topic list
ros2 topic echo /radar/scan --once
```

토픽이 확인되면 다음 명령이 UDP 센서들과 Radar rosbag을 함께 시작한다.

```powershell
.\.venv\Scripts\python.exe .\tools\morai-sensor-tester\morai_sensor_tool.py record --enable-imu --imu-port 9195 --enable-radar --radar-topic /radar/scan --duration 15
```

Radar 결과는 해당 세션의 `radar_rosbag` 폴더에 저장된다. `ros2` 실행 파일을 찾을 수 없거나 topic이 없으면 Radar 부분은 시작되지 않으므로 먼저 ROS2 환경을 해결한다.

---

## 7. 주간 10장 + 야간 10장 촬영

### 7.1 촬영 전 성능 설정

RTX 4050 노트북에서 MORAI, 센서, CUDA YOLO를 한 GPU로 동시에 돌리면 부하가 크다. 이미지 수집 때는 다음처럼 한다.

1. Camera만 Connect한다.
2. GPS, 2D/3D LiDAR, IMU, Radar는 Disconnect한다.
3. Camera는 640×480, 10 Hz를 유지한다.
4. Camera의 Viz Bounding Box 2D/3D는 끈다.
5. MORAI 그래픽 옵션은 Low 또는 Medium으로 둔다.
6. Windows 최고 성능 모드에서 발열과 끊김이 심하면 균형 조정 모드를 사용한다.
7. 촬영 프로그램 외에 YOLO 실시간 프로그램이나 raw recorder를 동시에 실행하지 않는다.

센서를 Disconnect해도 센서 설정값이나 NPC가 삭제되는 것은 아니다. 나중에 raw 수집할 때 다시 Connect하면 된다.

### 7.2 NPC 배치 권장 구성

이 PC에서 Camera + YOLO만 사용할 때는 NPC 4~6대로 시작하는 것이 안정적이다.

| 실행 구성 | 권장 NPC 수 | 시험 가능한 상한 |
| --- | ---: | ---: |
| Camera + YOLO | 4~6대 | 7~8대 |
| 모든 센서 + YOLO | 3~5대 | PC 상태에 따라 다름 |

10대 이상을 한 장면에 강제로 넣기보다, 여러 장면에서 보이는 차량 수를 바꾸는 편이 데이터 다양성과 성능 측면에서 낫다.

이미지 10장 안에서는 다음 조건을 골고루 바꾼다.

- 화면에 보이는 차량 수 1~6대
- 가까운 차량, 중간 거리 차량, 먼 차량
- 좌·중앙·우측 차로 위치
- 차량 일부가 가려진 장면
- 직선, 곡선, 교차로 등 도로 형태
- Ego와 같은 방향 및 다른 방향 차량
- 세단/SUV/MPV 등 다양한 `car` 외형

현재 YOLO 코드는 `car`만 탐지하므로 이미지 수집 검증용 NPC도 가능하면 Bus와 Truck을 피한다.

### 7.3 NPC 차량 3대 직접 배치

1. `Edit > Scenario > Scenario Edit mode`로 들어간다.
2. `Spawn Object List`에서 Sur-Vehicle/NPC 차량 아이콘을 누른다.
3. 원하는 Sedan, SUV, Wagon, MPV 계열을 고른다.
4. `Snap to MGeo`를 On으로 둔다.
5. `Shift + 마우스 왼쪽 클릭`으로 도로 위에 차량을 생성한다.
6. 차량을 드래그해 위치와 방향을 바꾼다.
7. 잘못 만든 차량은 `Alt + 마우스 왼쪽 클릭`으로 삭제한다.
8. 이를 반복해 우선 3대를 배치한다.

정지 장면이면 Desired Speed를 `Custom 0 km/h`로 두고, 움직이는 장면이면 `20~30 km/h`로 시작한다. 단순 이미지 촬영 시 계산량을 줄이기 위해 `Kinematics for NPC`를 사용한다. 안정적인 구도를 원하면 `Discretionary Lane Change`는 끄고 `Path Offset`은 0으로 둔다.

### 7.4 NPC 없이 촬영 프로그램 자체 테스트

차량 탐지 여부와 관계없이 한 장을 자동 저장하여 Camera UDP와 파일 저장만 먼저 확인할 수 있다.

```powershell
.\.venv\Scripts\python.exe .\tools\morai-camera-tester\morai_camera_tool.py capture --condition day --count 1 --port 9092 --device 0 --min-cars 0 --auto --no-display --min-interval 0 --min-scene-change 0 --output-root ai\datasets\camera_capture_test_no_npc
```

이 테스트에서는 640×480 이미지 저장을 실제 확인했다.

### 7.5 주간 10장 수동 촬영

MORAI의 시간과 날씨를 주간으로 맞추고 다음을 실행한다.

```powershell
.\.venv\Scripts\python.exe .\tools\morai-camera-tester\morai_camera_tool.py capture --condition day --count 10 --port 9092 --device 0 --min-cars 1
```

프로그램 실행 후 미리보기 창을 옆에 두고 **MORAI 창을 다시 클릭**한다. MORAI에 키보드 포커스를 둔 채 Ego 차량을 운전하다가 원하는 장면에서 다음 전역 단축키를 누른다.

- `K`: 현재 frame 저장
- `L`: 저장을 중단하고 정상 종료

`K`와 `L`은 사진 창이 아니라 MORAI 창을 선택한 상태에서도 동작한다. 따라서 MORAI의 `S` Brake 및 `P` Parking 키와 충돌하지 않으며, 사진을 찍기 위해 매번 OpenCV 창을 클릭할 필요가 없다. 화면에 `cars=N`이 표시되고, YOLO가 감지한 car가 `--min-cars`보다 적으면 `K`를 눌러도 해당 frame을 저장하지 않는다. 박스 위치와 구도가 괜찮은 frame만 직접 골라 10장을 채운다.

미리보기 창에 포커스가 있을 때는 `Q`/`Esc`로도 종료할 수 있다. 촬영은 전역 `K`, 종료는 전역 `L`을 사용한다.

### 7.6 야간 10장 수동 촬영

주간 작업을 완전히 종료한 다음 MORAI의 시간/환경을 야간으로 바꾸고 실행한다.

```powershell
.\.venv\Scripts\python.exe .\tools\morai-camera-tester\morai_camera_tool.py capture --condition night --count 10 --port 9092 --device 0 --min-cars 1
```

주간과 같은 방식으로 MORAI를 운전하면서 `K`를 눌러 10장을 채운다. 최종 목표는 주간 10장 + 야간 10장, 총 20장이다.

### 7.7 중간에 종료한 데이터 이어 찍기

기존 이미지가 있는데 `--resume` 없이 다시 실행하면 실수로 덮어쓰지 않도록 프로그램이 종료된다. 이어서 촬영할 때만 `--resume`을 붙인다.

```powershell
.\.venv\Scripts\python.exe .\tools\morai-camera-tester\morai_camera_tool.py capture --condition day --count 10 --port 9092 --device 0 --min-cars 1 --resume
```

`--count 10`은 새로 10장을 더 찍는다는 의미가 아니라 해당 조건 폴더의 **최종 총 이미지 수를 10장으로 맞춘다**는 의미다.

이어 찍을 때 파일 번호는 현재 남아 있는 사진 개수로 계산하지 않는다. `originals`, `previews`, `metadata.csv`에 이미 사용된 번호 중 가장 큰 값을 찾아 `+1`로 저장한다. 예를 들어 잘못된 초기 사진을 삭제하여 파일이 11개만 남았더라도 마지막 번호가 `day_021`이면 다음 사진은 `day_022`로 저장된다. 삭제로 생긴 번호 공백은 다시 사용하지 않는다.

### 7.8 촬영 수 제한 없이 계속 저장

`--count 0`은 무제한 촬영을 뜻한다. 기존 주간 사진에 이어 수동으로 계속 저장하려면 다음처럼 실행한다.

```powershell
.\.venv\Scripts\python.exe .\tools\morai-camera-tester\morai_camera_tool.py capture --condition day --count 0 --port 9092 --device 0 --min-cars 1 --resume
```

야간 사진에 이어 저장:

```powershell
.\.venv\Scripts\python.exe .\tools\morai-camera-tester\morai_camera_tool.py capture --condition night --count 0 --port 9092 --device 0 --min-cars 1 --resume
```

- `K`: MORAI를 선택한 상태에서 사진 한 장 저장
- `L`: MORAI를 선택한 상태에서 정상 종료
- `Q` 또는 `Esc`: 미리보기 창을 선택한 경우 정상 종료
- 터미널의 `Ctrl+C`: 정상 종료
- 기존 사진이 있으면 반드시 `--resume` 사용
- 저장 번호는 원본·검수본·메타데이터에서 확인한 기존 마지막 번호 다음부터 계속 증가

처음 만드는 별도 폴더라면 `--resume` 없이 `--output-root`를 지정할 수 있다.

```powershell
.\.venv\Scripts\python.exe .\tools\morai-camera-tester\morai_camera_tool.py capture --condition day --count 0 --port 9092 --device 0 --min-cars 1 --output-root ai\datasets\camera_extra
```

무제한 자동 촬영도 가능하지만 종료할 때까지 파일이 계속 늘어날 수 있다. 디스크 용량을 확인하고 사용하며, 사람이 좋은 장면을 고르는 현재 작업에는 수동 무제한 촬영을 권장한다. 자동 모드도 MORAI 창에서 `L`을 누르면 종료된다.

```powershell
.\.venv\Scripts\python.exe .\tools\morai-camera-tester\morai_camera_tool.py capture --condition day --count 0 --port 9092 --device 0 --min-cars 1 --resume --auto --min-interval 3 --min-scene-change 8
```

### 7.9 자동 촬영

3초 이상 간격을 두고, 직전 저장 frame과 평균 픽셀 차이가 8 이상인 장면을 자동 수집한다.

```powershell
.\.venv\Scripts\python.exe .\tools\morai-camera-tester\morai_camera_tool.py capture --condition day --count 10 --port 9092 --device 0 --min-cars 1 --auto --min-interval 3 --min-scene-change 8
```

저장될 때마다 감지 차량 수도 달라야 한다면 `--require-count-change`를 추가한다. 화면 없는 자동 실행은 `--auto --no-display`를 함께 사용한다.

### 7.10 촬영 결과 폴더

```text
ai/datasets/
└─ camera/
   ├─ day/
   │  ├─ originals/
   │  │  ├─ day_001.jpg
   │  │  └─ ... day_010.jpg
   │  ├─ previews/
   │  │  ├─ day_001_boxed.jpg
   │  │  └─ ... day_010_boxed.jpg
   │  └─ metadata.csv
   └─ night/
      ├─ originals/
      │  ├─ night_001.jpg
      │  └─ ... night_010.jpg
      ├─ previews/
      │  ├─ night_001_boxed.jpg
      │  └─ ... night_010_boxed.jpg
      └─ metadata.csv
```

- `originals`: MORAI가 전송한 JPEG 원본을 그대로 저장한 학습/제출 후보
- `previews`: YOLO box와 감지 수가 표시된 검수용 이미지
- `metadata.csv`: 조건, 시뮬레이션 시간, 감지 차량 수, confidence, bbox 좌표, 해상도, 촬영 모드

YOLO 학습 데이터에 사용할 때는 box가 그려진 `previews`가 아니라 `originals`를 사용한다.

### 7.11 촬영 완료 확인

```powershell
(Get-ChildItem .\ai\datasets\camera\day\originals\*.jpg).Count
(Get-ChildItem .\ai\datasets\camera\night\originals\*.jpg).Count
```

각각 `10`이 출력돼야 한다.

---

## 8. 벽에 걸린 Ego 차량 초기화

### 8.1 저장된 초기 위치로 즉시 복귀

1. 시나리오 편집 중이면 `Esc`로 편집 상태에서 나온다.
2. MORAI 시뮬레이터 창 내부를 한 번 클릭해 키보드 포커스를 준다.
3. 키보드를 영문 입력으로 바꾼다.
4. `I` 키를 누른다.

Ego 차량은 현재 맵에 저장된 Init Ego State로 돌아간다.

### 8.2 원하는 위치를 새 초기 위치로 저장

1. `Edit > Map Init Settings > Edit Init Ego State`로 들어간다.
2. `Shift + 마우스 왼쪽 클릭`으로 Dummy Car를 생성한다.
3. Dummy Car를 드래그하여 원하는 도로 위치와 진행 방향으로 맞춘다.
4. 파일 이름을 입력한다.
5. `Apply to the Current Simulation`을 On으로 한다.
6. `Save`를 누른다.
7. 편집 화면에서 나온 뒤 `I` 키를 누른다.

기존에 저장한 초기 위치를 불러올 때는 `Edit > Map Init Settings > Load Init Ego State`에서 JSON을 선택하고 Apply한다.

### 8.3 `Status Initialization`의 정확한 역할

`Status Initialization`은 Ego 차량을 선택한 뒤 `Vehicle Info > Driving Info`에 있다.

- On: 차량 제어 모드를 변경할 때 Ego 상태를 초기화
- Off: 차량 제어 모드를 변경해도 이전 상태 유지

벽에 걸린 차량을 평소 초기 위치로 돌리는 직접 동작은 `I` 키다. `Status Initialization`은 제어 모드 전환 시 상태를 초기화할지 정하는 별도 옵션이다.

---

## 9. 프로젝트 관점에서 센서 데이터를 해석할 때의 주의점

본 프로젝트는 순찰차가 외부에서 주변 차량의 이상주행을 관찰하는 구조다. 따라서 센서 출처를 혼동하면 안 된다.

| 데이터 | 직접 측정하는 대상 | 표적 NPC 분석에 쓰는 방식 |
| --- | --- | --- |
| Ego IMU | 순찰차 자신의 자세·각속도·가속도 | 카메라 흔들림과 Ego 운동 보정 |
| Ego GPS | 순찰차 자신의 위치 | 전역 위치 및 HD Map 정합 |
| Camera | 화면에 보이는 주변 차량 | YOLO 탐지, ID 추적, 영상상 궤적 |
| 2D/3D LiDAR | 주변 물체까지의 거리/point | 표적 위치, 상대 거리와 속도 추정 |
| Radar | 주변 표적의 거리·상대속도 | 종방향 속도 변화와 추적 보강 |

즉, Ego IMU 값을 NPC 운전자의 가속·조향값으로 사용하면 안 된다. 현재 TCN의 7개 입력 피처는 Camera·3D LiDAR 기반 표적 추적 결과를 MGeo 차선에 정합하고 Ego 움직임을 보정해 계산한다. 피처 순서는 [`active_model.yaml`](../configs/pipelines/active_model.yaml)을 따른다.

YOLO는 현재 차량을 찾고 ID를 유지하는 전처리 단계다. YOLO 박스 하나만으로 지그재그, 급차로변경, 반복적 급가감속, 차선침범을 최종 판정하지 않는다. 이후 차선·HD Map 정합, 3차원 거리 추정, 시계열 특징 생성 및 TCN/GRU/XGBoost 등의 이상주행 분류 단계가 별도로 필요하다.

---

## 10. 성능 운영 기준

RTX 4050 Laptop GPU에서 안정성을 우선할 때 다음 설정으로 시작한다.

| 항목 | 시작값 |
| --- | --- |
| MORAI 그래픽 | Low 또는 Medium |
| Target FPS | 필요한 수준으로 제한 |
| Camera | 640×480, 10 Hz, 압축 90 |
| YOLO | `yolo11n.pt`, `imgsz 640`, CUDA device 0 |
| 촬영 중 센서 | Camera만 Connect |
| 모든 센서 저장 중 | YOLO/촬영 프로그램 종료 |
| NPC | Camera+YOLO 4~6대부터 시작 |

MORAI와 YOLO가 같은 NVIDIA GPU를 사용하므로 무조건 Windows 고성능 모드로 올리는 것이 항상 더 안정적인 것은 아니다. 발열, fan 소음, 시뮬레이터 끊김이 커지면 균형 조정 전원 모드에서 Camera rate와 NPC 수를 낮추는 편이 낫다.

---

## 11. 문제 해결

### 11.1 `Waiting for camera packets...`가 반복될 때

다음 순서로 확인한다.

1. MORAI 시뮬레이션이 Play/Run 상태인지 확인한다.
2. Camera의 `Sensor Network`가 UDP인지 확인한다.
3. Camera의 `Connect`가 활성화됐는지 확인한다.
4. Destination IP가 `127.0.0.1`인지 확인한다.
5. Destination Port가 `9092`인지 확인한다.
6. 실행 명령도 `--port 9092`인지 확인한다.
7. Host Sensor Port가 `10092`이고 Destination Port와 다르게 설정됐는지 확인한다.
8. `9092`를 쓰는 다른 probe, YOLO, 촬영, raw recorder 프로그램이 없는지 확인한다.
9. 먼저 `morai_sensor_tool.py probe`로 UDP 도달 여부만 검사한다.

포트 상태 확인:

```powershell
Get-NetUDPEndpoint -LocalPort 9092 -ErrorAction SilentlyContinue
```

전체 프로젝트 포트 확인:

```powershell
netstat -ano -p udp | Select-String ':9092|:9093|:9094|:2368|:9195|:10092|:10093|:10094|:10195|:12368'
```

방화벽 문제를 의심하기 전에 같은 PC에서 IP와 포트 불일치, Connect 누락, 중복 프로그램부터 확인한다.

### 11.2 `WinError 10048` 또는 Address already in use

해당 Destination Port를 이미 다른 프로그램이 열고 있다는 뜻이다. 위 명령으로 PID를 확인한 뒤, 어떤 프로그램인지 확인한다.

```powershell
Get-Process -Id 확인한PID
```

VS Code의 이전 Python 프로그램을 `Ctrl+C`로 종료하는 것이 우선이다. PID가 정말 종료해도 되는 프로젝트 Python 프로세스인지 확인한 경우에만 다음을 사용한다.

```powershell
Stop-Process -Id 확인한PID
```

### 11.3 IMU만 0 packet일 때

가장 먼저 다음 세 값을 확인한다.

```text
MORAI Host Sensor Port = 10195
MORAI Destination Port = 9195
프로그램 옵션           = --imu-port 9195
```

그리고 `--enable-imu`가 빠지지 않았는지 확인한다.

```powershell
.\.venv\Scripts\python.exe .\tools\morai-sensor-tester\morai_sensor_tool.py record --enable-imu --imu-port 9195 --duration 15
```

### 11.4 CUDA가 False일 때

GPU와 드라이버 확인:

```powershell
nvidia-smi
```

설치된 PyTorch 확인:

```powershell
.\.venv\Scripts\python.exe -c "import torch; print(torch.__version__, torch.version.cuda, torch.cuda.is_available())"
```

버전에 `+cpu`가 붙거나 `torch.version.cuda`가 `None`이면 CPU 빌드다. 현재 가상환경 안에서 `torch`와 `torchvision`을 동일 CUDA 계열로 다시 설치한다. 서로 다른 CUDA 계열이나 임의 버전을 섞지 않는다.

### 11.5 `.venv\Scripts\python.exe` Permission denied

가상환경 Python이 실행 중이거나, 잘못 붙여넣은 명령으로 가상환경 생성과 활성화가 한 줄에 섞였을 때 발생할 수 있다.

1. 실행 중인 YOLO/Python을 `Ctrl+C`로 종료한다.
2. VS Code의 남은 터미널을 닫는다.
3. 실행 중인 Python을 확인한다.

```powershell
Get-Process python -ErrorAction SilentlyContinue
```

4. 먼저 기존 환경에서 다음 명령이 되는지 확인한다.

```powershell
.\.venv\Scripts\python.exe --version
```

5. 정말 가상환경만 손상됐고 다시 설치할 패키지 목록을 확보한 경우에만 `.venv`의 절대 경로가 현재 프로젝트 내부인지 확인한 후 재생성한다.

```powershell
Resolve-Path .\.venv
```

경로가 `S15P21A205\.venv`임을 직접 확인한 뒤에만 다음을 실행한다. 이 명령은 기존 가상환경을 삭제하므로 프로젝트 소스 폴더에는 사용하지 않는다.

```powershell
Remove-Item -LiteralPath .\.venv -Recurse
py -3.12 -m venv .venv
```

그 후 [2.4 패키지 설치](#24-패키지-설치)를 다시 수행한다.

### 11.6 MORAI가 너무 느릴 때

- 이미지 촬영 중에는 Camera 외 센서를 Disconnect한다.
- Camera를 640×480, 10 Hz로 둔다.
- 3D LiDAR는 raw 수집할 때만 Connect한다.
- Viz Bounding Box와 불필요한 시각화를 끈다.
- NPC를 3대로 시작해 1대씩 늘린다.
- NPC 물리 모델은 단순 촬영 시 `Kinematics for NPC`를 사용한다.
- `yolo11n.pt`를 유지하고 더 큰 모델로 바꾸지 않는다.
- MORAI 그래픽을 Low/Medium으로 내린다.
- 발열이 심한 Windows 최고 성능 모드는 강제하지 않는다.

### 11.7 촬영 폴더가 이미 존재한다는 오류

기존 데이터 보호 기능이다.

- 이어 찍기: `--resume`
- 별도 실험: `--output-root ai\datasets\새폴더명`
- 기존 파일을 삭제하기 전에는 팀 데이터인지 반드시 확인한다.

### 11.8 YOLO가 차량을 못 잡아 저장이 안 될 때

- NPC가 실제 Camera 시야 안에 있는지 확인한다.
- 야간이면 차량이 너무 어둡거나 너무 멀지 않은지 확인한다.
- 테스트만 할 때는 `--min-cars 0`을 쓴다.
- 실제 차량 포함 데이터는 `--min-cars 1`을 유지한다.
- confidence를 임시로 낮춰 원인을 볼 수 있다.

```powershell
.\.venv\Scripts\python.exe .\tools\morai-camera-tester\morai_camera_tool.py capture --condition night --count 10 --port 9092 --device 0 --min-cars 1 --conf 0.25
```

confidence를 낮춘 데이터는 오탐이 늘 수 있으므로 `previews`를 직접 검수한다.

### 11.9 `K` 또는 `L`을 다른 키로 바꾸고 싶을 때

기본 전역 단축키는 촬영 `K`, 종료 `L`이다. MORAI 또는 다른 프로그램과 충돌한다면 영문자 `A`~`Z` 또는 `F1`~`F12` 범위에서 바꿀 수 있다.

```powershell
.\.venv\Scripts\python.exe .\tools\morai-camera-tester\morai_camera_tool.py capture --condition day --count 0 --port 9092 --device 0 --min-cars 1 --resume --capture-key f10 --quit-key f11
```

촬영 키와 종료 키는 서로 다르게 지정해야 한다. 단축키는 Windows 전역 입력을 확인하므로 OpenCV 미리보기 창에 포커스가 없어도 동작한다.

---

## 12. 코드 검증 명령

### 12.1 문법 검사

```powershell
.\.venv\Scripts\python.exe -m py_compile .\tools\morai-sensor-tester\morai_sensor_tool.py .\tools\morai-camera-tester\morai_camera_tool.py .\tools\morai-fusion-tester\morai_fusion_tool.py
```

아무 메시지 없이 종료되면 문법 검사를 통과한 것이다.

### 12.2 전체 단위 테스트

```powershell
.\.venv\Scripts\python.exe -m unittest discover -s ai\tests -v
```

현재 기준 테스트 파일은 다음 네 개이며 총 32개 테스트가 통과한다.

```text
ai/tests/test_morai_udp_yolo.py
ai/tests/test_morai_multi_sensor_recorder.py
ai/tests/test_morai_camera_capture.py
ai/tests/test_morai_camera_lidar_fusion.py
```

단위 테스트 통과는 packet parser와 파일 보호 로직 등이 예상대로 동작한다는 의미다. 실제 MORAI UDP 연결과 GPU 동작까지 보장하는 것은 아니므로, 새 PC에서는 probe와 15초 raw 수집도 별도로 실행한다.

---

## 13. 새 팀원용 최소 실행 순서

처음 맡은 팀원이 빠르게 동일 결과를 확인할 때의 순서다.

### 단계 1: 환경 설치

```powershell
Set-Location "자신의\S15P21A205\경로"
Set-ExecutionPolicy -Scope Process -ExecutionPolicy RemoteSigned
py -3.12 -m venv .venv
.\.venv\Scripts\Activate.ps1
$env:PYTHONUTF8 = "1"
.\.venv\Scripts\python.exe -m pip install --upgrade pip
.\.venv\Scripts\python.exe -m pip install torch==2.13.0+cu130 torchvision==0.28.0+cu130 --index-url https://download.pytorch.org/whl/cu130
.\.venv\Scripts\python.exe -m pip install ultralytics==8.4.137 opencv-python==5.0.0.93 numpy==2.5.2 lap==0.5.13
```

### 단계 2: MORAI Camera 입력

```text
Camera Host       127.0.0.1:10092
Camera Destination 127.0.0.1:9092
640×480, 10 Hz, compression 90, FOV 90
```

### 단계 3: UDP 검사

```powershell
.\.venv\Scripts\python.exe .\tools\morai-sensor-tester\morai_sensor_tool.py probe --port 9092 --timeout 10
```

### 단계 4: CUDA YOLO 확인

```powershell
.\.venv\Scripts\python.exe .\tools\morai-camera-tester\morai_camera_tool.py yolo --port 9092 --device 0
```

### 단계 5: 사용 UDP 센서 저장

포트 표대로 각 센서를 Connect하고, YOLO를 종료한 뒤 실행한다.

```powershell
.\.venv\Scripts\python.exe .\tools\morai-sensor-tester\morai_sensor_tool.py record --enable-imu --imu-port 9195 --duration 15
```

### 단계 6: 주·야간 이미지 수집

다른 센서는 Disconnect하고 Camera만 Connect한다.

```powershell
.\.venv\Scripts\python.exe .\tools\morai-camera-tester\morai_camera_tool.py capture --condition day --count 10 --port 9092 --device 0 --min-cars 1
.\.venv\Scripts\python.exe .\tools\morai-camera-tester\morai_camera_tool.py capture --condition night --count 10 --port 9092 --device 0 --min-cars 1
```

두 명령 사이에서 첫 프로그램이 완전히 종료됐는지 확인하고 MORAI를 야간으로 변경한다.

---

## 14. 최종 체크리스트

### 환경

- [ ] PowerShell에서 저장소 최상위 폴더를 열었다.
- [ ] `.venv` Python이 3.12.x로 실행된다.
- [ ] `torch.cuda.is_available()`이 `True`다.
- [ ] GPU 이름이 RTX 4050으로 나온다.
- [ ] `yolo11n.pt`를 읽거나 첫 실행 다운로드가 완료됐다.

### MORAI 네트워크

- [ ] Camera `10092 -> 9092`
- [ ] GPS `10094 -> 9094`
- [ ] 3D LiDAR `12368 -> 2368`
- [ ] IMU `10195 -> 9195`
- [ ] 같은 PC이므로 양쪽 IP가 `127.0.0.1`
- [ ] 각 센서에서 UDP와 Connect를 설정했다.
- [ ] Host와 Destination 포트가 서로 다르다.

### 기능 확인

- [ ] probe에서 Camera `MOR` packet이 확인된다.
- [ ] YOLO 화면에는 `car`만 표시된다.
- [ ] 파란 선은 추적 궤적이며 이상주행 판정이 아님을 알고 있다.
- [ ] raw recorder의 Camera, GPS, 3D LiDAR, IMU가 모두 0보다 큰 packet 수를 보인다.
- [ ] `summary.json`이 생성됐다.
- [ ] 주간 originals 10장이다.
- [ ] 야간 originals 10장이다.
- [ ] preview box를 검수했고 학습에는 원본을 사용한다.

---

## 15. 공식 참고 문서

- [MORAI 26.R1 센서 설정 파라미터](https://help-morai-sim.scrollhelp.site/ko/morai-sim-drive/26.R1/-34)
- [MORAI 26.R1 센서 통신 프로토콜](https://help-morai-sim.scrollhelp.site/ko/morai-sim-drive/26.R1/-35)
- [MORAI 26.R1 UDP 통신 환경 구성 및 테스트](https://help-morai-sim.scrollhelp.site/ko/morai-sim-drive/26.R1/udp)
- [MORAI 26.R1 개별 NPC 차량 생성](https://help-morai-sim.scrollhelp.site/ko/morai-sim-drive/26.R1/-3)
- [MORAI 26.R1 Spawn Point로 다수 차량 생성](https://help-morai-sim.scrollhelp.site/ko/morai-sim-drive/26.R1/spawn-point)
- [MORAI 26.R1 Ego Vehicle 초기 위치 설정](https://help-morai-sim.scrollhelp.site/ko/morai-sim-drive/26.R1/ego-vehicle)
- [MORAI 26.R1 센서 검출 데이터](https://help-morai-sim.scrollhelp.site/ko/morai-sim-drive/26.R1/-33)

---

## 16. 현재 범위 밖이지만 다음에 이어질 작업

이 문서까지 완료하면 센서 입출력과 기초 데이터 수집 기반이 갖춰진다. 다음 개발은 다음 순서로 이어간다.

1. 모든 센서 timestamp 정렬
2. Camera-LiDAR/Radar 표적 ID 연계
3. 차선 또는 HD Map 기준 Frenet 좌표 계산
4. 표적 차량별 `d`, `v_long`, `v_lat`, `a_long`, `a_lat`, `heading_error`, `lane_curvature` 생성
5. 지그재그, 급차로변경, 반복적 급가감속, 차선침범 구간 라벨링
6. 정상 주행 복원형 TCN 학습용 25×7 시계열 window 생성
7. 시나리오 단위 train/validation/test 분리
8. 실시간 이상주행 탐지 파이프라인과 평가 지표 구현

센서 수신과 YOLO 탐지가 성공했다는 사실만으로 이상주행 AI 학습이 끝난 것은 아니다. 현재 단계의 산출물은 이후 표적 시계열 특징과 라벨을 만들기 위한 데이터 수집 기반이다.

# 환경 세팅 — Windows 11 · WSL2 · ROS 2 Humble

AI 팀이 **관리 페이지로 학습 데이터를 수집할 수 있는 상태**까지 만드는 절차다.
시나리오 노드(`eagleeye_scenario`)를 돌리는 데 필요한 것만 담았다.

- 전제: **Windows 11**, **MORAI SIM 26.R1.H3 설치 완료**, 관리자 권한, 인터넷
- 걸리는 시간: 다운로드 포함 약 1시간 (ROS 2 설치가 대부분)
- 값의 출처: `(실측 2026-09-17)` 은 이 문서를 쓰며 작성자 PC 에서 명령으로 읽은 값이다
- 다 끝나면 [관리페이지-사용법.md](관리페이지-사용법.md) 로 넘어간다

## 0. 무엇을 만드는가

| 층 | 만들 것 | 이 PC 의 값 (실측 2026-09-17) |
|---|---|---|
| Windows | MORAI SIM · 캡처용 Python | SIM 26.R1.H3 · Python 3.12 |
| WSL2 | Ubuntu 22.04 배포판 하나 | `Ubuntu-22.04` · Ubuntu 22.04.5 LTS |
| WSL 네트워크 | **NAT 모드** 고정 | `networkingMode=NAT` |
| ROS 2 | Humble + CycloneDDS | `ros-humble-desktop` 0.10.0 · `rmw_cyclonedds_cpp` 1.3.4 |
| 메시지 | MORAI 메시지 워크스페이스 | `~/ros2_ws` · `morai_ros2_msgs` 0.0.1 (tag `26.R1`) |
| 리포 | **Windows 디스크의 ASCII 경로** | `C:\Users\SSAFY\workspace\S15P21A205` |

**두 가지는 반드시 지킨다.** 나머지는 취향대로 바꿔도 된다.

| 지킬 것 | 안 지키면 |
|---|---|
| WSL 네트워크는 **NAT** | mirrored 는 MORAI 의 DDS 참여자를 발견만 하고 엔드포인트 교환(SEDP)이 끝나지 않는다 — WSL 이 Windows 와 같은 IP 라, SIM 이 알린 주소로 보낸 패킷을 WSL 자기 스택이 흡수한다 |
| 리포 경로에 **한글·공백 없음** | `eagleeye_msgs` 가 `rosidl` 단계에서 빌드 실패하고, CycloneDDS 는 설정 파일을 조용히 무시한다 |

---

## 1. WSL2 설치

PowerShell 을 **관리자로** 열고,

```powershell
wsl --install -d Ubuntu-22.04
```

재부팅한 뒤 Ubuntu 창이 뜨면 UNIX 사용자 이름과 비밀번호를 정한다. 그 다음

```powershell
wsl --update
wsl --version          # WSL 2.7.12.0 · 커널 6.18.33.2-microsoft-standard-WSL2 (실측)
wsl -l -v              # NAME 이 Ubuntu-22.04, VERSION 이 2 인지 확인
```

> **배포판 이름을 확인해 둘 것.** 스토어에서 받은 `Ubuntu` 와 `Ubuntu-22.04` 는
> 다른 배포판이다. 둘 다 있으면 아래 명령에 `-d Ubuntu-22.04` 를 붙여야 한다.

## 2. WSL 네트워크를 NAT 로 고정

`%USERPROFILE%\.wslconfig` 를 만든다. **NAT 가 WSL 기본값이지만, mirrored 로
바꿔 둔 PC 가 있으므로 명시해 박아 둔다.**

```powershell
@"
[wsl2]
networkingMode=NAT
"@ | Out-File -Encoding utf8 "$env:USERPROFILE\.wslconfig"

wsl --shutdown
```

바뀐 것은 WSL 을 다시 켤 때 적용된다.

| NAT 에서 이렇게 된다 | 그래서 |
|---|---|
| WSL 이 자기 IP 를 갖는다 (`172.20.x.x`) | Windows ↔ WSL 이 서로 진짜 외부가 되어 라우팅된다 |
| **Windows 의 `127.0.0.1` 은 WSL 에 닿지 않는다** | MORAI 센서 UDP 를 WSL 에서 못 받는다 → 캡처만 Windows 프로세스로 돈다 (§8-2) |
| Windows 브라우저 → WSL 의 `127.0.0.1:8820` 은 닿는다 | 관리 페이지를 Windows 브라우저로 그냥 연다 (실측 2026-09-17, HTTP 200) |
| WSL 주소는 **재시작마다 바뀐다** | DDS 피어에 주소를 적었다면 다시 맞춰야 한다 (§7-1) |

## 3. Ubuntu 기본 설정

WSL 터미널(Ubuntu-22.04)에서,

```bash
sudo tee /etc/wsl.conf > /dev/null <<'CONF'
[boot]
systemd=true

[user]
default=여기에_자기_사용자명
CONF

sudo apt update && sudo apt upgrade -y
sudo apt install -y locales curl gnupg git software-properties-common
sudo locale-gen en_US.UTF-8 ko_KR.UTF-8
```

`/etc/wsl.conf` 를 고쳤으면 PowerShell 에서 `wsl --shutdown` 후 다시 연다.

## 4. ROS 2 Humble 설치

```bash
sudo add-apt-repository universe -y
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
     -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

sudo apt update
sudo apt install -y \
  ros-humble-desktop \
  ros-humble-rmw-cyclonedds-cpp \
  python3-colcon-common-extensions \
  python3-rosdep
```

설치되는 것 (실측 2026-09-17):

| 패키지 | 버전 |
|---|---|
| `ros-humble-desktop` | 0.10.0-1jammy |
| `ros-humble-ros-base` | 0.10.0-1jammy |
| `ros-humble-rmw-cyclonedds-cpp` | 1.3.4-1jammy |
| `ros-humble-cyclonedds` | 0.10.5-2jammy |
| `python3-colcon-common-extensions` | 0.3.0-100 |
| Python | 3.10.12 · pip 22.0.2 |

> `rviz2` 는 띄우지 말 것. WSLg 에서 시스템이 멈춘다
> ([TROUBLESHOOTING §1-3-1](../ros2/TROUBLESHOOTING.md)).

## 5. Python 패키지

시나리오 노드가 쓰는 것뿐이다. **numpy · scipy · pyproj 는 apt 로 받는다** —
pip 로 최신판을 깔면 ROS 2 Humble 이 쓰는 numpy 1.21 과 어긋난다.

```bash
sudo apt install -y python3-numpy python3-scipy python3-pyproj python3-pip
pip3 install --user grpcio protobuf
```

| 패키지 | 이 PC (실측) | 쓰는 곳 |
|---|---|---|
| numpy · scipy · pyproj | 1.21.5 · 1.8.0 · 3.3.0 (apt) | 참값 AD · MGeo 좌표 변환 |
| grpcio · protobuf | 1.83.1 · 7.36.1 (pip --user) | MORAI gRPC — 스폰 · 제어 · 주입 · 환경 |

## 6. MORAI 메시지 빌드 (`~/ros2_ws`)

`suspect_driver` 가 `morai_ros2_msgs` 를 쓴다. **태그 `26.R1` 로 받는다** —
시뮬레이터 판본과 메시지 정의가 맞아야 한다.

```bash
mkdir -p ~/ros2_ws/src ~/ros2_ws/ref
cd ~/ros2_ws/ref
git clone -b 26.R1 https://github.com/MORAI-Autonomous/MORAI-ROS2_morai_msgs.git
touch ~/ros2_ws/ref/COLCON_IGNORE          # ref 는 빌드 대상이 아니다
cp -r MORAI-ROS2_morai_msgs ~/ros2_ws/src/morai_msgs

cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build
```

빌드되면 `~/ros2_ws/install/morai_ros2_msgs` 가 생긴다. 패키지 이름은 디렉터리
이름과 달리 **`morai_ros2_msgs`** 다.

## 7. DDS 설정과 `~/.ros_env`

### 7-1. CycloneDDS 설정 파일

NAT 에서 쓰는 판본이다. **자기 PC 의 주소 두 개를 넣어야 한다.**

```bash
mkdir -p ~/.config/eagleeye

WSL_IP=$(hostname -I | awk '{print $1}')     # WSL eth0
WIN_IP=70.12.246.20                          # Windows 의 Wi-Fi/이더넷 IPv4 로 바꿀 것

cat > ~/.config/eagleeye/cyclonedds.xml <<XML
<?xml version="1.0" encoding="UTF-8"?>
<CycloneDDS xmlns="https://cdds.io/config"><Domain id="any">
  <General>
    <Interfaces>
      <NetworkInterface name="eth0" presence_required="false" multicast="false"/>
    </Interfaces>
    <AllowMulticast>false</AllowMulticast>
    <FragmentSize>1344B</FragmentSize>
    <MaxMessageSize>1400B</MaxMessageSize>
  </General>
  <Discovery>
    <ParticipantIndex>5</ParticipantIndex>
    <MaxAutoParticipantIndex>30</MaxAutoParticipantIndex>
    <SPDPInterval>2s</SPDPInterval>
    <Peers>
      <Peer address="${WSL_IP}"/>
      <Peer address="${WIN_IP}:7410"/>
    </Peers>
  </Discovery>
</Domain></CycloneDDS>
XML
```

Windows IPv4 는 PowerShell 의 `ipconfig` 로 본다 (Wi-Fi 어댑터의 IPv4 주소).

| 줄 | 왜 그런가 |
|---|---|
| `eth0` **하나만** | `lo` 를 함께 켜면 `127.0.0.1` 도 로케이터로 알리는데, Windows 쪽에서 그 주소는 자기 자신이라 SIM 의 응답이 오지 않는다 |
| `AllowMulticast=false` | WSL 은 멀티캐스트가 안 통하고, MORAI 가 7400 을 먼저 잡는다 |
| Peer = WSL 자기 주소 | WSL 안의 노드끼리 서로 찾는 통로다 |
| Peer = Windows IP `:7410` | MORAI 의 ROS 2 채널. **gRPC 만 쓸 거면 없어도 된다** (데이터 수집 경로가 그렇다) |
| 게이트웨이(`172.20.x.1`)는 피어로 쓰지 않는다 | 그 주소로 보낸 UDP 는 응답 없이 버려진다 (실측) |

> **WSL 을 재시작하면 `WSL_IP` 가 바뀐다.** MORAI 와 ROS 2 토픽으로 붙을 때만
> 문제가 되므로, 안 붙으면 이 블록을 다시 실행해 파일을 새로 쓰면 된다.

### 7-2. `~/.ros_env`

```bash
cat > ~/.ros_env <<'ENV'
# ROS 2 Humble (MORAI 시뮬 연동용)
[ -f /opt/ros/humble/setup.bash ] && . /opt/ros/humble/setup.bash
[ -f "$HOME/ros2_ws/install/setup.bash" ] && . "$HOME/ros2_ws/install/setup.bash"

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=0
export CYCLONEDDS_URI=file://$HOME/.config/eagleeye/cyclonedds.xml
ENV

grep -q '.ros_env' ~/.bashrc || echo '[ -f "$HOME/.ros_env" ] && . "$HOME/.ros_env"' >> ~/.bashrc
```

| 변수 | 값 | 틀리면 |
|---|---|---|
| `ROS_DOMAIN_ID` | **0** | 명세의 205 로 두면 MORAI 토픽이 안 보인다 |
| `RMW_IMPLEMENTATION` | `rmw_cyclonedds_cpp` | fastrtps 로 떨어져 `CYCLONEDDS_URI` 가 통째로 무시된다 |
| `CYCLONEDDS_URI` | 위 파일 | 멀티캐스트 디스커버리로 돌아가 아무도 못 찾는다 |

새 터미널을 열고 `ros2 topic list` 가 에러 없이 돌면 된다.

## 8. 리포와 Windows 쪽 준비

### 8-1. 리포는 Windows 디스크의 ASCII 경로에 둔다

```powershell
mkdir C:\Users\<사용자>\workspace
cd C:\Users\<사용자>\workspace
git clone <이 저장소 URL> S15P21A205
```

WSL 에서는 `/mnt/c/Users/<사용자>/workspace/S15P21A205` 로 보인다.

**WSL 홈(`~`)에 두면 안 된다.** 센서 캡처는 Windows 프로세스로 도는데(§8-2),
두 쪽이 **같은 run 디렉터리**를 봐야 하기 때문이다. `/mnt/c` 는 9P 라 느리지만
그 대가로 이것이 성립한다.

### 8-2. Windows Python (센서 캡처용)

MORAI 센서의 `destinationIP` 가 `127.0.0.1` 이라 NAT WSL 에서는 UDP 를 한 발도
받지 못한다 (실측 — `127.0.0.1` 0/20, WSL IP 로는 20/20). 그래서 시나리오 노드가
**캡처만 Windows 의 python 으로 띄운다.** 자동이고, 표준 라이브러리만 쓰므로
패키지 설치는 필요 없다.

1. [python.org](https://www.python.org/downloads/) 에서 Python 3.12 설치 — 설치 중 **Add to PATH** 체크
2. **Microsoft Store 판은 안 된다.** 실행하면 스토어 창만 뜨는 스텁이라 노드가 걸러낸다
3. 확인: WSL 에서 `where.exe python.exe` 가 `...\Programs\Python\Python312\python.exe` 를 내놓으면 된다
4. 못 찾으면 `export EAGLEEYE_WIN_PYTHON=/mnt/c/.../python.exe` 로 지정한다

### 8-3. MORAI 센서 구성 넣기

**이걸 안 하면 run 에 GT 만 남고 센서 데이터가 없다.** 센서는 gRPC `AddSensor`
로는 만들어지지 않는다 — 목록에는 나타나지만 UDP 를 한 패킷도 보내지 않는다.
시뮬레이터가 Ego 를 만들 때 함께 만든 센서만 데이터를 보낸다.

리포의 구성 파일을 MORAI 런처의 저장 위치로 복사한다.

```
복사할 것 : tools\morai-grpc-tester\scenarios\sensors\sensor_revise.json
복사할 곳 : <런처>\MoraiLauncher_Win_Data\SaveFile\Sensor\26.R1.H3\
예        : C:\Users\SSAFY\Desktop\MoraiLauncher_Win\MoraiLauncher_Win_Data\SaveFile\Sensor\26.R1.H3\
```

그리고 **시뮬레이터의 센서 편집 화면에서 한 번 불러온다.** 그 뒤로는 시작할
때마다 센서가 함께 생긴다.

| 센서 | unique id | 파일명 | destinationPort | 주기 |
|---|---:|---|---:|---|
| Camera | 4 | `camera-4.bin` | 9092 | 0.1 s |
| 3D LiDAR | 1 | `lidar3d-1.bin` | 2368 | 0.2 s |
| GPS | 2 | `gps-2.bin` | 9094 | 0.1 s |
| IMU | 3 | `imu-3.bin` | 9195 | 0.05 s |

**unique id 를 바꾸지 말 것.** AI 어댑터가 파일명을 박아 두고 있어서 번호가
바뀌면 조용히 파일을 못 찾는다
([RUN_ARTIFACT.md](../ros2/eagleeye_scenario/docs/RUN_ARTIFACT.md)).

## 9. 확인과 문제 해결

여기까지 왔으면 바로 [관리페이지-사용법.md](관리페이지-사용법.md) 로 넘어가도
된다. **아래 확인 절차는 선택이다** — 뭔가 안 될 때 어디서 끊겼는지 가르는 데
쓴다.

### 9-1. 한 단계씩 가르기 (선택)

시뮬레이터 없이 되는 것부터 순서대로 본다. 통과한 단계까지는 정상이다.

```bash
# (1) ROS 2 환경
source ~/.ros_env && ros2 topic list            # 에러 없이 목록이 나온다

# (2) 시나리오 패키지 빌드 (실측 47초 — /mnt/c 라 느리다)
cd /mnt/c/Users/<사용자>/workspace/S15P21A205/ros2
colcon build --packages-select eagleeye_scenario --symlink-install

# (3) 시뮬레이터·ROS 없이 관리 페이지만 (지도가 그려지면 MGeo 도 정상이다)
cd eagleeye_scenario
python3 -m eagleeye_scenario.web.server --dry-run --no-browser
```

(3) 이 뜬 채로 **Windows 브라우저에서 `http://127.0.0.1:8820/`** 을 연다. 지도가
그려지고 두 번 눌러 경로가 나오면 WSL ↔ Windows 까지 성립한 것이다 (실측
2026-09-17 — WSL·Windows 양쪽에서 HTTP 200). Ctrl+C 로 끈다.

```bash
# (4) 테스트 (시뮬레이터·ROS 불필요, 약 90초)
python3 -m pytest test/ -q

# (5) SIM ↔ ROS 2 연결 진단 — 시뮬레이터를 켠 뒤에 돌린다
bash /mnt/c/Users/<사용자>/workspace/S15P21A205/ros2/scripts/check_sim_link.sh
```

> (4) 의 `test_ported_modules_match_the_originals` 하나는 현재 실패한다 (실측
> 2026-09-17 — 307 passed · 1 failed · 1 skipped). 이식본 `ad/path_manager.py`
> 가 원본보다 앞서 있어서 나는 차이이고, **환경 문제가 아니다.**

> **gRPC 로만 수집할 거라면 (5) 의 DDS 항목이 빨간색이어도 된다.** 데이터 수집
> 경로는 gRPC 7789 하나만 쓴다 ([관리페이지-사용법.md §2](관리페이지-사용법.md)).

### 9-2. 증상별 대처

| 증상 | 원인과 대처 |
|---|---|
| `wsl --install` 후 Ubuntu 창이 안 뜬다 | 재부팅. `wsl -l -v` 에 `Ubuntu-22.04` 가 없으면 `wsl --install -d Ubuntu-22.04` 를 다시 |
| `ros2` 명령이 없다 | `source ~/.ros_env`. `.bashrc` 등록을 빼먹었는지 확인 — 위 (1) |
| `colcon build` 가 `eagleeye_msgs` 에서 죽는다 | 리포 경로에 한글·공백이 있다. ASCII 경로로 옮긴다 — 위 (2) |
| 관리 페이지가 Windows 브라우저에서 안 열린다 | WSL 안에서 `curl -I http://127.0.0.1:8820/` 로 먼저 가른다. WSL 에서 되는데 Windows 에서 안 되면 `wsl --shutdown` 후 재시도 — 위 (3) |
| 지도가 안 그려진다 | `morai/MGeoData` 가 없다 — 리포를 얕게 클론했는지 확인 |
| 노드가 `rtps_init: failed to create unicast sockets` | 같은 `ParticipantIndex` 를 두 프로세스가 썼다. launch 는 13·14 를 쓰므로 CLI 쪽을 비운다 |
| 센서가 0 패킷이다 | §8-3 을 안 했거나 Windows python 을 못 찾은 것이다. 관리 페이지 `기록` 카드에 이유가 남는다 |
| gRPC 가 안 붙는다 | SIM 이 떠 있고 맵이 로드됐는지 확인 — 위 (5). WSL 에서 `127.0.0.1` 대신 게이트웨이로 나가는 것은 노드가 알아서 한다 |

자세한 배경은 [ros2/TROUBLESHOOTING.md](../ros2/TROUBLESHOOTING.md) 와
[개발환경.md](개발환경.md) 에 있다.

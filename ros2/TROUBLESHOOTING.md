# MORAI SIM ↔ ROS 2 연결 · 실행 가이드

WSL(ROS 2)과 MORAI SIM(Windows)을 **한 PC에서** 붙여 주행시키는 절차와, 이틀간 겪은 문제 기록.
전부 실측으로 확인한 것이며 추측은 "미검증"으로 표시했다.

> 이 문제들은 팀 최종 구성(PC-A/B/C 별도 머신, 같은 LAN)에서는 대부분 발생하지 않는다.
> 같은 세그먼트라 DDS 멀티캐스트가 그냥 통한다. 아래는 **혼자 한 대에서 개발할 때** 겪는 것들이다.

---

# 1. 실행 절차

## 1-1. 한 번만 해두면 되는 것

**인터페이스 메트릭** — 이게 안 되어 있으면 SIM 이 엉뚱한 랜카드에 DDS 를 물어 WSL 이 못 본다.

```powershell
# 관리자 PowerShell. 재부팅해도 유지된다.
Set-NetIPInterface -InterfaceAlias "vEthernet (WSL)" -InterfaceMetric 10
Get-NetIPInterface -AddressFamily IPv4 | Sort-Object InterfaceMetric | Format-Table InterfaceAlias, InterfaceMetric
```

`vEthernet (WSL)` 이 **다른 어댑터보다 낮으면** 된다. 되돌리려면 `-InterfaceMetric 5000`.

**Network Settings 저장** — 채널을 한 번 잡고 `Save` 해두면 다음부터 `Load` 한 번으로 끝난다.
시뮬 재시작마다 초기화되므로 필수다. 필요한 채널은 §1-2 참고.

## 1-2. 매번 하는 것

**① 시뮬레이터**

```
런처 실행 → 시뮬 실행 → 맵 로드 → 재생(Play)
Network Settings → Load → Connect
```

채널이 없으면 직접 추가한다. `Publisher, Subscriber, Service` 탭:

| 항목 | Message Type | Topic |
|---|---|---|
| Ego Vehicle Status | `morai_ros2_msgs/msg/EgoVehicleStatus` | `/ego_vehicle_status` |
| Object Info | `morai_ros2_msgs/msg/ObjectStatusList` | `/object_status` |
| Get TrafficLight Status | `morai_ros2_msgs/msg/GetTrafficLightStatus` | `/traffic_light_status` |

`Cmd Control` 탭: `MoraiCmdController` / ROS2 / `/ctrl_cmd`, 제어 모드는 **automode**.

> `Object Info` 가 없으면 **제어 루프가 아예 시작되지 않는다** (`ros_manager.execute()` 의 `is_object_info` 게이트).
> MORAI 문서상 `Ego Ctrl Cmd` 기본 토픽은 `/ctrl_cmd_0` 다. 우리 설정은 `/ctrl_cmd` 라 `drive.sh` 가 리맵한다.

**② 연결 확인** — 한 줄이면 어디가 막혔는지 나온다.

```bash
bash "/mnt/c/Users/SSAFY/Desktop/특화 PJT/learning logs/S15P21A205/ros2/scripts/check_sim_link.sh"
```

`전부 통과` 가 나오면 주행 가능하다. 실패하면 각 항목의 `->` 안내를 따른다.

**③ 주행**

```bash
wsl -d Ubuntu-22.04 -- bash ~/drive.sh      # Windows 터미널에서
bash ~/drive.sh                             # WSL 안에서
```

**종료는 Ctrl+C 로 한다.** 정지 명령이 나가야 차가 선다. 그냥 창을 닫으면
MORAI 가 마지막 명령을 유지해 차가 계속 굴러간다.

## 1-3. 차를 원하는 위치에 놓기

```bash
bash ~/place-ego              # 후보 목록을 보여준다 (옮기지는 않는다)
bash ~/place-ego 1            # 1번 지점으로 이동
bash ~/place-ego --index 887  # 경로점 번호로 직접 지정
bash ~/place-ego 1 --actor 2 --offset 80   # 2번 Ego 를 1번 지점 80 m 앞에
python3 ~/check_pose.py       # 지금 위치가 경로 위인지, 방향이 맞는지 확인
```

번호는 **직선 구간이 긴 순서**로 자동으로 매겨진다. 경로를 바꾸면 그 경로 기준으로 다시 계산된다.
진입 50 m 를 쓰고도 200 m 이상 남는 구간만 후보에 넣는다.

```
 번호  경로점    직선길이          x           y     heading
    1     887    1489 m       2.92       -7.33    -47.31
    2    5272    1106 m     698.15     -795.83    132.09
    3    4630     315 m     788.59    -1091.13     90.83
```

레포 원본은 `ros2/scripts/place_ego.py` 다. 목표 지점의 지면 높이를 MGeo 에서 읽어 쓰므로
공중에서 떨어지거나 파묻히지 않는다. 이전 위치의 z 를 그대로 쓰면 그런 일이 생긴다.

- **직선 구간에서 출발시킬 것.** 커브 한가운데에 놓으면 물리 리셋 직후라 지그재그로 이상 주행한다
- 방향이 경로와 ±20° 안이어야 한다. 반대면 pure pursuit 이 전방에서 경로점을 못 찾아 직진해 버린다
- 위치는 정확할 필요 없다. 경로 위(수 m 이내)면 알아서 합류한다

---

## 1-3-1. 주행 기록과 환경변수

주행할 때마다 `ros2/runs/<타임스탬프>/` 에 기록이 남는다.

```
trace.csv    매 제어 주기. 위치·자세·속도·목표속도·제어출력·횡이탈·경로점
meta.json    맵·경로·차량 제원·PID·pure pursuit·git 커밋·제원 출처
```

읽는 법:

```bash
python3 ros2/scripts/trace_report.py            # 가장 최근 주행
python3 ros2/scripts/trace_report.py --list     # 목록
python3 ros2/scripts/trace_report.py A B        # 두 주행 비교
```

**이 환경에서 RViz 는 쓸 수 없다** — WSLg 에서 rviz2 를 띄우면 시스템이 멈춘다
(2026-09-11 강제 재부팅). 주행 품질은 이 기록으로 수치 확인한다.

| 환경변수 | 뜻 |
|---|---|
| `MORAI_TRACE=0` | 기록하지 않는다. 기록 자체의 부하를 재는 대조군용 |
| `MORAI_RUN_DIR` | 저장 위치. 기본은 `ros2/runs` |
| `MORAI_VEHICLE_SPEC=0` | 차량 제원을 시뮬레이터에 묻지 않고 `config.json` 값만 쓴다 |

**차량 제원은 기동 시 `Actor/GetVehicleSpec` 으로 읽어 덮어쓴다.** 손으로 적어 두면
차를 바꿀 때 어긋나고, 어긋나도 터지지 않아 조용히 성능만 깎인다(2026-09-11
`max_steering` 36.25 → 실제 30.985, 조향이 요구의 85.5% 만 나갔다).

조회에 실패하면 약 3초 뒤 설정값으로 물러나고 주행은 계속된다. 어느 쪽을 썼는지는
`meta.json` 의 `vehicle_spec_source` 에 남는다.

**프레임 놓침 3.3% 는 WSL/ROS2 타이머의 기본 지터다**(기록을 꺼도 난다). 기록은
`/mnt/c` 에 쓸 때만 1.5%p 를 얹는다. 신경 쓰이면 `MORAI_RUN_DIR` 로 로컬 디스크를 준다.

---

## 1-4. Ego 2대로 돌리기 (multi-ego)

**된다. 2026-09-10 실측으로 확인했다.** 네트워크 설정을 새로 할 게 없고 코드도 안 고친다.

SIM 에 Ego 를 2대 띄우면 두 번째 Ego 의 토픽에 **`/ego_2/` 접두사가 자동으로 붙는다.**

| 코드 안 이름 | 1번 Ego | 2번 Ego |
|---|---|---|
| `/ego_vehicle_status` | 그대로 | `/ego_2/ego_vehicle_status` |
| `/object_status` | 그대로 | `/ego_2/object_status` |
| `/traffic_light_status` | 그대로 | `/ego_2/traffic_light_status` |
| `/traffic_light_control` | 그대로 | `/ego_2/traffic_light_control` |
| `/lamps` | 그대로 | `/ego_2/lamps` |
| `/ctrl_cmd_0` | `/ctrl_cmd` | **`/ego_2/dafault_topic`** |

**제어 토픽만 규칙에서 벗어난다.** `dafault` 는 MORAI 쪽 오타이며 `/ego_2/ctrl_cmd` 는 **없다**.
타입은 `morai_ros2_msgs/msg/CtrlCmd` 가 맞고 SIM 이 실제로 구독한다.

2번 Ego 용 노드는 리맵만 붙이면 된다:

```bash
ros2 run morai_standard morai_standard_node --ros-args   -r __node:=morai_standard_ego2   -r /ctrl_cmd_0:=/ego_2/dafault_topic   -r /ego_vehicle_status:=/ego_2/ego_vehicle_status   -r /object_status:=/ego_2/object_status   -r /traffic_light_status:=/ego_2/traffic_light_status   -r /traffic_light_control:=/ego_2/traffic_light_control   -r /lamps:=/ego_2/lamps   -r /global_path:=/ego_2/global_path -r /local_path:=/ego_2/local_path   -r /odom:=/ego_2/odom -r /tf:=/ego_2/tf
```

앞의 6줄이 SIM 과 주고받는 것이고, 뒤 4줄은 RViz 용이라 SIM 과 무관하지만 노드가 2개면
서로 덮어쓴다. `__node:=` 는 노드 이름이 `morai_standard` 로 하드코딩돼 있어 필요하다.

**제어가 갈라졌는지 확인:**

```bash
bash ~/place-ego 1
bash ~/place-ego 1 --actor 2 --offset 80    # 붙어 있으면 밀림과 반응을 구분 못 한다
bash ~/check-ego2
```

`ego2 가속반응 O / 제동반응 O`, `ego1 가속반응 X` 면 성공이다.
**가속만 보면 안 된다** — 앞뒤로 붙어 있으면 뒤차가 앞차를 밀어서 두 대 다 움직인다.
밀린 차는 `brake 1.0` 에 안 서므로 제동 반응이 진짜 판별자다.

### 남은 제약

- **tf frame 이름이 하드코딩**이다 (`map` → `gps`, `ros_manager.py:185`). 리맵은 토픽 이름만
  바꾸고 메시지 안의 문자열은 못 바꾼다. 이 노드는 tf 를 쏘기만 하고 읽지 않아 기능은
  안 깨지지만 RViz 표시가 겹친다.
- **`config.json` 이 싱글턴이고 경로가 고정**이라 노드 2개가 같은 경로·같은 튜닝으로 달린다.
  앞차에만 다른 거동을 주려면 `Config` 가 파일 경로를 인자로 받아야 한다.

---

# 2. 안 될 때 — 3분 진단

`check_sim_link.sh` 가 하는 일을 손으로 하면 이렇다.

### ① SIM 의 ROS 2 가 살아 있나

```powershell
Get-Content "$env:USERPROFILE\AppData\LocalLow\Morai\Simulator\Player.log" |
  Select-String "RMW:|RuntimeError" | Select-Object -Last 3
```

| 결과 | 의미 |
|---|---|
| `RMW: rmw_cyclonedds_cpp` 만 | 정상 |
| `RuntimeError ... rcl/node.c:264` | **노드 생성 실패.** `CYCLONEDDS_URI` 를 걸었다면 그것 때문이다 (→ §3-4) |

### ② SIM 이 어느 랜카드에 물렸나 — **가장 중요한 지표**

```powershell
Get-NetUDPEndpoint -OwningProcess (Get-Process Simulator).Id |
  Select-Object LocalAddress, LocalPort | Sort-Object LocalPort
```

| 결과 | 의미 |
|---|---|
| 포트 없음 | ROS 2 미연결. Network Settings 에서 Connect |
| `7400`, `7401` + **WSL 게이트웨이 IP** | **정상** |
| `7400`, `7401` + 다른 IP | 메트릭 문제 (→ §1-1, §3-2) |

WSL 게이트웨이 IP 는 `ip route | grep default` 로 확인한다.

### ③ 진짜로 붙었나 — **토픽 목록으로 판정하지 말 것**

우리 노드가 **구독만 해도** 토픽 이름은 목록에 뜬다. 발행자 수를 봐야 한다.

```bash
ros2 node list                          # /MoraiSimNode 가 보여야 한다
ros2 topic info /ego_vehicle_status     # Publisher count: 1 이어야 한다
```

### ④ 붙었는데 차가 안 움직이면 — 격리 테스트

노드를 의심하기 전에 노드 없이 직접 쏴본다.

```bash
ros2 topic pub -r 20 /ctrl_cmd morai_ros2_msgs/msg/CtrlCmd \
  "{longl_cmd_type: 1, accel: 0.5, brake: 0.0, front_steer: 0.0}"
```

정상이면 5초에 0 → 100 km/h 까지 오른다. 안 오르면 SIM 쪽 문제다 (→ §3-6).
조향 필드명은 **`front_steer`** 다 (`steering` 아님).

### 정상 상태 실측값

```
ros2 node list          →  /MoraiSimNode
/ego_vehicle_status         49 Hz
/object_status              98 Hz
/traffic_light_status       49 Hz
```

---

# 3. 겪은 이슈 기록

## 3-1. SIM 이 WSL 에서 접근 불가한 어댑터에 DDS 를 물림 (2026-09-09)

**증상** 설정은 정상인데 토픽 0개.

**원인** WSL 가상 어댑터가 **두 개**였고 SIM 이 접근 불가한 쪽을 골랐다.

```
vEthernet (WSL)                     172.24.80.1   ← WSL 이 쓰는 쪽
vEthernet (WSL (Hyper-V firewall))  172.26.96.1   ← WSL 에서 timeout
```

**해결** 잔재 어댑터 비활성화 + **시뮬 재시작**. 지금은 §3-2 의 메트릭 방식을 쓴다.

## 3-2. 같은 증상, 이번엔 Wi-Fi (2026-09-10) — **최종 해결책**

**원인** 인터페이스 **메트릭**. CycloneDDS 는 낮은 쪽을 먼저 고른다.

```
Wi-Fi              35
vEthernet (WSL)  5000    ← 항상 짐
```

**해결**

```powershell
Set-NetIPInterface -InterfaceAlias "vEthernet (WSL)" -InterfaceMetric 10
```

시뮬 재시작 후 `172.24.80.1` 에 바인딩되고 바로 붙었다 (`/MoraiSimNode`, Publisher 1, 48.8 Hz).
인터넷은 그대로 Wi-Fi 로 나가고 WSL 통신도 정상임을 확인했다. **재부팅해도 유지된다.**

§3-1 과 같은 원리지만 없애는 대신 우선순위를 올리는 쪽이라 부작용이 적다.

## 3-3. Network Settings 에 Publisher 채널이 없음 (2026-09-09)

`Cmd Control` 탭만 설정돼 있었다. 그건 SIM 이 **받는** 쪽이라 SIM 이 내보내는 채널은 하나도 없었다.
→ §1-2 의 표대로 추가하고 `Save`.

## 3-4. `CYCLONEDDS_URI` 로 인터페이스를 지정하면 SIM 이 죽는다

**증상** `RuntimeError: error not set, at rcl/node.c:264`. DDS 포트가 하나도 안 열린다.

- SIM 은 `CYCLONEDDS_URI` 를 **읽는다** (설정을 걸면 동작이 바뀐다)
- `<Interfaces><NetworkInterface address="..."/>` (신문법) → **실패**
- `<General><NetworkInterfaceAddress>` (구문법) → **실패**
- `Peers` + `ParticipantIndex` 만 있는 최소 설정 → 노드 생성은 됨

**결론: 이 빌드에서 인터페이스 지정은 두 문법 모두 막혀 있다.** 메트릭으로 해결할 것.

## 3-4-1. mirrored 모드 + SIM 이 FastRTPS 로 뜬 경우 (2026-09-14)

**증상** SPDP 는 되는데 SEDP 가 안 온다. `ros2 node list` 는 비고 토픽은 기본 2개뿐인데,
CycloneDDS discovery 추적을 켜면 MORAI 참여자가 `NEW` 로 잡힌다.

```
SPDP ST0 ... NEW (data udp/70.12.246.20:7413 udp/192.168.217.83:7413
                  meta udp/70.12.246.20:7412 udp/192.168.217.83:7412)
property_list={1:"PARTICIPANT_TYPE":"SIMPLE"}
```

**원인** MORAI 가 알리는 로케이터 **두 개 모두 WSL 에서 닿지 않는다.**

| 주소 | WSL 에서 `ip route get` | 왜 못 닿나 |
|---|---|---|
| `70.12.246.20` | `local ... dev lo` | mirrored 라 WSL 도 같은 IP 를 갖는다. 보낸 패킷이 WSL 자기 스택으로 흡수된다 |
| `192.168.217.83` | 기본 게이트웨이로 나감 | Windows 의 Loopback Pseudo-Interface 주소다. ping 무응답 |
| `127.0.0.1` | `loopback0` | **닿는다** (gRPC 7789 로 확인). 그런데 MORAI 가 이 주소를 안 알린다 |

우리가 먼저 127.0.0.1 로 SPDP 를 보내므로 참여자 발견까지는 된다. 그 다음 단계에서
MORAI 가 알린 주소로 보내야 하는데 그게 막혀 SEDP 가 끝나지 않는다.

**판별** Player.log 의 RMW 줄을 본다.

```powershell
Get-Content "$env:USERPROFILE\AppData\LocalLow\Morai\Simulator\Player.log" |
  Select-String "RMW:" | Select-Object -Last 1
```

| 값 | 포트 | 의미 |
|---|---|---|
| `rmw_cyclonedds_cpp` | 7400 · 7401 | 정상 (§2-①) |
| `rmw_fastrtps_cpp` | 7400 · 7412 · 7413 | **이 증상.** Windows 에 `RMW_IMPLEMENTATION` 이 안 걸려 있다 |

**1단계 — RMW 를 CycloneDDS 로** (확인함). Windows 사용자 환경변수에
`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` 를 걸고 **런처까지 종료 후 재시작**한다.
포트가 `7400 · 7401` 로 바뀐다. 그런데 **이것만으로는 아직 안 붙는다.**

## 3-4-2. mirrored 는 Windows 와 포트 네임스페이스를 공유한다 (2026-09-14)

**증상** WSL 쪽에서 멀티캐스트 기본 설정으로 노드를 띄우면 이렇게 죽는다.

```
ddsi_udp_create_conn: failed to bind to ANY:7400: address in use
rmw_create_node: failed to create domain, error Error
```

리눅스에서 `ss -lun` 으로 보면 7400 은 **비어 있다.** 그런데도 바인딩이 실패한다.
MORAI 가 Windows 쪽에서 잡고 있기 때문이다.

**따라서 WSL 쪽은 멀티캐스트 디스커버리를 쓸 수 없다.** 7400 이 SPDP 멀티캐스트
포트인데 그걸 바인딩할 수 없다. 유니캐스트로 찾아야 한다.

**그런데 유니캐스트도 그냥은 안 된다.** 유니캐스트 SPDP 포트는 참여자 인덱스에서
정해진다(`7400 + 10 + 2*index`). MORAI 의 CycloneDDS 는 기본값에서 인덱스를
고정하지 않아 **임의 포트**를 쓴다.

| SIM 의 RMW | SIM 이 여는 포트 | WSL 이 찾을 수 있나 |
|---|---|---|
| `rmw_fastrtps_cpp` | 7400 · **7412 · 7413** | 찾는다 (인덱스 1 고정) |
| `rmw_cyclonedds_cpp` 기본 | 7400 · 7401 · **55238 · 55239** | 못 찾는다 (임의 포트) |
| `rmw_cyclonedds_cpp` + 인덱스 고정 | 7400 · 7401 · **7410 · 7411** | 찾는다 |

**2단계 — SIM 의 참여자 인덱스를 고정한다** (미검증). 레포에 최소 설정을 넣어 두었다.

```powershell
[Environment]::SetEnvironmentVariable('CYCLONEDDS_URI',
  'file://C:/Users/SSAFY/workspace/S15P21A205/tools/morai-ros2/sim-cyclonedds.xml','User')
```

`ParticipantIndex` 와 `Peers` 만 있는 최소 설정이다. **인터페이스는 지정하지 않는다** —
§3-4 대로 두 문법 모두 SIM 을 죽인다. 런처 재시작 뒤 `7410 · 7411` 이 보이면 성공이다.
Player.log 에 `RuntimeError` 가 남으면 이 설정을 빼고 §3-4 로 돌아간다.

§3-2 의 인터페이스 메트릭 방식은 **NAT 모드 전용**이다. mirrored 모드에는
`vEthernet (WSL)` 어댑터 자체가 없어 적용할 수 없다.

## 3-4-3. mirrored 를 NAT 으로 되돌려 해결했다 (2026-09-14) — **동작 확인**

§3-4-1 · §3-4-2 의 막다른 길은 **로케이터** 때문이었다. mirrored 는 WSL 이 Windows 와
같은 IP 를 갖는다. MORAI 는 자기 Wi-Fi 주소만 로케이터로 알리는데, WSL 에서 그
주소로 보낸 패킷은 WSL 자기 스택이 흡수해 Windows 에 닿지 않는다.

UDP 로 직접 쟀다. 양쪽에 listener 를 띄우고 서로 보냈다.

| 방향 | `127.0.0.1` | `70.12.246.20` (Windows Wi-Fi) |
|---|---|---|
| Windows → WSL | 도착 | 미도착 |
| WSL → Windows | 도착 | **미도착** |

MORAI 가 알리는 것은 `70.12.246.20` 뿐이므로 응답을 보낼 방법이 없다. 그래서
참여자 발견(SPDP)까지만 되고 엔드포인트 교환(SEDP)이 끝나지 않았다.

### 해결 — 세 단계 전부 필요하다

**① `.wslconfig` 를 NAT 으로.** mirrored 판본은 `.wslconfig.mirrored.bak` 에 백업했다.

```ini
[wsl2]
networkingMode=NAT
```

`wsl --shutdown` 후 재기동하면 WSL 이 자기 IP 를 갖는다(실측 `172.20.144.241`,
게이트웨이 `172.20.144.1`). 이제 `70.12.246.20` 이 게이트웨이를 거쳐 라우팅된다.

**② 인터페이스 메트릭** (§3-2 와 같다. 관리자 PowerShell).

```powershell
Set-NetIPInterface -InterfaceAlias "vEthernet (WSL (Hyper-V firewall))" -InterfaceMetric 10
```

**③ 시뮬레이터 재시작.** 네트워크가 바뀌기 전에 뜬 시뮬은 옛 어댑터에 물려 있다.

### 결과

```
ros2 node list      →  /MoraiSimNode
/ego_vehicle_status     Publisher 1 · 48.7 Hz
/object_status          Publisher 1
/ctrl_cmd               Subscription 1
```

### NAT 으로 바꾸면 함께 바뀌는 것

**WSL 의 `127.0.0.1` 이 더 이상 Windows 에 닿지 않는다.** gRPC(7789)·rosbridge(9090)
주소를 게이트웨이로 바꿔야 한다. `ip route show default` 로 매번 찾는다 —
WSL 을 재시작할 때마다 바뀐다.

### Peers 는 둘로 나뉜다 — 하나만 넣으면 한쪽이 조용히 끊긴다

`127.0.0.1` 을 빼면 안 된다. NAT 에서 그것은 WSL 자기 자신이고, **WSL 안의 노드끼리**
서로를 찾는 경로다. 빼 놓으면 SIM 과는 붙는데 우리 노드끼리 안 붙어
`suspect_driver 의 enable 서비스가 없다` 로 나타난다(실측).

```xml
<Interfaces>
  <NetworkInterface name="eth0" presence_required="false" multicast="false"/>
  <NetworkInterface name="lo"   presence_required="false" multicast="false"/>
</Interfaces>
<Peers>
  <Peer address="127.0.0.1"/>              <!-- WSL 안의 노드끼리 -->
  <Peer address="172.20.144.1:7410"/>      <!-- 게이트웨이 = Windows -->
  <Peer address="70.12.246.20:7410"/>      <!-- Windows Wi-Fi -->
</Peers>
```

인터페이스도 둘 다 켠다. `eth0` 만 켜면 `127.0.0.1` 피어로 보낼 수가 없고, `lo` 만
켜면 MORAI 가 우리에게 되돌려 보낼 주소가 WSL 밖에서 쓸모없어진다. `eth0` 을 먼저
둬서 바깥에 알리는 주소가 라우팅 가능한 쪽이 되게 한다.

Windows 쪽 피어에는 **포트 7410 을 박는다.** MORAI 의 ParticipantIndex 를 0 으로
고정했으므로(`tools/morai-ros2/sim-cyclonedds.xml`) 유니캐스트 SPDP 포트가 7410 이다.
포트를 안 쓰면 인덱스 0~30 을 전부 두드려 열리지 않은 포트마다
`ddsi_udp_conn_write ... retcode -3` 이 쏟아진다.

### 덤 — 둘째 Ego 의 ROS 2 토픽이 확인됐다

gRPC `SpawnVehicle(multi_ego:true)` 로 띄운 차량이 `/ego_2/ego_vehicle_status` ·
`/ego_2/object_status` 로 나온다. 오래 미확인이던 항목이다.

## 3-5. `Peers` 에 SIM 주소를 넣어도 안 된다

Cyclone 은 피어에게 `7410`, `7412`… 로 탐색을 보내는데 SIM 은 `ParticipantIndex` 기본값(`none`)이라
**임의의 높은 포트**를 쓴다. 주소를 알아도 문을 못 찾는다.

§3-1 이 통했던 것도 유니캐스트 덕이 아니라, SIM 이 WSL 가상 스위치에 물리면서
**같은 세그먼트가 되어 멀티캐스트가 통한** 것이었다.

## 3-6. 연결돼 있는데 명령이 안 먹음 — **원인 미규명**

**증상** `/ctrl_cmd` 구독자는 1개인데 SIM 이 `throttle 0.0` 을 보고하고 차는 크리핑(6 km/h)만 한다.

**해결** Network Settings 에서 **Disconnect → Connect**. 왜 그런지는 못 밝혔다. **재발할 수 있다.**
판정은 §2-④ 격리 테스트로 30초면 갈린다.

## 3-7. `GetVehicleNetworkSetting`(gRPC) 은 실제 설정과 **섞여서** 온다

**2026-09-10 정정.** "전부 기본 템플릿"이라던 이전 기록은 절반만 맞았다. 실측하면 이렇다.

| 항목 | gRPC 응답 | 실제 ROS2 토픽 | |
|---|---|---|---|
| `MoraiCmdController` | `/ctrl_cmd` | `/ctrl_cmd` | 일치 |
| 2번 Ego 네임스페이스 | `/ego_2/...` | `/ego_2/...` | 일치 |
| `MoraiInfoPublisher` | `/Ego_topic` | `/ego_vehicle_status` | **불일치** |
| `MoraiObjectInfoPublisher` | `/Object_topic` | `/object_status` | **불일치** |

**판정 기준: 토픽 이름은 `ros2 topic list` 로, 구조(Ego 개수·네임스페이스)는 gRPC 로 본다.**
`BRIDGE_IP/PORT`(127.0.0.1:9090) 는 ROS1 rosbridge 용 필드라 ROS2 네이티브 모드에서는 안 쓴다.

**`GetAllActorsState` 가 빈 배열을 돌려준다던 것도 틀렸다. 필터가 필수다.**
`GetAllActorsFilter` 는 `client_key / vehicle / pedestrian / obstacle` 네 개의 bool 이고
전부 비면 빈 배열이 온다. `{"vehicle": true}` 를 넣어야 나온다.

```python
invoke(conn, cat, "127.0.0.1:7789",
       "morai_sim_api.actor.Actor/GetAllActorsState", {"vehicle": True})
```

접속 주소는 `127.0.0.1:7789` · `[::1]:7789` · `localhost:7789` **셋 다 된다**(2026-09-10 실측).
"IPv6 로만 리슨한다"던 이전 기록도 지금은 맞지 않는다.
요청은 `ObjectInfo` 를 그대로 넣는다: `{"id": {"value": "Ego"}, "objectType": "OBJECT_TYPE_VEHICLE"}`.
액터 id 는 1번이 `"Ego"`, 2번 Ego 가 `"2"` 다.

## 3-8. 노드를 꺼도 차가 계속 달림 (코드 버그, 수정됨)

rclpy 기본 SIGINT 핸들러가 spin 을 깨우기 전에 **컨텍스트부터 내려서** `send_stop()` 이
`publisher's context is invalid` 로 실패했다. 차가 59 km/h 로 계속 달렸다.
`rclpy.init(signal_handler_options=SignalHandlerOptions.NO)` 로 해결. 커밋 `26d0e13`.

## 3-9. 시뮬 시간이 멈춤 — gRPC `Resume` · 화면 재생으로 안 풀림 (2026-09-15)

**증상** 노드는 전부 정상(제어 명령 30 Hz · gRPC 송신 80 Hz · 센서 수신)인데 AUTO · 기어 D · 스로틀 1.0 에도 참값 속도가 0 이다. 기어 D 크리핑조차 없다.

| 판정 근거 | 멈췄을 때 |
|---|---|
| 신호 색 | 20 분 동안 40개가 한 번도 안 바뀐다 — 정상이면 수십 초 안에 바뀐다 |
| 참값 위치 | 스로틀 0.3 을 80 Hz 로 2 s 줘도 소수점 셋째 자리까지 그대로 |
| 인지 방향 | 차를 옮겨도(`SetTransform`) 옮기기 전 방향 그대로 — IMU 가 갱신되지 않는다 |
| 센서 수신 | 계속 들어온다 — 수신 수로는 못 가른다 |

**해결** MORAI 재시작 → 센서 Connect(브리지는 그대로 둔다). gRPC `Start` · `Resume` 과 화면 재생 버튼으로는 풀리지 않았다. **원인 미규명.**
판정은 신호 색 변화로 먼저 한다 — `GetIntersectionTLInfo` 로 2 s 간격으로 읽어 한 번이라도 바뀌면 시뮬 시간이 흐른다. 읽기만 하므로 차를 건드리지 않는다.

## 3-10. 로컬 MGeo 의 교차로 제어기를 시뮬레이터가 모름 (2026-09-15)

노드가 쓰는 `ros2/data/MgeoData`(로컬 · .gitignore)와 리포 `morai/MGeoData` 의 K-City 데이터가 다르다 — 순환 코스 78 대 80 링크, 교차로 제어기 `IntTL8` 대 `IntTL3`. 시뮬레이터는 `IntTL8` 에 `GetIntersectionTLInfo` 로 **신호 0개**를 돌려준다. 거기 묶인 코스 신호 `C119BS010040` · `046` · `047` 은 `GetTrafficLightInfo`(신호 id)로는 답한다.

`morai_io_node` 는 제어기 응답에 없는 차량 신호를 id 로 읽는다(`traffic_light_poller.py`). 상태 줄 `신호 조회 … (신호 43 · id 3 …)` 의 `id N` 이 그 수다. 기동 로그에 id 로 읽는 신호 목록이 한 번 찍힌다.

---

# 4. 남은 위험

- **WSL 네트워크가 재생성되면** 게이트웨이 IP 가 바뀌어 `~/cyclonedds.xml` 의 `Peer` 가 어긋날 수 있다.
  `wsl --shutdown` 후에는 `ip route | grep default` 로 확인할 것
- **§3-6 은 원인 미규명**이라 재발할 수 있다
- **§3-9 시뮬 시간 멈춤도 원인 미규명**이다 — 차가 안 움직이면 신호 색 변화부터 본다
- 시뮬 재시작마다 Network Settings `Load` 가 필요하다

## 근본 대안 — SIM ↔ 노드만 UDP

§3-1·3-2 는 **"SIM 의 Cyclone 이 어느 랜카드를 고르는지 우리가 제어할 수 없다"** 는 같은 뿌리다.
DDS 가 WSL 경계를 넘지 않게 하면 이 문제군이 통째로 사라진다.

```
SIM ──UDP──▶ ros_manager(morai_io) ──ROS 2 토픽──▶ 나머지 노드 전부
```

- UDP 는 IP:포트를 직접 지정하므로 NAT 에서 문제가 없다
- 팀 ROS 2 아키텍처는 그대로. 명세의 "전송 경계 한 곳" 설계와도 일치한다
- MORAI UDP 예제(`MORAI-DriveExample_UDP`)는 **`autonomous_driving/` 이 우리 것과 동일**하고
  `network/` 만 다르다. 바꿀 파일이 한 겹이다

**미결정.** 팀 명세가 새로 나온 뒤 결정한다.

---

# 5. 하지 말 것

- **토픽 목록으로 연결 판정하지 말 것** — 구독만 해도 이름이 뜬다. `ros2 topic info` 의 Publisher count 를 볼 것
- **`CYCLONEDDS_URI` 에 인터페이스 지정하지 말 것** — SIM 이 죽는다 (§3-4)
- **`GetVehicleNetworkSetting` 결과를 근거로 쓰지 말 것** (§3-7)
- **`networkingMode=mirrored` 로 바꾸지 말 것** — 시뮬이 잡은 7400 을 WSL 이 못 열어 노드 생성이 실패한다
- **`AllowMulticast=false` 로 끄지 말 것** — 탐색 자체가 실패한다
- **커브 한가운데로 텔레포트하고 성능을 측정하지 말 것** — 물리 리셋 직후라 지그재그가 난다

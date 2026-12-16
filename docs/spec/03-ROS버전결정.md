> EagleEye 시스템 명세서 v0.7 · [문서 인덱스](README.md)

### 2.4 ROS 버전 결정 근거 (26.R1 릴리스 노트 검증 완료 · 2026-08-30)

#### (1) 결론

**ROS 2 Humble로 확정한다.** 26.R1부터 MORAI SIM이 ROS 2를 **네이티브로 지원**하므로, v0.2에서 전제했던 gRPC 외부 브리지 우회 경로와 Go/No-Go 게이트는 폐기한다.

#### (2) 검증 결과

| 확인 사항 | 결과 |
|---|---|
| **네이티브 ROS 2 지원** | **26.R1.0(2026-04-09)에서 추가.** Network 항목에 "[ROS2] ROS2 Native 통신 인터페이스 지원 추가 / ROS2 메시지 추가 / ROS2 설정 UI 추가" 명시 |
| 공식 ROS 2 자율주행 예제 | `MORAI-DriveExample_ROS2` (main) 신규 추가 — 26.R1.0 릴리스 노트 |
| 공식 ROS 2 메시지 패키지 | `MORAI-ROS2_morai_msgs` (MIT). 최신 릴리스 **26.R1 / 2026-04-08** — 우리 빌드와 세대 일치 |
| 지원 ROS 2 버전 | Foxy / Galactic / **Humble(2025.12~)** / Jazzy(2026.1~) |
| 권장 개발 환경 | Windows는 WSL2 + Ubuntu 22.04, ROS 2 Humble 설치 후 메시지 저장소 clone → `colcon build` |
| ~~gRPC 브리지 + connector.py~~ | **불필요.** 24.R2 이하에서만 해당 |

#### (3) 사용 빌드 — **26.R1.H3 확정**

| 항목 | 내용 |
|---|---|
| 확정 버전 | **26.R1.H3** |
| ROS 2 네이티브 지원 | 포함 (26.R1.0에서 추가) |
| 26.R1.H1 이하의 수정 사항 | H3에 모두 포함됨 |

**운영 규칙**

- 팀원 6인 전원 **동일 버전(26.R1.H3)** 을 사용한다. 버전 불일치는 "내 PC에서는 되는데" 유형의 재현 불가 이슈를 만든다.
- 빌드 버전을 팀 위키에 고정 기재하고, **개인이 임의로 업데이트하지 않는다.** 프로젝트 기간 중 버전 변경이 필요하면 팀 합의 후 전원 동시에 적용한다.
- 26.R1.H2 / H3에서 추가된 변경 사항은 본 문서 작성 시점에 릴리스 노트를 확보하지 못했다. 1주차에 매뉴얼의 릴리스 노트를 확인하여 인터페이스 변경이 있으면 §3.4 ICD에 반영한다.

#### (4) 26.R1.0에서 우리 프로젝트에 유리해진 항목

| 변경 | 활용 |
|---|---|
| **Ego 기준 좌·우 차선 경계 거리 + `cross_track_error` 인터페이스 추가** | 자차 횡편차의 **정답값**. 차선 인식 모델(SIM-04) 정확도 평가 지표로 직접 사용. 단 원본 지도에 차선 경계 정보가 없으면 미출력 |
| GPS 가상 맵 좌표를 **UTM 52(한국) 기준으로 통일** | 관제 지도용 UTM → WGS84 변환 단순화 (§10-3-1) |
| Ego Ctrl Cmd / Ego Vehicle Status에 front·rear steer 추가 | 후륜 조향 차량용. 본 프로젝트는 미사용 |
| `R_KR_PR_K-city_2025` 갱신, `R_KR_PG_Katech_HQ`, `V_KR_PG_Virtual_Kcity` 추가 | 맵 선정(§10-4) 후보 확대 |

#### (5) ROS 2를 선택한 근거 (ROS 1 대비)

| 항목 | ROS 1 Noetic | ROS 2 Humble | 판단 |
|---|---|---|---|
| Python | 3.8 (2024-10 EOL) | **3.10** | **결정적.** 최신 PyTorch·ultralytics가 3.8을 끊는 중. AI 3인 체제에서 버전 충돌 회피가 최우선 |
| QoS | 사실상 미지원 (TCPROS) | **BEST_EFFORT / RELIABLE / TRANSIENT_LOCAL 지정 가능** | **결정적.** §3.4 (4) QoS 정책은 ROS 1에서 표현 불가. 영상 토픽 큐 적체로 제어가 과거 프레임을 보는 문제를 구조적으로 차단 |
| 다중 PC | `ROS_MASTER_URI`/`ROS_IP` 수동 설정, roscore 단일 장애점 | `ROS_DOMAIN_ID` 일치만으로 자동 디스커버리 | **중요.** §2.2 PC-A/PC-B 분리 구조에 직결 |
| MORAI 지원 | 오래된 네이티브 지원 | 26.R1부터 네이티브 + 공식 예제 | 동등 |
| 한국어 레퍼런스 | 압도적으로 많음 (MGeo, K-City, 데브코스 자료) | 적음 | **ROS 1 우위.** 유일한 실질적 단점 |
| 수명 / 취업 | Noetic EOL 2025-05 | Humble 지원 2027-05, Autoware Universe 채택 | ROS 2 우위. DDS·QoS는 방산·자동차 면접 소재로 유효 |

**ROS 1로 회귀할 조건** (이 경우에만 재검토): 팀에 ROS 경험자가 없고 1주차 화요일까지 ROS 2 환경 구축이 완료되지 않는 경우. 이때는 AI 스택을 별도 Python 환경으로 완전 분리해야 하며, `morai_io` 어댑터 덕분에 전환 비용은 1일 이내로 유지된다.

**하이브리드(`ros1_bridge`)는 채택하지 않는다.** 두 배포판 동시 관리와 메시지 타입 매핑 문제가 따라오며, 5주 일정에서는 순수 부채다.

#### (6) 1주차 환경 검증 절차

| 순서 | 작업 | 합격 기준 | 기한 |
|---|---|---|---|
| 1 | 전원 버전이 26.R1.H3인지 확인, 위키에 기재 | 6인 동일 | 1주 월 |
| 2 | `Edit > Network Settings`에서 **ROS 2 설정 UI** 확인 | UI 육안 확인 | 1주 월 |
| 3 | `MORAI-ROS2_morai_msgs`(26.R1) clone → `colcon build` | 빌드 성공 | 1주 월 |
| 4 | 센서 4종(카메라·IMU·Radar·GPS) 개별 연결 | 각 토픽 데이터 수신 | 1주 화 |
| 5 | `ros2 topic info /ctrl_cmd_0` `[확인]` | **Subscription count ≥ 1** | 1주 화 |
| 6 | 속도 지령 발행 (`longl_cmd_type=2`, velocity=20) | Ego 상태 토픽의 velocity 상승 | **1주 화** |
| 7 | 조향 지령 부호 확인 (steering +0.1 rad) | 의도한 방향으로 선회 | 1주 화 |
| 8 | 센서 토픽 15Hz 이상 수신 + E2E 지연 측정 | NFR-01/02 충족 | 1주 수 |
| 9 | **PC-A ↔ PC-B ↔ PC-C 3-way** 토픽 가시성 확인 (`ros2 topic list`) | 3대 상호 조회 가능 | 1주 수 |

> **5번을 반드시 넣는다.** `ros2 topic echo`와 `ros2 topic hz`는 우리 노드가 혼자 발행해도 정상으로 보이지만, **구독자 수는 시뮬레이터가 실제로 듣고 있는지를 알려준다.** 토픽명·네트워크 설정 오류를 즉시 구분할 수 있는 유일한 지표다.
>
> **9번**: WSL2는 기본 네트워크 모드에서 외부 PC가 내부 노드를 발견하지 못할 수 있다. 실패 시 `.wslconfig`에 `networkingMode=mirrored`(Windows 11)를 적용하거나 PC-B·PC-C를 Ubuntu 네이티브 부팅으로 구성한다. 이것이 안 되면 §2.2의 3대 분리 구조 자체가 성립하지 않는다.
>
> **토픽명 주의**: 위 5·6번의 토픽·필드명은 ROS 2 기준(`/ctrl_cmd_0`, `longl_cmd_type`, `velocity`)으로 적었다. v0.6까지 §3.4에 남아 있던 ROS 1 명칭(`/ctrl_cmd`, `/Ego_topic`, `longlCmdType`, `speed`)과 다르므로, **1주 화요일 실측으로 실제 명칭을 확정한 뒤 §3.4를 동결한다.**

#### (6-1) 구조 검증 게이트 G-A ~ G-E — 1주차

v0.7의 세 가지 설계 결정(§3.10-(1) Ego #2 제어, §2.2.1 전송 계층 이원화, §2.2 PC-C 분리)은 아래 게이트로 검증한다. 위 스모크 테스트가 "통신이 되는가"를 보는 것이라면, 게이트는 "이 구조가 성립하는가"를 본다.

| ID | 검증 내용 | 합격 기준 | 실패 시 |
|---|---|---|---|
| **G-A** | 한 Ego에 ROS 2 네트워크와 UDP 네트워크를 동시 바인딩할 수 있는가 (`Network Settings > Ego Network`에 항목 2개 등록) | Ego 상태 수신과 UDP `TrajectoryTrackingCmd` 추종이 동시에 동작 | **Plan B** — 전부 UDP로 받고 UDP 클라이언트를 `morai_io` 안에 넣어 내부 토픽으로 재발행. **그 위의 노드 그래프는 그대로다** |
| **G-B** | Multi-Ego에서 ROS 2 토픽이 Ego별로 분리되는가 (`/ctrl_cmd_0`의 인덱스 접미사) | Ego별 status · cmd 토픽이 독립 존재 | 이상주행 차량을 Ego로 쓸 수 없음 → §3.10-(1)의 Ghost 리스크 3종 부활 |
| **G-C** | 3-way DDS 가시성 | 3대에서 `ros2 topic list` 상호 조회 가능 | §2.4-(8) 유니캐스트 피어 고정 → 그래도 안 되면 Ubuntu 네이티브 부팅 |
| **G-D** | 시계 동기 | PC-A·B·C 오차 < 1 ms | 탐지 지연(§7.2) 측정 불가 → 지표에서 제외하거나 단일 머신 측정으로 축소 |
| **G-E** | TrajectoryTracking 추종 해상도 | `drift_sigma 0.15 m` · 진폭 0.6 m 수준의 미세 사행이 실측 궤적에 재현됨 | 사행 진폭을 키우거나 `severity` 정의를 재조정 |

> **G-A가 실패해도 이 구조는 살아 있다.** 추상화 지점을 `morai_io`로 잡았기 때문에 Plan B에서도 그 위의 ROS 2 그래프는 A·B 프로파일 양쪽 모두 동일하게 유지된다. 잃는 것은 ROS 2 네이티브의 편의뿐이다.

#### (7) 전환 비용 격리 — `morai_io` 어댑터 (책임 확대)

리스크가 감소했어도 어댑터 계층은 유지한다. 버전 전환 대비뿐 아니라 **단위 정규화 책임**(§3.4 주의: m/s vs km/h, rad vs deg)만으로도 존재 가치가 충분하다. v0.7에서 여기에 **전송 전환** 책임이 추가된다.

```
[MORAI SIM 26.R1.H3] ──(ROS 2 native)──▶ ┌───────────────────┐ ──▶ §3.4 내부 토픽
                                         │ eagleeye_morai_io │
[MORAI SIM 26.R1.H3] ◀─(ROS 2 / UDP)──── └───────────────────┘ ◀── §3.4 내부 지령
                                                   ▲
                              단위 정규화 · 버전 전환 · 전송 전환 지점
```

| # | 책임 | 내용 |
|---|---|---|
| 1 | **단위 정규화** | Ego 상태의 velocity(m/s)와 Object 상태의 velocity(km/h), `CtrlCmd.steer`(rad)와 Ego 상태 조향각(deg)을 상위로 올릴 때 전부 SI(m/s, rad)로 통일한다 |
| 2 | **버전 전환** | 시뮬레이터 빌드나 메시지 패키지가 바뀌었을 때 수정되는 유일한 지점 |
| 3 | **전송 전환** | ROS 2 native와 UDP 중 어느 쪽으로 내보낼지 결정한다(§2.2.1). 상위 노드는 이를 모른다 |

- 상위 노드는 §3.4 (3)의 **내부 토픽만 구독·발행**하며 `morai_msgs` / `morai_ros2_msgs`를 직접 import하지 않는다. 이 두 패키지를 import하는 ROS 패키지는 `eagleeye_morai_io` 하나뿐이다.
- 예외는 §2.2.1-(b)의 **표준 타입 센서 토픽**뿐이다. `sensor_msgs`는 `morai_msgs`가 아니므로 PC-C가 직접 구독해도 이 제약을 깨지 않는다.

#### (8) 3대 멀티머신 환경 설정

**a. ROS 2 / DDS (3대 공통)**

```bash
export ROS_DOMAIN_ID=205
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp     # 3대 모두 동일해야 한다
export CYCLONEDDS_URI=file:///etc/cyclonedds.xml
```

스위치가 멀티캐스트를 막으면 디스커버리가 실패한다. **유니캐스트 피어를 명시해 고정하는 편이 안전하다.**

```xml
<!-- /etc/cyclonedds.xml -->
<CycloneDDS><Domain>
  <Discovery>
    <Peers>
      <Peer address="192.168.0.11"/>  <!-- PC-A -->
      <Peer address="192.168.0.12"/>  <!-- PC-B -->
      <Peer address="192.168.0.13"/>  <!-- PC-C -->
    </Peers>
  </Discovery>
  <Internal><MinimumSocketReceiveBufferSize>8MB</MinimumSocketReceiveBufferSize></Internal>
</Domain></CycloneDDS>
```

**b. 대용량 토픽 수신 버퍼**

영상이 DDS로 머신을 건널 때 커널 수신 버퍼가 기본값이면 **프레임이 조용히 드롭된다.**

```bash
sudo sysctl -w net.core.rmem_max=8388608
sudo sysctl -w net.core.rmem_default=8388608
```

**c. 시계 동기 — 3대 구성에서 새로 생긴 요구사항**

MORAI는 `/clock`을 발행하지 않으므로 `use_sim_time`을 쓸 수 없다. 머신이 3대가 되는 순간 **PC-B와 PC-C의 클럭 오차가 §7.2 탐지 지연 측정값을 그대로 오염시킨다.**

```bash
# PC-B를 로컬 NTP 서버로, PC-A·PC-C를 클라이언트로
sudo apt install chrony
```

목표 오차 **< 1 ms**(게이트 G-D). `chronyc tracking`으로 확인한다.

**d. WSL2**

WSL2는 기본 네트워크 모드에서 외부 PC가 내부 노드를 발견하지 못한다. Windows 11이면 `.wslconfig`에 `networkingMode=mirrored`를 적용하고, 안 되면 **Ubuntu 네이티브 부팅으로 구성한다.** 이것이 안 되면 §2.2의 3대 분리 구조 자체가 성립하지 않는다(R12-1).

#### (9) 출처

- MORAI SIM: Drive 26.R1.0 릴리스 노트 (ROS2 Native 지원 추가, 차선 경계 인터페이스, 예제 코드)
  https://help-morai-sim.scrollhelp.site/ko/morai-sim-drive/26.R1/morai-sim-drive-26-r1-0
- MORAI SIM: Drive 26.R1.H1 릴리스 노트 (Ego Ctrl cmd 토픽명 오류 수정, ROS2 LiDAR 연결 수정)
  https://help-morai-sim.scrollhelp.site/ko/morai-sim-drive/26.R1/morai-sim-drive-26-r1-h1
- MORAI SIM: Drive 26.R1 매뉴얼 (최신 공식 매뉴얼)
  https://help-morai-sim.scrollhelp.site/ko/morai-sim-drive/26.R1/
- MORAI-ROS2_morai_msgs (공식 ROS 2 메시지, 릴리스 26.R1)
  https://github.com/MORAI-Autonomous/MORAI-ROS2_morai_msgs
- ROS 통신 메시지 프로토콜 24.R2 (CtrlCmd·Ghost·ObjectStatus 필드 상세 — 26.R1 기준 재확인 필요)
  https://help-morai-sim.scrollhelp.site/ko/morai-sim-drive/24.R2/ros-2
- ROS2 Data Sync Example / Developer Setup for ROS2 (24.R2 이하 브리지 방식 — 참고용)
  https://morai-sim-drive-user-manual-en-24-r2.scrollhelp.site/morai-sim-drive-user-manual-en-24.r2/Working-version/ros2-data-sync-example
- MORAI SIM 26.R1 통신 프로토콜 — UDP `TrajectoryTrackingCmd` 패킷 정의, ROS ↔ ROS 2 지원 차이 요약(Ground Vehicle Ctrl / NPC Ghost / Replay Info는 ROS 2 문서에 없음)

---

**관련 문서** — [2.3 기술 스택](02-아키텍처.md) · [3.4 ICD](06-토픽인터페이스ICD.md) · [9. 리스크](19-리스크.md)

> EagleEye 시스템 명세서 v0.7 · [문서 인덱스](README.md)

### 3.3 ROS 패키지 구조

```
eagleeye_ws/
└── src/
    ├── eagleeye_msgs/          # 커스텀 메시지 7종 (양 팀 공용, 최우선 확정)
    │   └── msg/
    │       ├── LaneInfo.msg
    │       ├── TrackedObject.msg
    │       ├── TrackedObjectArray.msg
    │       ├── AnomalyScore.msg
    │       ├── FollowTarget.msg
    │       ├── PatrolState.msg
    │       └── SuspectEvent.msg
    ├── eagleeye_morai_io/      # ★ 전송 경계. 단위 정규화 · 버전 전환 · 전송 전환 (§2.4-(7))
    ├── eagleeye_perception/    # 인지 노드            (PC-C)
    ├── eagleeye_anomaly/       # AI 추론 노드         (PC-C, AI팀 소유)
    ├── eagleeye_decision/      # 판단 노드 (상태머신 + 위험도)
    ├── eagleeye_control/       # 제어 노드 (Pure Pursuit · 갭 제어)
    ├── eagleeye_comm/          # 관제 연동 노드
    ├── eagleeye_scenario/      # 이상주행 궤적 생성 및 송신 (§3.10)
    │   ├── eagleeye_scenario/
    │   │   ├── drunk_model.py        # [1] 거동 모델 — 외부 의존성 없는 순수 Python
    │   │   ├── trajectory.py         # [2] 좌표 생성기 — t → (x, y, yaw, v)
    │   │   └── trajectory_sender.py  # [3] 발행 계층 — UDP 송신을 감싼 ROS 2 노드
    │   └── config/
    │       ├── SC-00.yaml ~ SC-06.yaml
    ├── eagleeye_dataset/       # ★ v0.7 신설. A(데이터셋) 프로파일 전용
    │   ├── gt_adapter.py           # Ego 상태 실측 → 참값 JSONL (§3.10-(4))
    │   ├── rule_detector.py        # 규칙 기반 탐지 L0–L2
    │   └── dataset_writer.py       # 로컬 1차 저장 · manifest
    └── eagleeye_bringup/       # launch, param yaml, 순찰 경로 waypoint
```

**v0.6 대비 변경점**

| 항목 | v0.6 | v0.7 |
|---|---|---|
| `eagleeye_scenario/udp_sender.py` | 1~2주차 임시 발행 계층 | `trajectory_sender.py`로 통합 (임시가 아니라 최종형) |
| `eagleeye_scenario/ghost_npc_node.py` | 3주차 승격 대상 | **삭제.** Ghost NPC 폐기(§3.10-(1)) |
| `eagleeye_scenario/label_writer.py` | 생성 시점에 정답 라벨 출력 | **삭제.** 참값은 `eagleeye_dataset/gt_adapter.py`가 실측에서 재계산(§3.10-(4)) |
| `eagleeye_dataset/` | 없음 | 신설 — A 프로파일 전용 산출물 |
| `eagleeye_morai_io/` | §2.4-(7)에 개념만 존재 | 정식 패키지. 전송 전환 책임 추가 |

**소유권**: `eagleeye_msgs`는 공동 소유이며 변경 시 양 팀 리뷰 필수. `eagleeye_anomaly`는 AI팀 단독 소유. `eagleeye_scenario`와 `eagleeye_dataset`은 1~2주차 AI팀, 3주차 이후 시뮬 B로 이관.

#### (1) 실행 환경에 대한 오해 방지 (중요)

노드가 늘어난다고 해서 별도의 VM이나 워크스페이스가 필요한 것이 **아니다.** 워크스페이스는 `eagleeye_ws` 하나이며, 세 대의 PC는 **같은 워크스페이스를 빌드해 각자 담당 노드만 띄운다.**

- 순찰차와 이상주행 차량은 **별개의 컴퓨터가 아니라 같은 시뮬레이터 안의 가상 객체**다. 이를 조종하는 외부 스택이 둘일 이유가 없다.
- 두 차량의 지령은 `morai_io`의 서로 다른 egress(순찰차 = ROS 2 `ctrl_cmd_0`, 이상주행 차량 = UDP `TrajectoryTrackingCmd`)로 나가므로 같은 프로세스 공간에서도 간섭하지 않는다.
- §2.2에서 PC를 3대로 나눈 이유는 **노드 구조가 아니라 GPU VRAM 8GB 제약** 때문이다. `trajectory_sender`는 좌표 계산만 하므로 GPU를 쓰지 않으며 PC-B에 배치한다. GPU가 필요한 `perception`·`anomaly`만 PC-C로 나간다.

#### (2) 실행 프로파일 — 조건 분기가 아니라 launch 조합

A(데이터셋 생성)와 B(순찰 시연)를 따로 개발하지 않는다. **하나의 ROS 2 그래프**를 두고, 켜고 끄는 단위는 노드, 조합하는 단위는 launch 파일이다. 코드에 `if scenario == "A"` 분기를 두지 않는다.

| 파일 | 머신 | 내용 |
|---|---|---|
| `common.launch.py` | PC-B | `morai_io` · `trajectory_sender` |
| `perception.launch.py` | PC-C | `perception` (+ B 프로파일에서 `anomaly`) |
| `patrol.launch.py` | PC-B | `decision` · `control` · `comm` |
| `dataset.launch.py` | PC-B | `gt_adapter` · `rule_detector` · `dataset_writer` |

`common`은 항상 뜬다. 여기에 `patrol` 또는 `dataset`을 얹는다.

```bash
# B · 순찰 시연
PC-C $ ros2 launch eagleeye_bringup perception.launch.py profile:=patrol
PC-B $ ros2 launch eagleeye_bringup common.launch.py
PC-B $ ros2 launch eagleeye_bringup patrol.launch.py

# A · 데이터셋 생성 (runner가 자동 수행 — §7.3)
PC-C $ ros2 launch eagleeye_bringup perception.launch.py profile:=dataset
PC-B $ ros2 launch eagleeye_bringup common.launch.py
PC-B $ ros2 launch eagleeye_bringup dataset.launch.py
```

**프로파일별 활성 노드**

| 노드 | 머신 | 공통 | A · 데이터셋 | B · 순찰 |
|---|---|:---:|:---:|:---:|
| `morai_io` | PC-B | ● | ● | ● |
| `trajectory_sender` | PC-B | ● | ● | ● |
| `perception` | PC-C | ● | ● | ● |
| `anomaly` | PC-C | | | ● |
| `decision` · `control` | PC-B | | | ● |
| `comm` | PC-B | | | ● |
| `gt_adapter` | PC-B | | ● | |
| `rule_detector` | PC-B | | ● | |
| `dataset_writer` | PC-B | | ● | |
| `runner` (ROS 그래프 밖) | PC-B | | ● | |

> `perception`이 A 프로파일에서도 도는 이유는 **인지 정확도 평가**를 위해서다. 참값(`gt_adapter`)과 인지 출력(`/perception/tracks`)을 같은 run에서 나란히 기록해야 §7.2의 탐지율·오탐률을 계산할 수 있다.

---

**관련 문서** — [2.2 물리 배치](02-아키텍처.md) · [3.4 ICD](06-토픽인터페이스ICD.md) · [3.10 이상주행 시나리오](10-NPC시나리오.md) · [7.3 데이터셋 배치 실행](17-테스트계획.md)

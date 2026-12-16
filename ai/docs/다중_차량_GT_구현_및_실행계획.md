# 다중 차량 GT 구현 및 실행 계획

## 현재 코드와 이번 범위

기존 `collect_suspect.py`와 센서 수집기는 수정하지 않는다. 별도 `tools/morai-grpc-tester/scenarios/multi_vehicle_gt.py`가 실행 중인 MORAI 세션에 붙어 여러 차량을 생성하고 평가 전용 GT를 저장한다.

확인한 코드상 `disturb_lab.py`는 단일 Ego의 경로 주행·교란·위치 재설정을 담당한다. `app.py`는 범용 gRPC 호출 패널이다. 기존 `validate_lidar_association.py`, `validate_vehicle_state.py`, `export_scenario_input.py`에는 여러 track 처리 및 다중 객체 GT 입력 경로가 있다. 따라서 매핑 코드가 전혀 없는 상태는 아니며, 이번에 채우는 부분은 다중 차량 생성과 객체별 GT 확보다.

이번 구현은 다음을 제공한다.

- 설정에 지정한 기존 차량 관측 또는 여러 차량의 `SpawnVehicle` 호출.
- 한 프레임당 `GetAllActorsState` 한 번으로 Ego와 모든 대상의 상태 확보.
- actor ID와 고정 `gt_object_id`를 명시적으로 연결. 응답 배열 순서와 무관하게 ID 유지.
- 표준 `gt_objects.csv`, `ego_gt.csv`, 원본 `actors.jsonl`, 소실 `events.jsonl` 저장.
- 개별 차량 소실 횟수, 실제 수집 Hz, 주기 초과 횟수, 파일 checksum, 실패·중단 상태 기록.
- 종료 시 이 도구가 생성한 차량만 개별 제거. 기존 차량 삭제나 시뮬레이션 종료 호출 없음.
- `run_multi_vehicle_sidecar.py`가 관제 패널의 새 `RUNNING` run을 감지해 센서 run ID와
  GT run ID를 묶고, 종료 후 원본을 수정하지 않은 채 품질 검사를 실행한다.
- `validate_multi_vehicle_run.py`가 Camera·3D LiDAR·GPS·IMU·객체 GT의 실제 교집합을
  계산한다. 각 스트림 길이가 따로 15초인지만 보지 않는다.

현재 K-City용 attach 템플릿은 다음 네 개다. 패널이 만든 actor ID 규칙인 `1`(SUSPECT),
`npc_1`부터 `npc_4`를 사용한다.

- `multi_gt_kcity_2_stationary.attach.json`: 정지 NPC 2대
- `multi_gt_kcity_2_moving.attach.json`: SUSPECT와 주행 NPC 1대
- `multi_gt_kcity_3_moving.attach.json`: SUSPECT와 주행 NPC 2대
- `multi_gt_kcity_5_moving.attach.json`: SUSPECT와 주행 NPC 4대

## 실행 방식

패널과 같은 `client_key` 및 그 키에서 조회한 실제 Ego/차량 ID를 사용한다. `disturb_lab.py` 기본 키는 `disturblab`, Ego는 `0`이지만 실제 실행 옵션을 우선한다. 다른 키로 조회하면 Ego ID가 달라질 수 있다.

설정 예시는 `scenarios/routes/multi_gt_attach.example.json`(기존 5대)과 `multi_gt_spawn.example.json`(신규 2대)이다. 복사하여 차량 ID·모델·map·split·run ID·위치를 실제 세션에 맞춘다. 스폰 예시 좌표는 배치 템플릿이며 현재 도로·고도·충돌 여부를 검증한 배치가 아니다. 같은 actor ID가 이미 있으면 덮어쓰지 않고 실행을 거부한다.

`spawn`이 없는 항목은 기존 차량을 관측한다. `mode: stationary`는 정지 차량을 생성한다. `mode: npc`는 MORAI 내장 AI 차량을 생성하며 `speed_kph`는 SpawnVehicle 초기 속도다. NPC의 이후 속도·경로를 이 도구가 보장하지 않는다. 정확한 추월·차로 변경·가림 재현은 외부 주행 제어와 장면 확인이 필요하다. 수집 도중 같은 actor ID를 삭제 후 재사용하지 않는다.

아래 명령은 저장소 루트에서 실행한다. 실접속은 기존 gRPC 도구의 `requirements.txt`가 설치된 Python을 사용한다. `--dry-run` 및 단위 테스트는 표준 라이브러리만 사용한다.

```powershell
python tools/morai-grpc-tester/scenarios/multi_vehicle_gt.py --config tools/morai-grpc-tester/scenarios/routes/multi_gt_spawn.example.json --client-key disturblab --out ai/datasets/multi-spawn-smoke-01/target_gt --dry-run

# 실제 배치를 수정한 설정 파일로 실행한다.
python tools/morai-grpc-tester/scenarios/multi_vehicle_gt.py --config tools/morai-grpc-tester/scenarios/routes/multi_gt_spawn.example.json --client-key disturblab --out ai/datasets/multi-spawn-smoke-01/target_gt --duration 60 --hz 5

python -m unittest discover -s tools/morai-grpc-tester/scenarios -p test_multi_vehicle_gt.py -v
```

`--out` 디렉터리가 이미 있으면 실행을 거부한다. `--keep-spawned`를 명시한 경우 추가 차량을 남긴다. 부분 생성 실패에서도 성공 응답을 받은 차량만 정리하고, 제거 실패는 메타데이터에 남긴다. Spawn RPC 응답 유실 시 서버가 생성했는지는 확인할 수 없으므로 패널에서 해당 ID를 조회한다.

기존 센서 수집 프로세스를 함께 실행한다. 이 도구는 UDP 포트를 추가로 점유하지 않고 센서 설정을 바꾸지 않는다. Camera·3D LiDAR·GPS·IMU와 GT의 공통 수집 구간이 15초 이상인지 별도로 검증한다. `gt_complete`는 GT 완전성만 뜻하며 센서 수집·정량 평가의 완료를 뜻하지 않는다.

### 관제 패널과 동시에 실행

관제 패널에서 맵을 `R_KR_PG_K-City`, 센서 캡처를 `켬`으로 둔다. 템플릿에 맞춰
정지 또는 주행 NPC 수를 먼저 배치한다. sidecar는 패널과 같은 `client_key`인
`eagleeye-scenario`를 쓴다. 다른 키를 쓰면 actor ID가 달라질 수 있다.

WSL에서 아래 명령을 **먼저** 실행한다. 이 명령은 새 run을 기다리므로 실행 후 패널에서
`시작`을 누른다. `--duration 20`은 시작·종료 경계 손실을 고려한 최소 운용값이다.

```bash
cd /mnt/c/Users/SSAFY/Desktop/특화프로젝트/S15P21A205
python tools/morai-grpc-tester/scenarios/run_multi_vehicle_sidecar.py \
  --template tools/morai-grpc-tester/scenarios/routes/multi_gt_kcity_2_stationary.attach.json \
  --client-key eagleeye-scenario \
  --target auto \
  --duration 20 \
  --hz 5
```

패널의 예상 주행 시간은 25초 이상으로 잡는다. GT를 20초 요청해도 차량이 먼저 정리되면
`actor_missing`으로 실패하며, 시작·종료 경계를 제외한 공통 구간이 15초보다 짧으면 품질
검사에서 실패한다.

출력은 `ai/datasets/multi_vehicle/<센서-run-id>/` 아래에 저장한다. `resolved_config.json`,
`target_gt/`, `quality_report.json`이 생긴다. 센서 원본은 `ros2/runs`에 그대로 남는다.
품질 검사는 다음을 모두 통과해야 한다.

- 네 센서가 실제 패킷을 받았고 길이 접두 파일이 끝까지 파싱된다.
- 센서별 수신 timestamp와 객체별 GT timestamp가 역행하지 않는다.
- 모든 GT 프레임에 설정한 대상 차량이 한 번씩 존재한다.
- actor 소실과 GT 정리 오류가 없다.
- 센서 run과 GT의 map, run ID가 일치한다.
- Camera·LiDAR·GPS·IMU·GT 공통 구간이 15초 이상이다.
- GT 생성 당시 checksum과 현재 파일 checksum이 같다.

검증만 다시 실행할 때는 다음 명령을 쓴다.

```bash
python ai/scripts/validate_multi_vehicle_run.py \
  ros2/runs/<batch>/<sensor-run-id> \
  ai/datasets/multi_vehicle/<sensor-run-id>/target_gt \
  --minimum-common-seconds 15 \
  --output ai/datasets/multi_vehicle/<sensor-run-id>/quality_report.json
```

## GT 계약

`timestamp_ns,gt_object_id,relative_x,relative_y,position_x,position_y,velocity_x,velocity_y,heading_rad`가 기존 exporter의 입력 열이다. 크기는 `bbox_length,bbox_width,bbox_height`로 추가한다. 크기 누락은 빈 값이다. map 위치는 m, 속도는 m/s, heading은 rad이며 상대 x는 전방, y는 좌측이다. MORAI의 `global_velocity` km/h를 3.6으로 나눈다. map 속도를 local velocity로 대체하지 않는다.

상태 조회 전후 `GetTimestamp`의 중간 시각을 대표 timestamp로 쓰고 두 경계와 호스트 시각을 원본 JSONL에 보존한다. 이는 원자적인 센서 획득 시각이 아니다. 실제 빌드의 epoch microsecond 규약과 센서 시계 정합을 실측해야 한다. 정지·역행한 시계는 실패 처리한다.

카메라에서 가려졌어도 Actor 상태가 있으면 GT를 계속 저장한다. Actor 소실은 가림과 다르며 `actor_missing`으로 기록하고 run을 `incomplete` 처리한다. 가림/재등장·추월 시작/종료 이벤트와 visibility 판정은 영상·기하 기반 후처리로 별도 주석화한다. 원본에는 Ego yaw rate·차량 크기 등 응답 전체가 남는다.

## 수집에서 평가까지

1. 정지 차량 2대 smoke로 생성·조회·삭제와 센서/GT 시각을 확인한다.
2. 주행 차량 2대 → 3대 → 5대로 확대해 실제 5 Hz와 누락을 확인한다.
3. 직선·곡선·가감속, 다중 차량, 가림·재등장, 차로 변경·추월, 반대차로를 별도 run으로 수집한다. 기존 단일 차량 수집은 그대로 진행한다.
4. 기존 매핑 파이프라인에서 association·vehicle state·처리 지연 파일을 생성한다. 센서 원본 형식과 해당 replay adapter 입력 형식이 일치하는지 먼저 확인한다. `.mraw`와 `collect_suspect`의 길이 접두 `.bin`을 이름만 바꾸어 사용하지 않는다.
5. `export_scenario_input.py --ground-truth <run>/target_gt/gt_objects.csv`와 명시적 `--gt-track-map FUSION_ID=GT_ID`로 회귀 입력을 만든다. 연결 관계는 실제 영상과 GT로 검증하고, 가림 후 변경된 Fusion ID도 같은 GT에 연결해 ID switch를 숨기지 않는다.
6. 실제 수집·품질 확인 후 Story 182 run manifest에 등록한다. 기존 example manifest를 실측 데이터처럼 등록하지 않는다.
7. 위치·속도·방향 오차, ID switch, 매핑률, 처리 지연을 평가한다. 현행 gate 설정을 사용하고 독립 데이터 실패를 확인했을 때만 알고리즘/설정을 수정하고 버전을 올린다.

exporter 호출 형식:

```text
python ai/scripts/export_scenario_input.py <sample_dir> --scenario-id MAP-MULTI-01 --associations <associations.csv> --states <vehicle_states.csv> --ground-truth <run>/target_gt/gt_objects.csv --gt-track-map 101=vehicle-a --gt-track-map 102=vehicle-b --performance <processing_performance.json> --output <scenario_input.json>
```

실제 101/102는 예시다. run manifest에는 수집 commit, MORAI build, map/센서 설정, seed 또는 미설정 사유, calibration 버전, split, 데이터 checksum, 충돌·수동 개입 여부를 채운다. 미확인 정보를 추정해서 쓰지 않는다.

## 검증과 남은 실측

오프라인 테스트는 좌표 회전·속도 단위·bbox 축, 5대 동시 저장, 응답 순서와 무관한 ID, 소실 후 재등장, 시계 역행 거부, 중복 ID 거부, 부분 생성 실패 정리, run 덮어쓰기 방지와 실제 exporter 호환성을 확인한다.

실제 MORAI 차량 생성, NPC 동작, 센서 동시 수신, 가림·추월 재현과 실시간 5 Hz 성능은 아직 검증하지 않았다. 따라서 이번 구현만으로 MAP-MULTI-01 또는 가림·추월 평가 통과를 주장하지 않는다.

2026-09-21 확인 시 관제 패널 `8820`의 `scenario_node`는 남아 있었지만 MORAI gRPC
`7789`는 Windows localhost, WSL localhost, WSL의 Windows-host 후보에서 모두 닫혀 있었다.
따라서 템플릿·자동 sidecar·품질 검사는 완료했지만 실제 첫 2대 정지 run은 MORAI를 다시
실행한 뒤 수행해야 한다.

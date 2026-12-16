# morai_camera_tool.py

MORAI 카메라 UDP 스트림에서 차량을 **실시간 추적**하거나, 주·야간 학습용 이미지를 **선별 수집**하는 도구.

- 관련 Story: `S15P21A205-37` — [AI][PRE] 주·야간 전방 카메라 데이터셋 수집 및 YOLO 검출률 측정
- 요구 패키지: `ultralytics`, `opencv-python`, `numpy` — 지연 import이므로 없으면 설치 안내 후 종료 코드 `2`
- `capture`의 전역 핫키는 **Windows 전용** (`ctypes` + Virtual Key)

```
morai_camera_tool.py {yolo|capture} [options]
```

| 서브커맨드 | 역할 |
|---|---|
| `yolo` | YOLO 차량 검출 + BoT-SORT 추적을 라이브로 실행 |
| `capture` | 주/야간 조건별로 원본 JPEG과 검출 메타데이터를 선별 수집 |

---

## 카메라 패킷 조립

MORAI 카메라(24.R2)는 JPEG 한 장을 여러 UDP 청크로 쪼개 보냅니다.

```
MOR(3) + timestamp(8) + index(4) + size(4) + JPEG chunk + tail(2)
```

`HEADER_SIZE = 19`, `TAIL_SIZE = 2`. `FrameAssembler`가 `index`와 마지막 청크 플래그를 보고 청크를 모아 JPEG 한 장으로 복원합니다. 청크가 유실되면 그 프레임은 버려집니다.

검출 대상은 **COCO class 2 (`car`) 하나**로 고정돼 있습니다 (`CAR_CLASS_IDS = [2]`). 버스·트럭을 포함하려면 코드를 고쳐야 합니다.

---

## yolo — 라이브 검출·추적

MORAI를 띄운 상태에서 실행하면 OpenCV 창에 bbox와 track ID, 이동 궤적이 표시됩니다.

```powershell
.\.venv\Scripts\python.exe .\tools\morai-camera-tester\morai_camera_tool.py yolo --port 9092 --device 0
```

| 옵션 | 기본값 | 설명 |
|---|---|---|
| `--host` | `0.0.0.0` | 로컬 bind 주소 |
| `--port` | `9090` | MORAI 목적지 포트 (카메라는 보통 `9092`) |
| `--model` | `yolo11s.pt` | Ultralytics 모델 경로/이름 |
| `--tracker` | `ai/configs/botsort_vehicle_reid.yaml` | 추적기 설정 |
| `--conf` | `0.35` | 신뢰도 임계값 |
| `--imgsz` | `640` | 추론 입력 크기 |
| `--device` | (자동) | `cpu`, `0`, `cuda:0` |
| `--max-frames` | `0` | N 프레임 후 종료, `0`이면 무한 |
| `--no-display` | off | OpenCV 창을 열지 않음 |
| `--save-first` | — | 첫 주석 프레임을 이미지로 저장 |
| `--csv` | `ai/runs/morai_tracks.csv` | 프레임별 추적 결과 |
| `--trail-length` | `30` | track별로 유지할 궤적 점 개수 |

창에서 **Q 또는 ESC**로 종료합니다.

> `--port` 기본값이 `9090`이라 카메라를 볼 때는 `--port 9092`를 명시하는 편이 안전합니다.

**추적 CSV 컬럼 (17개)**

```
sim_time_s, wall_time_unix_s, frame_id, track_id, class_id, class_name, confidence,
x1, y1, x2, y2, center_x, center_y, width, height, image_width, image_height
```

`sim_time_s`는 MORAI 패킷 헤더의 타임스탬프, `wall_time_unix_s`는 호스트 수신 시각입니다. 두 값을 함께 남기므로 시뮬레이터 시간축과 실제 시간축을 나중에 맞출 수 있습니다.

---

## capture — 주·야간 데이터셋 수집

검출 결과를 보면서 쓸 만한 장면만 골라 **원본 JPEG을 무손실로** 저장합니다. 저장물은 두 종류입니다.

- `originals/` — MORAI가 보낸 JPEG 바이트 **그대로** (재인코딩 없음, 학습용)
- `previews/` — bbox를 그려 넣은 검토용 이미지

```powershell
# 수동 모드 — 전역 핫키 K로 저장, L로 종료
.\.venv\Scripts\python.exe .\tools\morai-camera-tester\morai_camera_tool.py capture `
    --condition day --count 10 --port 9092 --device 0

# 자동 모드 — 장면이 충분히 바뀔 때만 저장
.\.venv\Scripts\python.exe .\tools\morai-camera-tester\morai_camera_tool.py capture `
    --condition night --count 10 --port 9092 --device 0 `
    --auto --min-interval 3 --min-scene-change 8 --require-count-change
```

| 옵션 | 기본값 | 설명 |
|---|---|---|
| `--condition` | **필수** | `day` \| `night` |
| `--count` | `10` | 이 조건에서 모을 총 장수. `0`이면 종료 핫키/Ctrl+C까지 |
| `--min-cars` | `1` | 이 수 이상 검출돼야 저장 |
| `--model` | `yolo11n.pt` | 수집용은 경량 모델이 기본 |
| `--device` | `0` | GPU 0번이 기본 |
| `--conf` / `--imgsz` | `0.35` / `640` | 검출 파라미터 |
| `--capture-key` | `k` | 저장 전역 핫키 (수동 모드) |
| `--quit-key` | `l` | 종료 전역 핫키 |
| `--auto` | off | 자동 저장 모드 |
| `--min-interval` | `3.0` | 자동 저장 최소 간격(초) |
| `--min-scene-change` | `8.0` | 자동 저장 최소 장면 변화량 |
| `--require-count-change` | off | 자동 모드에서 차량 수가 직전과 달라야 저장 |
| `--no-display` | off | 미리보기 없음 — **`--auto`와만 함께 사용 가능** |
| `--resume` | off | 미완성 조건을 이어서 수집 |
| `--output-root` | `ai/datasets/camera` | 출력 루트 |
| `--host` / `--port` | `0.0.0.0` / `9092` | bind 대상 |

**전역 핫키란** — OpenCV 창이 포커스를 잃어도(MORAI 창을 조작하는 중에도) 동작하는 키입니다. MORAI로 차를 몰면서 좋은 장면에서 바로 저장하기 위한 설계입니다. Windows Virtual Key를 직접 폴링하므로, 다른 OS에서는 창 포커스 키 입력만 동작합니다.

**장면 변화량**은 프레임을 160×120 그레이스케일로 줄여 직전 저장 프레임과의 평균 절대차를 낸 값입니다. 정차 중 같은 그림이 반복 저장되는 것을 막습니다.

**출력 구조**

```
<output-root>/<condition>/
  originals/  day_001.jpg  day_002.jpg ...
  previews/   day_001_boxed.jpg ...
  (metadata CSV)
```

파일명은 `{condition}_{sequence:03d}.jpg`로 결정적이고, **이미 있는 번호는 덮어쓰지 않고 거부**합니다. `--resume`은 기존 번호를 스캔해 다음 번호부터 이어갑니다.

**메타데이터 CSV 컬럼 (12개)**

```
sequence, condition, original_path, preview_path, sim_time_s, wall_time_unix_s,
detected_car_count, confidences, boxes_xyxy, image_width, image_height, capture_mode
```

`capture_mode`는 `manual` 또는 `auto`. `confidences`와 `boxes_xyxy`는 리스트가 문자열로 직렬화돼 들어갑니다.

**종료 코드**: 목표 장수를 채우면 `0`, 못 채우고 끝나면 `1`. `--count 0`은 항상 `0`.

---

## 관련 파일

| 파일 | 설명 |
|---|---|
| `ai/configs/botsort_vehicle_reid.yaml` | BoT-SORT 추적기 설정 (기본 `--tracker`) |
| `ai/tests/test_morai_camera_capture.py` | `capture` 단위 테스트 |
| `ai/tests/test_morai_udp_yolo.py` | `yolo` 단위 테스트 |
| `ai/tests/test_morai_tool_cli.py` | 세 도구의 서브커맨드 계약 검사 |
| [`morai_sensor_tool.md`](../morai-sensor-tester/morai_sensor_tool.md) | UDP 점검·원시 녹화 |
| [`morai_fusion_tool.md`](../morai-fusion-tester/morai_fusion_tool.md) | 녹화물 융합·변환 |

`FrameAssembler`, `parse_camera_packet`, `decode_sim_time`은 `morai_fusion_tool.py`가 import해 재사용합니다. 이 파일이 없으면 융합 도구는 import 단계에서 실패합니다.

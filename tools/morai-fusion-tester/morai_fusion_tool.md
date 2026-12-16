# morai_fusion_tool.py

녹화된 MORAI 카메라·VLP-16 스트림을 **오프라인으로** 투영·결합·변환하는 도구.

- 관련 Story: `S15P21A205-38` — [AI][PRE] 카메라·LiDAR 융합 및 GT-센서 트랙 매칭 방식 설계·검증
- 라이브 수신 기능은 없습니다. `morai_sensor_tool.py record`로 만든 세션 폴더를 입력으로 씁니다

```
morai_fusion_tool.py {overlay|fuse|video} [options]
```

| 서브커맨드 | 역할 |
|---|---|
| `overlay` | VLP-16 점군을 카메라 프레임에 투영해 MP4로 저장 |
| `fuse` | 카메라 track과 투영된 LiDAR 점을 연결해 거리·상대좌표 산출 |
| `video` | `camera.mraw`를 MP4로 변환 |

---

## 의존성 주의

이 도구는 **모듈 최상단에서** 다음을 import합니다.

```python
import cv2
import numpy as np
from morai_camera_tool import FrameAssembler, decode_sim_time, parse_camera_packet
from morai_sensor_tool import read_raw_records
```

따라서 **세 도구가 같은 `tools/` 디렉터리에 함께 있어야** 하고, `opencv-python`·`numpy`는 지연 import가 아니므로 없으면 `--help`조차 실행되지 않습니다. `fuse`는 추가로 `ultralytics`가 필요합니다.

> 브랜치를 나눠 작업할 때 이 파일만 있는 상태로는 import가 실패합니다. `morai_sensor_tool.py`와 `morai_camera_tool.py`가 먼저 develop에 들어와 있어야 합니다.

---

## 좌표계와 캘리브레이션

MORAI 26.R1.H3 기본 센서 배치를 기본값으로 두었습니다. 단위는 미터, 각도는 도(degree)입니다.

| 옵션 | 기본값 | 의미 |
|---|---|---|
| `--camera-xyz` | `1.76 0.0 1.08` | 차량 기준 카메라 위치 |
| `--lidar-xyz` | `0.81 0.0 1.62` | 차량 기준 LiDAR 위치 |
| `--camera-rpy` | `0.0 0.0 0.0` | 카메라 roll/pitch/yaw |
| `--lidar-rpy` | `0.0 0.0 0.0` | LiDAR roll/pitch/yaw |
| `--horizontal-fov` | `90.0` | 카메라 수평 화각 (1~180 범위 검증) |

VLP-16의 16채널 수직각(`-15°`~`+15°`)은 코드에 상수로 박혀 있습니다. 패킷은 1206 B, 블록 12개 × 100 B, 블록 플래그 `0xFFEE`.

**시간 정렬**은 `.mraw`에 저장된 **호스트 수신 시각**(`receive_time_ns`)으로 합니다. 카메라 프레임 하나마다 `±--scan-window-ms` 안에 들어온 LiDAR 패킷을 모아 씁니다.

| 옵션 | 기본값 | 의미 |
|---|---|---|
| `--scan-window-ms` | `110.0` | 프레임 전후로 모을 LiDAR 시간 창 |
| `--min-range` / `--max-range` | `1.0` / `80.0` | 사용할 거리 범위 (m) |
| `--point-stride` | `2` | 점군 다운샘플 간격 |

> 도구 docstring이 명시하듯 이것은 **캘리브레이션·동기화 점검 도구이며, 아직 완성된 객체 매처가 아닙니다.** 외부 파라미터가 실제와 다르면 투영이 어긋나므로, `overlay`로 눈으로 맞춘 뒤 `fuse`를 돌리는 순서를 권합니다.

---

## overlay — 점군 투영 확인

캘리브레이션이 맞는지 눈으로 검증하는 단계입니다.

```powershell
.\.venv\Scripts\python.exe .\tools\morai-fusion-tester\morai_fusion_tool.py overlay `
    .\ai\datasets\raw\cam_lidar_test_01 --show
```

| 옵션 | 기본값 | 설명 |
|---|---|---|
| `session` | **필수** | `camera.mraw`와 `lidar3d.mraw`가 있는 폴더 |
| `--output` | `SESSION/lidar_overlay.mp4` | 출력 MP4 |
| `--show` | off | 쓰는 동안 화면에 표시 |
| `--point-radius` | `1` | 투영점 반지름(px) |

캘리브레이션·시간창 옵션은 위 표와 동일합니다.

---

## fuse — 카메라 track ↔ LiDAR 점 연결

YOLO로 차량을 검출·추적하고, 각 bbox 안에 투영된 LiDAR 점을 골라 **거리와 상대좌표**를 냅니다.

```powershell
.\.venv\Scripts\python.exe .\tools\morai-fusion-tester\morai_fusion_tool.py fuse `
    .\ai\datasets\raw\cam_lidar_3cars_01 --device 0 --imgsz 960
```

| 옵션 | 기본값 | 설명 |
|---|---|---|
| `session` | **필수** | 세션 폴더 |
| `--model` | `yolo11s.pt` | Ultralytics 모델 |
| `--tracker` | `ai/configs/botsort_vehicle_reid.yaml` | 추적기 설정 |
| `--conf` / `--imgsz` / `--device` | `0.35` / `640` / (자동) | 검출 파라미터 |
| `--output` | `SESSION/fused_tracks.mp4` | 시각화 MP4 |
| `--csv` | `SESSION/fused_tracks.csv` | 결과 CSV |
| `--show` | off | 진행 중 화면 표시 |

**점 선별 파라미터** — bbox 안 점을 그대로 쓰면 배경·노면이 섞이므로 걸러냅니다.

| 옵션 | 기본값 | 의미 |
|---|---|---|
| `--bbox-inset` | `0.06` | bbox 각 변에서 잘라내는 비율 (테두리 배경 제거) |
| `--min-object-height` / `--max-object-height` | `0.20` / `3.50` | 차량으로 볼 높이 범위 (m) |
| `--depth-gap` | `1.50` | 이 이상 깊이가 벌어지면 다른 물체로 분리 (m) |
| `--min-cluster-points` | `5` | 유효 클러스터 최소 점 개수 |

**결과 CSV 컬럼 (18개)**

```
sim_time_s, receive_time_ns, frame_id, track_id, yolo_confidence,
x1, y1, x2, y2, matched,
x_rel_m, y_rel_m, z_rel_m, range_m, lidar_points, range_std_m, association_confidence
```

| 컬럼 | 의미 |
|---|---|
| `matched` | LiDAR 점을 붙이는 데 성공했는지 |
| `x_rel_m` `y_rel_m` `z_rel_m` | 자차 기준 상대좌표 (m) |
| `range_m` | 거리 |
| `lidar_points` | 이 track에 사용된 점 개수 |
| `range_std_m` | 거리 표준편차 — 작을수록 단일 물체로 잘 잡힌 것 |
| `association_confidence` | 연결 신뢰도 |

`matched`가 거짓인 행은 카메라로는 잡혔지만 LiDAR 점이 부족했던 track입니다. 원거리·가림 상황에서 나옵니다. **`range_std_m`이 크고 `lidar_points`가 적은 행이 많으면** 캘리브레이션이나 `--scan-window-ms`를 다시 봐야 합니다.

---

## video — 녹화 카메라를 MP4로

```powershell
.\.venv\Scripts\python.exe .\tools\morai-fusion-tester\morai_fusion_tool.py video `
    .\ai\datasets\raw\cam_lidar_test_01\camera.mraw
```

| 옵션 | 기본값 | 설명 |
|---|---|---|
| `input` | **필수** | `camera.mraw` 파일 |
| `--output` | 입력 경로의 `.mp4` | 출력 MP4 |
| `--fps` | `0.0` | `0`이면 MORAI 타임스탬프에서 추정 |
| `--show` | off | 쓰는 동안 표시 |
| `--playback-speed` | `1.0` | `--show` 미리보기 속도 배수 |

FPS 추정은 프레임 간격의 **중앙값**을 쓰고 `1.0`~`60.0`으로 클램프합니다. 간격 샘플이 없으면 `10.0`으로 둡니다. 코덱은 `mp4v`.

**종료 코드**: 완전한 JPEG 프레임이 하나도 없으면 `1`, 인자 검증 실패는 `2`.

---

## 권장 순서

```
1. morai_sensor_tool.py probe     연결 확인
2. morai_sensor_tool.py record    세션 녹화
3. morai_fusion_tool.py video     녹화가 제대로 됐는지 눈으로 확인
4. morai_fusion_tool.py overlay   캘리브레이션 맞추기
5. morai_fusion_tool.py fuse      track별 거리·좌표 산출
```

---

## 관련 파일

| 파일 | 설명 |
|---|---|
| `ai/tests/test_morai_camera_lidar_fusion.py` | 이 도구의 단위 테스트 |
| `ai/tests/test_morai_tool_cli.py` | 세 도구의 서브커맨드 계약 검사 |
| [`morai_sensor_tool.md`](../morai-sensor-tester/morai_sensor_tool.md) | UDP 점검·원시 녹화 (`.mraw` 포맷 정의) |
| [`morai_camera_tool.md`](../morai-camera-tester/morai_camera_tool.md) | 라이브 추적·이미지 수집 (패킷 조립 정의) |
| `ai/docs/차량_센서_매핑_개발_계획.md` | GT–센서 트랙 매칭 설계 |
| `ai/docs/MORAI_26R1H3_센서_YOLO_실행_가이드.md` | 전체 실행 절차 |

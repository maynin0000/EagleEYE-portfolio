# MORAI 자율주행 암행순찰차 이상주행 AI 학습·탐지 정의

- 작성일: 2026-09-01
- 목적: 기존 프로젝트 논의와 설계 보고서를 종합하여 실제 AI 모델이 학습하고 탐지해야 할 대상, 입력, 라벨, 모델 및 평가 기준을 확정한다.
- 적용 범위: MORAI에서 운행하는 자율주행 암행순찰차가 외부 센서로 주변 차량의 이상주행을 탐지하는 시스템

---

## 1. 핵심 결론

본 시스템이 학습해야 하는 것은 운전자의 음주 여부가 아니라, 순찰차의 외부 센서로 관측할 수 있는 차량의 이상주행 행동 패턴이다.

```text
센서로 차량 검출·추적
        ↓
차량별 궤적과 차선 기준 특징 생성
        ↓
5종 이상행동 멀티라벨 탐지
        ↓
행동의 반복·지속·복합 발생 누적
        ↓
이상주행 의심 차량 판정
```

탐지 결과는 음주운전의 법적 판정이 아니라 추가 관찰과 대응이 필요한 이상주행 의심 차량을 선별하기 위한 보조정보로 사용한다.

---

## 2. 실제 학습·탐지 클래스

### 2.1 기본 클래스

| ID | 클래스 | 영문명 | 정의 |
|---|---|---|---|
| C0 | 정상주행 | `NORMAL` | C1~C5에 해당하지 않고 현재 도로·교통 상황에서 정상적인 궤적을 유지하는 상태 |
| C1 | 사행·좌우 반복주행 | `WEAVING` | 차선 중심 기준 횡방향 위치가 일정 시간 반복적으로 좌우 변화하는 행동 |
| C2 | 급격·근접 차로변경 | `RAPID_OR_CLOSE_LANE_CHANGE` | 빠른 횡이동으로 차로를 변경하거나 주변 차량과 충분한 간격 없이 차로를 변경하는 행동 |
| C3 | 반복적 속도변화 | `REPEATED_SPEED_CHANGE` | 일정 시간 동안 가속과 감속이 반복되는 행동 |
| C4 | 차선경계 침범·이탈 | `LANE_BOUNDARY_INCURSION` | 차량 외곽이 차선 경계를 넘었지만 정상적인 차로변경으로 완료되지 않은 행동 |
| C5 | 급감속 | `HARD_DECELERATION` | 짧은 시간에 차량 속도가 급격하게 감소한 행동 |

### 2.2 확장 후보 클래스

다음 행동은 MVP 이후 확장 대상으로 둔다.

```text
C6 HARD_ACCELERATION          급가속
C7 ABRUPT_DIRECTION_CHANGE    급격한 방향전환
C8 UNSAFE_FOLLOWING           위험 추종주행
C9 WRONG_WAY                  역주행
C10 RED_LIGHT_VIOLATION       신호 위반
```

급격한 방향전환은 C1·C2·C4와 중복될 수 있으므로 독립 클래스 추가 전에 실제 데이터 분포와 혼동 행렬을 확인한다.

---

## 3. 멀티라벨 출력 구조

한 차량에서 사행주행, 차선침범 및 급감속이 동시에 발생할 수 있으므로 하나의 클래스만 선택하는 Softmax 다중분류보다 멀티라벨 구조가 적합하다.

모델은 다음 5개 점수를 동시에 출력한다.

```text
P(C1_WEAVING)
P(C2_RAPID_OR_CLOSE_LANE_CHANGE)
P(C3_REPEATED_SPEED_CHANGE)
P(C4_LANE_BOUNDARY_INCURSION)
P(C5_HARD_DECELERATION)
```

출력 예시는 다음과 같다.

```json
{
  "weaving": 0.91,
  "rapid_or_close_lane_change": 0.14,
  "repeated_speed_change": 0.72,
  "lane_boundary_incursion": 0.83,
  "hard_deceleration": 0.09
}
```

C0 정상주행은 별도 이상행동 확률로 학습하기보다 다음 조건으로 도출한다.

```text
C1~C5가 모두 클래스별 임계값 미만
+ 관측 품질 정상
+ 최소 정상 판정시간 충족
= C0 정상주행
```

정상 샘플의 학습 정답은 다음과 같다.

```text
NORMAL = [0, 0, 0, 0, 0]
```

복합 이상행동의 정답 예시는 다음과 같다.

```text
WEAVING + LANE_BOUNDARY_INCURSION = [1, 0, 0, 1, 0]
```

초기 손실함수는 `BCEWithLogitsLoss`를 사용하고, 클래스 불균형이 심하면 클래스 가중치 또는 멀티라벨 Focal Loss를 비교한다.

---

## 4. 외부 관측 기반 입력 원칙

대상 차량의 내부 제어 입력이 아니라 실제로 관측된 이동 결과만 사용한다.

### 4.1 최종 모델 입력에서 제외할 정보

```text
대상 차량의 조향각
대상 차량의 throttle 입력
대상 차량의 brake 입력
대상 차량의 엔진 RPM
대상 운전자의 생체정보 또는 BAC
시나리오에 설정된 이상행동 class ID
배포 환경에서 얻을 수 없는 Ground Truth 상태값
```

### 4.2 모델 입력으로 사용할 핵심 시계열 특징

| 특징 | 설명 |
|---|---|
| `longitudinal_speed` | 도로 진행 방향 속도 |
| `lateral_speed` | 도로 횡방향 속도 |
| `longitudinal_acceleration` | 종방향 가속도 |
| `lateral_acceleration` | 횡방향 가속도 |
| `longitudinal_jerk` | 종방향 가속도의 변화율 |
| `yaw_rate_estimated` | 궤적 또는 차량 heading으로 추정한 회전율 |
| `lane_center_offset` | 차선 중심과 차량 중심 사이의 횡방향 거리 |
| `lane_boundary_clearance` | 차량 외곽과 차선 경계 사이의 여유 거리 |
| `heading_error_to_lane` | 차량 진행 방향과 차선 접선 방향의 차이 |
| `observation_quality` | 검출·추적·가림 상태를 종합한 관측 품질 |

다음 항목은 모델 입력 또는 규칙 기반 윈도 통계량으로 추가할 수 있다.

```text
lateral_reversal_count
speed_variance
speed_coefficient_of_variation
out_of_lane_duration
lane_crossing_count
track_age
occlusion_ratio
missing_frame_mask
```

### 4.3 선택적 주변 차량 특징

주변 차량이 관측되는 경우 다음 특징을 추가한다.

```text
front_gap
rear_gap
relative_speed_front
relative_speed_rear
TTC 또는 2D-TTC
neighbor_available_mask
```

주변 차량이 관측되지 않았을 때 값을 0으로 위장하면 안 된다. `neighbor_available_mask`를 함께 입력하여 실제 0과 미관측 상태를 구분한다.

주변 차량 관계가 없으면 C2는 `급격한 차로변경`까지만 판단하고, `근접·위험 차로변경` 판단은 보류한다.

---

## 5. 좌표계 및 전처리

영상상의 바운딩박스 좌표를 그대로 이상행동 모델에 입력하면 순찰차의 회전, 도로 곡률 및 원근법에 의해 잘못된 횡이동이 생성될 수 있다.

좌표 변환은 다음 순서로 수행한다.

```text
sensor frame
→ ego/base_link frame
→ map/world frame
→ road Frenet frame (s, d)
```

- `s`: 도로 진행 방향 위치
- `d`: 차선 중심 기준 횡방향 위치

C1, C2, C4 탐지를 위해서는 차선 폴리라인 또는 도로 중심선과의 매칭이 필요하다.

### 5.1 차량 외곽과 차선 경계 계산

차선침범은 차량 중심점이 아니라 차량 외곽을 기준으로 계산한다.

```text
lane_boundary_clearance
= lane_width / 2
  - vehicle_width / 2
  - abs(lane_center_offset)
```

```text
lane_boundary_clearance < 0
→ 차량 외곽이 차선 경계를 넘음
```

### 5.2 파생값 계산 시 주의사항

- 속도에서 가속도, 가속도에서 jerk를 계산하기 전에 궤적을 평활화한다.
- 추적 ID가 변경된 직후에는 가속도와 jerk를 계산하지 않거나 판정을 보류한다.
- 누락 프레임은 보간 여부와 함께 mask로 기록한다.
- 너무 멀거나 심하게 가려진 차량은 품질 게이트에서 제외한다.

---

## 6. 행동별 데이터 생성과 판정 근거

### 6.1 C0 정상주행

정상 데이터에는 단순 직진뿐 아니라 다음 hard normal 시나리오를 포함한다.

```text
직선도로 차선 유지
곡선도로 차선 유지
안전한 차로변경
합류·분기 구간 주행
신호에 따른 정지
앞차에 대응한 안전한 감속
장애물 회피 후 복귀
순찰차 자체의 회전·차로변경
부분 가림 후 대상 차량 재추적
다양한 날씨·시간대·교통량
```

정상 데이터를 단순 직진으로만 구성하면 정상 차로변경과 곡선주행을 이상으로 오인할 수 있다.

### 6.2 C1 사행·좌우 반복주행

시나리오 변수는 다음과 같이 다양화한다.

```text
횡이동 진폭
횡이동 주기
좌우 방향 전환 횟수
주행속도
이상행동 지속시간
직선·곡선도로
차선침범 동반 여부
```

주요 특징은 다음과 같다.

```text
lane_center_offset 시계열
lateral_speed 부호 전환
누적 횡이동 거리
횡방향 반전 횟수
```

한 번의 정상 차로변경은 사행주행으로 라벨링하지 않는다.

### 6.3 C2 급격·근접 차로변경

시나리오와 특징은 다음과 같다.

```text
차로변경 소요시간
최대 횡속도
최대 횡가속도
차로 ID 변경
대상 차로 앞뒤 차량 간격
주변 차량 상대속도
TTC 또는 2D-TTC
```

안전한 차로변경을 정상 hard negative로 충분히 포함해야 한다.

### 6.4 C3 반복적 속도변화

시나리오와 특징은 다음과 같다.

```text
속도 변동 진폭
속도변화 주기
가속·감속 전환 횟수
속도 표준편차
속도 변동계수
행동 지속시간
```

C3과 C5는 다음 기준으로 구분한다.

```text
C3: 일정 구간에서 가속과 감속이 반복됨
C5: 짧은 구간에서 큰 감속이 한 번 발생함
```

### 6.5 C4 차선경계 침범·이탈

시나리오와 특징은 다음과 같다.

```text
차선 경계 침범 깊이
침범 지속시간
침범 횟수
원래 차로 복귀 여부
인접 차로 완전 진입 여부
```

행동은 다음과 같이 구분한다.

```text
인접 차로 중심까지 이동 → 차로변경
차선을 넘었다가 원래 차로로 복귀 → 차선침범
차선 밖에서 지속 주행 → 차선이탈
```

### 6.6 C5 급감속

시나리오와 특징은 다음과 같다.

```text
최소 종가속도
감속 지속시간
감속 전후 속도차
종방향 jerk
감속 당시의 앞차·신호·장애물 문맥
```

행동 모델은 먼저 급감속 발생 여부를 탐지한다. 이후 문맥 판단 로직이 신호, 장애물 또는 앞차 때문에 발생한 정상 대응인지 판단한다.

---

## 7. 세 가지 탐지 기법의 역할

| 구분 | 역할 | 행동 AI 학습 여부 |
|---|---|---:|
| 공통 전처리 | 차량 검출, 바운딩박스, 다중 객체 추적, ego motion 보정 | 검출·추적 모델은 학습 가능 |
| 기법 1 | 정상 궤적 임베딩과의 거리로 미학습 이상 탐지 | 필요 |
| 기법 2 | 차선 폴리라인, 차량 외곽, 이탈량 및 누적시간 기반 규칙 탐지 | 불필요 |
| 기법 3 | 외부 관측 궤적 시계열로 C1~C5 멀티라벨 분류 | 필요 |

바운딩박스는 기법 2 자체가 아니라 세 기법이 공통으로 사용하는 차량 검출·추적 결과다.

### 7.1 기법 2의 주요 탐지 대상

```text
C1 사행·좌우 반복주행
C2 급격한 차로변경
C4 차선경계 침범·이탈
```

C3과 C5를 기법 2에서도 탐지하려면 차선 규칙 외에 속도·가속도 이벤트 규칙을 추가해야 한다.

### 7.2 기법 3의 주요 탐지 대상

```text
C1 사행·좌우 반복주행
C2 급격·근접 차로변경
C3 반복적 속도변화
C4 차선경계 침범·이탈
C5 급감속
```

---

## 8. 최초 AI 모델 구성

처음부터 분류, 임베딩 및 미래예측을 하나의 복잡한 모델로 결합하지 않는다.

### 8.1 권장 비교 순서

```text
1. 규칙 기반 기법 2
2. XGBoost 또는 Random Forest baseline
3. TCN 멀티라벨 모델
4. GRU 비교 모델
5. 정상 임베딩·예측 잔차 모델
```

### 8.2 TCN 또는 GRU 입력·출력

```text
입력 윈도: 5초
샘플링: 10 Hz
프레임 수: 50
프레임당 특징: 8~12개
출력: C1~C5 멀티라벨 확률
```

초기 5초와 10 Hz는 확정값이 아니라 baseline이다. 3초·5초·8초 및 5Hz·10Hz·20Hz를 비교한다.

### 8.3 트리 기반 baseline 입력

XGBoost 또는 Random Forest에는 다음 윈도 통계량을 입력한다.

```text
평균
표준편차
최솟값
최댓값
속도 변동계수
lateral reversal count
차선 밖 체류시간
최소 lane boundary clearance
lane crossing count
최소 TTC
```

### 8.4 미학습 이상탐지

MVP 분류기가 안정화된 이후 정상 데이터만 학습하는 임베딩 또는 미래예측 모델을 추가한다.

```text
정상 궤적
→ Encoder 또는 Predictor
→ 정상 임베딩 거리 또는 미래예측 잔차
→ 학습하지 않은 이상행동 점수
```

최종 멀티헤드 결합은 각 단일 모델이 실제 검증 데이터에서 독립적인 성능 향상을 보인 이후 수행한다.

---

## 9. Ground Truth 사용 원칙

### 9.1 허용되는 사용

```text
대상 차량 GT ID와 sensor track ID 매칭
행동 클래스 정답 자동 생성
이상행동 시작·종료 시각 저장
센서 기반 궤적 오차 평가
Oracle 실험에서 행동 모델의 성능 상한 확인
```

### 9.2 최종 배포 모델 입력에서 금지되는 사용

```text
대상 차량 GT 위치·속도를 실제 센서값처럼 사용
대상 차량의 steering/throttle/brake 입력
시나리오의 행동 종류 명령
클래스 정보가 포함된 NPC 제어값
```

### 9.3 권장 실험 분리

```text
Oracle 실험
GT 궤적 → 행동 모델
목적: 행동 패턴 자체가 학습 가능한지 확인

Deployable 실험
센서 추정 궤적 → 행동 모델
목적: 실제 관측 오차를 포함한 최종 성능 확인
```

Oracle 성능은 최종 시스템 성능으로 보고하지 않는다.

---

## 10. 라벨 및 데이터 스키마

차량별 이벤트 라벨 예시는 다음과 같다.

```json
{
  "scenario_id": "scenario_014",
  "seed": 3821,
  "target_gt_id": 31,
  "sensor_track_id": 17,
  "event_start": 12.4,
  "event_end": 18.7,
  "labels": {
    "weaving": 1,
    "rapid_or_close_lane_change": 0,
    "repeated_speed_change": 0,
    "lane_boundary_incursion": 1,
    "hard_deceleration": 0
  },
  "severity": {
    "weaving_amplitude": 0.8,
    "lane_crossing_depth": 0.35
  }
}
```

윈도 라벨 생성 규칙은 전체 데이터에서 일관되게 적용한다.

가능한 기준은 다음 두 가지다.

1. 윈도와 이벤트 구간의 중첩 비율이 일정 값 이상이면 해당 라벨을 부여한다.
2. 윈도의 마지막 시점에 이벤트가 진행 중이면 해당 라벨을 부여한다.

온라인 탐지가 목적이라면 두 번째 기준이 탐지 시점과 더 직접적으로 연결된다. 어떤 기준을 선택하든 train, validation, test에 동일하게 적용한다.

---

## 11. 학습·검증·평가 분리

프레임 단위 무작위 분할은 금지한다. 같은 주행의 인접 프레임이 train과 test에 동시에 들어가면 데이터 누수가 발생한다.

```text
Train      : 특정 scenario_id와 random_seed 집합
Validation : 다른 random_seed와 행동 강도
Test       : 보지 않은 seed + 가능하면 보지 않은 맵·날씨·차량 종류
```

추가 일반화 시험은 다음과 같이 구성한다.

```text
보지 않은 차량 종류
보지 않은 교통량
보지 않은 센서 노이즈
보지 않은 이상행동 강도
보지 않은 맵 또는 도로 형태
학습하지 않은 이상행동 종류
```

---

## 12. 평가 지표

### 12.1 행동 탐지

```text
클래스별 Precision
클래스별 Recall
클래스별 F1
Macro F1
PR-AUC
멀티라벨 confusion 분석
```

### 12.2 실제 운용

```text
이벤트 단위 Recall
주행 1시간 또는 1km당 오탐 횟수
행동 시작부터 탐지까지 평균·95백분위 지연시간
대상 차량 ID 유지율
판정 보류 비율
```

### 12.3 조건별 분석

```text
주간/야간
맑음/비/안개
가까운 차량/원거리 차량
가림이 적은 경우/심한 경우
직선/곡선/합류/분기
낮은 교통량/높은 교통량
GT 궤적/센서 추정 궤적
```

클래스별 임계값은 validation 데이터에서 결정한다. 단순 F1 최대화뿐 아니라 허용 가능한 시간당 오탐 횟수를 먼저 설정하고 그 조건에서 Recall과 탐지 지연을 비교한다.

---

## 13. 최종 개발 순서

```text
1. MORAI 버전, ROS 버전, 센서 및 토픽 확인
2. 차량 검출과 track_id 유지
3. ego motion 보정과 센서 좌표계 통일
4. MGeo·차선 폴리라인을 이용한 Frenet (s, d) 변환
5. C0~C5 시나리오 및 이벤트 라벨 생성
6. 기법 2 차선 규칙 baseline 구현
7. XGBoost 또는 Random Forest baseline 구현
8. TCN 멀티라벨 AI 학습
9. GRU 비교 실험
10. 센서 기반 궤적으로 최종 평가
11. 정상 임베딩 기반 미학습 이상탐지 추가
12. 성능이 검증된 모델만 결합
```

---

## 14. 구현 전 확정해야 할 항목

```text
MORAI 정확한 버전
ROS 1 또는 ROS 2 및 배포판
센서 조합: 카메라/레이더/LiDAR
대상 도로: 도심/고속도로/혼합
차선 정보 취득 방식: MGeo/HD Map/카메라 차선 검출
목표 탐지 거리
허용 가능한 시간당 오탐 횟수
허용 가능한 최대 탐지 지연
GPU 또는 CPU 사양
C2에서 주변 차량 정보를 사용할 수 있는 관측 범위
```

---

## 15. 관련 연구 근거

1. Shengdi Chen et al., "Risky Driving Behavior Recognition Based on Vehicle Trajectory." 외부 UAV 영상에서 추출한 차량 궤적으로 속도 불안정, 사행주행 및 위험 추종주행을 분석하였다.
   <https://pmc.ncbi.nlm.nih.gov/articles/PMC8656887/>

2. "Integrating Surrounding Vehicle Information for Vehicle Trajectory Representation and Abnormal Lane-Change Behavior Detection." 외부 도로 영상 궤적과 주변 차량의 상대속도·차간거리를 이용하여 비정상 차로변경을 분류하였다.
   <https://www.mdpi.com/1424-8220/23/24/9800>

3. Ou Zheng et al., "CitySim: A Drone-Based Vehicle Trajectory Dataset for Safety Oriented Research and Digital Twins." 드론 영상에서 차량 궤적, 회전 바운딩박스, 도로 구조 및 교통 문맥을 제공한다.
   <https://arxiv.org/abs/2208.11036>

4. Yongqi Dong et al., "Data-Driven Semi-Supervised Machine Learning with Safety Indicators for Abnormal Driving Behavior Detection." 위치, 속도, heading, 종·횡가속도, 차량 간 거리 및 2D-TTC를 이용하여 이상주행을 분석하였다.
   <https://journals.sagepub.com/doi/10.1177/03611981241306752>

---

## 16. 최종 정의

> 본 프로젝트의 AI는 음주 여부를 직접 판정하지 않는다. 자율주행 암행순찰차의 외부 센서로 관측한 대상 차량의 차선 기준 횡·종방향 궤적에서 사행·좌우 반복주행, 급격·근접 차로변경, 반복적 속도변화, 차선경계 침범·이탈 및 급감속을 멀티라벨로 탐지한다. 이후 각 행동의 반복, 지속, 복합 발생과 관측 품질 및 도로·교통 문맥을 종합하여 이상주행 의심 차량을 판정한다.

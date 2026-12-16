# backup — 되살릴 수 있게 남겨 둔 것

여기 있는 파일은 **빌드에 들어가지 않는다.** `find_packages` 가 `__init__.py` 없는
폴더를 잡지 않으므로 패키지에 포함되지 않고, import 되지도 않는다.

## `driver_with_obstacle_filter.py`

S15P21A205-198 전의 `eagleeye_scenario/ad/driver.py` 다. 참값 AD 를
`reference/morai_standard` 에서 **복사해 와서** 쓰던 시절의 것으로, 지금 코드에는
없는 것이 둘 들어 있다.

1. **`obstacles.py` 필터를 SUSPECT 의 `execute()` 안에서 쓴다.**
   후보 경로와 만날 수 없는 객체와 나보다 빠른 앞차를 lattice 입력에서 뺀다.
   지금은 회피 계획기 자신이 거른다 (`ad/lattice.py`, 아래 참고). 이 판본처럼
   `execute()` 안에서 거르지는 않는다.
2. **경로 추종 한 주기를 우리가 조립한 `execute()`.** 조향 변화율 상한 ·
   PID feedforward · 경로 재탐색 처리 · 정지선 · 추월이 없던 판본이다.

### SUSPECT 에 필터를 되살렸다 (S15P21A205-241)

여기 적어 두었던 길 그대로다 — `obstacles.for_lattice` 를 회피 계획기 쪽으로
올렸다. `ad/lattice.py` 의 `ScenarioLatticePlanner` 가 원본 `LatticePlanner` 를
상속해 `plan()` 안에서 거르므로, ACC 는 `execute()` 안에서 전체 목록을 그대로
받는다. SUSPECT 와 PATROL 이 같은 계획기를 쓴다.

(예전에 적어 둔 길: `SuspectDriver` 에 `execute()` 를 덮어 거르는 방법은 쓰지
않았다. 원본 `execute()` 가 같은 목록을 ACC 에도 쓰므로 **목록을 통째로 거르면
안 되기** 때문이다 — 100 m 앞 정체를 보고 미리 감속하는 것은 종방향이 할 일이다.)

왜 필요했는지는 `ad/obstacles.py` 머리말에 실측과 함께 남아 있다 —
`runs/20260915-134459-scenario` 에서 100 m 앞 NPC 한 대 때문에 오프셋 3.5 m 가
경로 끝까지 굳었다.

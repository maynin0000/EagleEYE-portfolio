# 제어 노드가 MORAI 경계(eagleeye_morai_io)에 내리는 주행 명령. 토픽 ICD(docs/spec/06) §(3) 의 /control/cmd.
#
# 내부 타입이다. 시뮬레이터 전송 규약은 morai_io 가 붙인다 — gRPC ControlVehicle 은
# 조향을 rad 그대로, ROS 2 CtrlCmd 는 최대조향각으로 나눈 -1~1 에 부호를 뒤집어 받는다.
# 제어 노드는 이 메시지만 알고 MORAI 를 모른다(명세 03 §2.4-(7), 요구사항 SIM-21).
#
# 30 Hz. QoS 는 제어 지령 프로파일(RELIABLE · VOLATILE · depth 1)이다 — 지난 명령이
# 늦게 뜬 morai_io 에 배달되면 안 된다. morai_io 는 이 토픽이 0.5 초 넘게 끊기면 제동한다.
std_msgs/Header header

# 가속 페달 0~1. 속도 제어(PID)는 제어 노드가 하고, 여기에는 그 결과 페달값이 담긴다.
float32 throttle

# 브레이크 페달 0~1.
float32 brake

# 앞바퀴 조향각 (rad). 좌측이 + 다. 차량 최대조향각 안의 값이다.
float32 steering

# 방향지시등. 제어 노드가 순찰 경로로 정한다 — 교차로 좌·우회전 · 차선 변경 30 m 전부터 지날 때까지,
# 판단 ABORT 면 비상. morai_io 는 값이 바뀔 때 시뮬레이터에 보내고, 모르는 값은 소등으로 본다.
uint8 TURN_SIGNAL_OFF=0
uint8 TURN_SIGNAL_LEFT=1
uint8 TURN_SIGNAL_RIGHT=2
uint8 TURN_SIGNAL_HAZARD=3
uint8 turn_signal

"""MORAI 센서 메시지 경계 — 이 패키지에서 `morai_ros2_msgs` 를 아는 유일한 파일.

    grep -rn "morai_ros2_msgs" eagleeye_perception --include=*.py
    → 이 파일 한 줄만 나와야 한다

요구사항 SIM-21 의 "상위 노드는 morai_msgs 를 직접 import 하지 않는다" 를
패키지 단위로 지킨다. 제어 명령(CtrlCmd)과 참값은 eagleeye_morai_io 의 `convert.py` 가
다루고, 이쪽은 센서만 다룬다. 둘을 한 파일로 합치지 않은 이유는 인지와 MORAI 경계가
별개 패키지이기 때문이다.

패키지 이름이 문서와 다르다. 명세는 `morai_msgs` 라고 적지만 26.R1.H3 실제
설치본은 `morai_ros2_msgs` 다. rosbridge 쪽 타입 문자열은 여전히
`morai_msgs/...` 이므로(`morai_topics`) 둘을 헷갈리지 않는다.
"""

from morai_ros2_msgs.msg import (  # noqa: F401 — 노드가 여기서 가져다 쓴다
    GPSMessage,
    RadarDetection,
    RadarDetections,
)


def gps_offsets(msg):
    """ROS 2 `GPSMessage` → (위도, 경도, east_offset, north_offset).

    rosbridge JSON 쪽 같은 이름의 함수는 `sensor_json.gps_fields` 다. 둘이
    같은 값을 내되 입력 형태가 다르다 — JSON 은 카멜케이스로 오고 이쪽은
    스네이크케이스다. 그 차이를 노드가 알 필요는 없다.
    """
    return (float(msg.latitude), float(msg.longitude),
            float(msg.east_offset), float(msg.north_offset))

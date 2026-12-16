"""rosbridge JSON 해석 — 필드 이름 함정을 여기 한 곳에 가둔다.

MORAI 가 rosbridge 로 보내는 JSON 은 ROS 1 계열 이름을 쓴다. ROS 2 메시지
정의와 이름이 어긋나는 자리가 두 군데 있는데, 둘 다 **조용히 실패한다**.

  * 헤더 시각    `secs`/`nsecs`      (ROS 2 는 `sec`/`nanosec`)
  * GPS 오프셋   `eastOffset`         (ROS 2 는 `east_offset`)

한쪽만 읽으면 예외가 나지 않고 0 이 나온다. 시각이 0 이면 수신 시각으로
떨어져 속도가 10 배로 튀고, 오프셋이 0 이면 좌표가 UTM 원점으로 날아간다.
같은 분기를 여러 파일에 복붙해 두면 한 곳만 고치고 넘어가게 되므로 모은다.

ROS 에 의존하지 않는다. 브리지 노드·모니터가 함께 쓴다.
"""

import array
import base64


def stamp_sec(msg, fallback):
    """메시지 헤더의 시각(초). 없으면 fallback.

    위치 미분으로 속도를 낼 때 이 값을 쓴다. 수신 시각을 쓰면 소켓에 밀린
    프레임을 몰아 처리하는 순간 콜백 간격이 1 ms 까지 좁아져 속도가 통째로
    거짓이 된다(실측 2.15 m/s → 25.98 m/s).
    """
    st = ((msg.get('header') or {}).get('stamp') or {}) if isinstance(msg, dict) else {}
    sec = st.get('secs', st.get('sec', 0)) or 0
    nsec = st.get('nsecs', st.get('nanosec', 0)) or 0
    t = sec + nsec * 1e-9
    return t if t else fallback


def stamp_parts(msg):
    """헤더 시각을 (sec, nanosec) 정수쌍으로. 둘 다 0 이면 시각이 없는 것이다."""
    st = ((msg.get('header') or {}).get('stamp') or {}) if isinstance(msg, dict) else {}
    sec = int(st.get('secs', st.get('sec', 0)) or 0)
    nsec = int(st.get('nsecs', st.get('nanosec', 0)) or 0)
    return sec, nsec


def frame_id(msg):
    return str(((msg.get('header') or {}).get('frame_id', '')) or '')


def gps_fields(msg):
    """GPSMessage JSON → (위도, 경도, east_offset, north_offset).

    오프셋 이름이 경로마다 다르다. 카멜을 먼저 보고 스네이크로 물러선다.
    """
    return (
        float(msg.get('latitude', 0.0) or 0.0),
        float(msg.get('longitude', 0.0) or 0.0),
        float(msg.get('eastOffset', msg.get('east_offset', 0.0)) or 0.0),
        float(msg.get('northOffset', msg.get('north_offset', 0.0)) or 0.0),
    )


def imu_quat(msg):
    """Imu JSON → 쿼터니언 (x, y, z, w). 음영 구간에서는 전부 0 으로 온다."""
    q = msg.get('orientation') or {}
    return (float(q.get('x', 0.0) or 0.0), float(q.get('y', 0.0) or 0.0),
            float(q.get('z', 0.0) or 0.0), float(q.get('w', 0.0) or 0.0))


def b64(value):
    """rosbridge 는 바이트 배열을 base64 문자열로 준다. 리스트로 올 때도 있다."""
    if isinstance(value, str):
        return base64.b64decode(value)
    if isinstance(value, (list, tuple)):
        return bytes(value)
    return bytes(value or b'')


def b64_uint8(value):
    """바이트 필드 → `array.array('B')`. ROS 2 메시지의 uint8[] 필드(`data`)에 넣을 값이다.

    **`bytes` 를 그대로 넣으면 안 된다.** Humble 생성 코드의 대입자는 array.array 가
    아니면 원소마다 int · 0~255 인지 파이썬 루프로 검사한다(`__debug__`). LiDAR 한 장
    (921,600 바이트)에 103 ms 가 걸려 10 Hz 를 못 따라갔고, 수신 소켓에 밀려 LiDAR 가
    4.5 Hz · 2 s 늦게 나갔다(2026-09-13 실측). array.array('B') 는 검사 없이 그대로
    담긴다 — 같은 한 장에 0.12 ms.
    """
    return array.array('B', b64(value))

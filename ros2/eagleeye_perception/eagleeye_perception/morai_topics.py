"""MORAI 가 rosbridge 로 내보내는 토픽 이름과 메시지 타입 (실측).

ROS 1 이름이라 ROS 2 쪽과 다르다. 같은 표가 세 파일에 각각 적혀 있어서
한 곳만 고치면 어긋났다.

ROS 를 import 하지 않는다. `sensor_monitor` 가 rclpy 없이 도는 도구라,
여기에 ROS 의존이 들어가면 그게 깨진다.
"""

MORAI_TOPICS = {
    'gps':   ('/gps',                   'morai_msgs/GPSMessage'),
    'imu':   ('/imu',                   'sensor_msgs/Imu'),
    'lidar': ('/lidar3D',               'sensor_msgs/PointCloud2'),
    'radar': ('/radar',                 'morai_msgs/RadarDetections'),
    'image': ('/image_jpeg/compressed', 'sensor_msgs/CompressedImage'),
}

# 센서 브리지가 재발행하는 ROS 2 토픽. 원본과 겹치지 않게 접두어를 둔다.
# 발행(브리지)과 구독(제어 노드) 양쪽이 이 표를 본다 — 이름을 각자 적어 두면
# 한쪽만 바꿨을 때 토픽이 조용히 어긋나고, 증상은 "데이터 0건" 하나뿐이다.
OUT_PREFIX = '/eagleeye'

BRIDGE_TOPICS = {key: f'{OUT_PREFIX}/{key}' for key in MORAI_TOPICS}

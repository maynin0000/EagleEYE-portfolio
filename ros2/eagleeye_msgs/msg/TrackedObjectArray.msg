# 한 프레임의 인지 결과. 토픽 ICD(docs/spec/06) §(3) 의 /perception/tracks.
#
# header.stamp 는 **이 결과를 만든 센서 프레임의 시각**이다. 발행 시각이 아니다.
# 인지와 주행이 다른 노드로 떨어져 있어서, 주행 쪽이 "이 인지 결과가 얼마나
# 과거의 것인지" 를 알아야 제어에 쓸지 말지 판단할 수 있다.
std_msgs/Header header

TrackedObject[] objects

# 노드가 DDS publish 를 호출한 시각. header.stamp(상태 시각)와 분리한다.
builtin_interfaces/Time published_at

# 센서 header와 ROS clock의 공통 원점이 검증된 경우에만 end_to_end_latency_ms가 유효하다.
bool latency_clock_valid
float32 end_to_end_latency_ms

# 같은 프로세스의 monotonic clock으로 잰 마지막 필수 입력 도착부터 publish까지의 시간.
float32 processing_latency_ms

# 5 Hz 상태 시각 기준 데이터 나이. 사용하지 않거나 시계가 검증되지 않으면 -1.
float32 camera_age_ms
float32 lidar_age_ms
float32 pose_age_ms

# capacity 제한 때문에 최신 값으로 교체된 입력 수.
uint32 dropped_camera_frames
uint32 dropped_lidar_frames

cmake_minimum_required(VERSION 3.8)
project(eagleeye_msgs)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

# 메시지를 추가할 때는 여기에 한 줄 더한다. 파일만 만들고 잊으면
# 빌드는 성공하는데 타입이 안 생겨서 import 에서만 터진다.
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/TrackedObject.msg"
  "msg/TrackedObjectArray.msg"
  "msg/PatrolState.msg"
  "msg/FollowTarget.msg"
  "msg/ControlCmd.msg"
  "msg/TrafficLight.msg"
  "msg/TrafficLightArray.msg"
  "msg/AnomalyScore.msg"
  "msg/SuspectEvent.msg"
  "msg/TrackFeature.msg"
  "msg/TrackFeatureArray.msg"
  DEPENDENCIES std_msgs geometry_msgs builtin_interfaces
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()

# 파일 역할 — 아래 메시지와 임무 요청 정의를 빌드에 등록해 각 팀 노드가 사용할 수 있는 ROS 자료형을 만드는 설정.

cmake_minimum_required(VERSION 3.8)
project(ant_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(action_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  action/FollowAndVerify.action
  msg/BandCandidate.msg
  msg/BandCandidateArray.msg
  msg/ArucoRoi.msg
  msg/ArucoShot.msg
  msg/ArucoShotArray.msg
  msg/ArucoResult.msg
  DEPENDENCIES std_msgs sensor_msgs builtin_interfaces action_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()

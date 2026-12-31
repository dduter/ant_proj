# ant_vision: 각반 추종 · 정지 · ArUco 촬영 (b 인식 · 김용수)

**파일 역할** — 비전 파트의 범위, 실행 방법, 팀 연동 기준과 설계 합의를 한곳에서 확인하는 안내서.

플로우차트 3-1(발목·각반 검출)과 3-2(추종·정지·ArUco 촬영)를 역할에 따라 **2개의 ROS 2 노드**(`gaiter_detector_node`, `gaiter_follower_node`)와 도메인 모듈로 분리하여 구현한다 (로봇마다 1쌍 실행).
**플로우차트에 없는 동작은 넣지 않는다. 바꿔야 하면 플로우차트를 먼저 고친다.**

| 경로 (`~/ant_proj/src/`) | 내용 |
|---|---|
| `ant_detection/ant_detection/detector_node.py` | **3-1 검출 노드** (`gaiter_detector_node`): 카메라 수신 → 발목·각반 검출 → `band_candidates` 발행 |
| `ant_detection/ant_detection/follower_node.py` | **3-2 추종·촬영 노드** (`gaiter_follower_node`): `follow_and_verify` 액션, 20 Hz `cmd_vel_nav`, 5장 `aruco/shots` 발행 |
| `ant_detection/ant_detection/detectors.py` | 발목 영역 추출(`AnkleFinder`) 및 각반 검출기(`GaiterDetector`: YOLO / HSV / LAB) |
| `ant_detection/ant_detection/follower.py` | 추종·재탐색·정지·촬영 판단 상태기계(`Follower`) |
| `ant_detection/ant_detection/amr_aruco_tracker_node.py` | **ArUco 판독 노드** (`amr_aruco_tracker_node`, 장태원): `aruco/shots` 수신 → ArUco ID 판독 → `aruco/result` 1회 응답 |
| `ant_detection/ant_detection/aruco_evaluator.py` | ArUco 판독·판정 로직(`ArucoRoiEvaluator`, ROS 비의존, 장태원) |
| `ant_detection/ant_detection/geometry.py`, `defaults.py` | 640 정규화·원본 픽셀 크롭·방위각 계산 및 공통 QoS·기본 파라미터 |
| `ant_detection/config/params.yaml` | 조정 값 (플로우차트 값 / 숫자가 없어 정한 값으로 구분) |
| `ant_detection/weights/` | Pose(`ant_pose_11n.pt`) · 각반 YOLO(`ant_gaiter_11n.pt`) 가중치 |
| `ant_interfaces/` | **임시** 팀 인터페이스. 팀 버전이 나오면 교체 |

## 빌드와 실행
```
cd ~/ant_proj && source /opt/ros/jazzy/setup.bash
colcon build --symlink-install && source install/setup.bash
ros2 launch ant_detection marker.launch.py robot:=robot4
```
**호출을 받으면 바로 `cmd_vel_nav` 로 속도가 나가 로봇이 움직인다. 다른 제공자의 안전 리뷰를 받기 전에는 실제 로봇이 있는 통신망에서 켜지 않는다.** 이 노드에는 장애물 회피가 없다.

## 입출력 (모두 `/robotN/` 아래)
| 방향 | 이름 | 형식 | 때 |
|---|---|---|---|
| 액션 | `follow_and_verify` | FollowAndVerify | 시작 1번, 결과 1번 |
| 받음 | `oakd/rgb/image_raw/compressed`, `oakd/rgb/camera_info` | CompressedImage, CameraInfo | 호출받은 동안 |
| 받음 | `odom` | Odometry | 회전 탐색 때만 |
| 받음 | `aruco/result` | ArucoResult | 촬영 뒤 |
| 줌 | `cmd_vel_nav` | TwistStamped 20 Hz | 호출받은 동안. 끝날 때 0 한 번 |
| 줌 | `band_candidates` | BandCandidateArray | 호출받은 동안 영상마다 |
| 줌 | `aruco/shots` | ArucoShotArray | 5장을 모은 뒤 |

`reason`: ARRIVED, WRONG_MARKER, NO_MARKER, MARKER_LOST, CANCELED.
고장이나 노드 종료 때는 액션 상태 ABORTED, `success=false`, `reason` 빈 값.

## 플로우차트에 없지만 넣기로 합의한 것 (코드에 [합의] 표시)
1. 0.5초 동안 각반이 안 보이면 없는 것으로 보고 제자리 회전 탐색으로 간다 (시작할 때도 같다).
2. 3초 안에 5장을 못 찍으면 재촬영하고, 또 실패하면 탈락시킨다.
3. odom 이 꺼진 동안의 방향은 보낸 회전 속도 x 시간으로 계산한다.
4. 회전 중 영상이나 odom 이 끊기면 멈추고 기다린다. 안 돌아오면 못 찾음으로 끝낸다.
5. 처리 중에 같은 로봇으로 온 새 호출은 거절한다.
6. 끝날 때 속도 0 을 여러 번(3회) 보낸다.
7. 고장이나 노드 종료 때는 액션을 "중단(ABORTED)", `success=false`, `reason` 빈 값으로 끝낸다.
8. 시작부터 3초 동안 쓸 수 있는 영상이 안 오면(`camera_info` 가 없을 때 포함) 7번처럼 "중단"으로 끝낸다.
10. 방향 계산은 `camera_info` 의 k 대신 `fx_640`(935), `cx_640`(323) 파라미터를 쓴다. camera_info 의 fx 는 실제(≈1028 @704)보다 작게 나온다(현석님, robot5 기준).
11. 각반 YOLO 는 발목 영역마다 잘라 넣지 않고 화면 전체(640)에서 한 번 추론한 뒤, 중심이 발목 영역(추종 중에는 직전 박스 주변) 안인 검출만 쓴다. 화면 전체로 학습한 모델이라 잘라서 키워 넣으면 ROI 덮음이 87% → 33% 로 떨어졌다(`~/ant_compare/14_node_latency.py`). HSV·LAB 은 그대로 영역마다 잘라서 찾는다.
9. 놓친 뒤 재탐색은 1회차 마지막 방향 +30°, 2회차 반대쪽 -30° 로 돌며, 마지막 방향에서 ±30° 안의 각반만 같은 사람으로 본다 (`lost_match_rad`).

## 실물에서 먼저 확인할 것
1. 흰 판을 붙인 각반이 한 박스로 잡히는지, ROI 20% 안에 마커가 다 들어오는지
2. 1.0, 1.2, 1.5, 1.9 m 에서의 박스 높이 -> `follow_stop_px`, `follow_slow_px`
   - 12-31 bag 라벨 측정(640 기준, 장면별 가장 큰 각반 중앙값): 1.0 m 140 · 1.2 m 107 · 1.5 m 75 · 1.9 m 62 · 3.0 m 38 px (높이×거리 ≈ 115).
     ArUco 판독 거리에 맞춰 1.2~1.5 m 사이 정지로 정했다: 정지 85 px(약 1.4 m) / 감속 62 px(약 1.9 m). 실물에서 정지 위치를 다시 잰다.
3. 노드 하나로 영상 10 Hz(실측 9~10) 를 빠짐없이 받는지

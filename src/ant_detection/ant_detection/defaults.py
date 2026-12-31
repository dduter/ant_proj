# 파일 역할: 검출 노드(3-1)와 추종·촬영 노드(3-2)가 공유하는 화면 규격, 통신 QoS, 기본 파라미터 정의.
"""ant_detection 패키지 공통 상수, QoS 프로파일 및 기본 파라미터."""
import math

from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

SIZE = 640       # 모든 검출 좌표의 기준 화면 크기(가로·세로 픽셀). 모델도 640 화면으로 학습했다.
RATE_HZ = 20.0   # 이동 판단과 속도 명령을 1초에 20번(0.05초마다) 낸다.

# 내부 노드 간 제어 토픽 이름 (추종 노드 -> 검출 노드: 활성 여부·세션·Pose 사용·탐색 영역 전달)
DETECTOR_REQ_TOPIC = 'detector/request'

# 카메라·위치 정보용 통신 방식: 가장 최근 1개만 받고, 빠진 것은 다시 보내 달라고 하지 않는다.
STREAM = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
# 속도 명령·판독 요청·판독 결과·검출 후보용 통신 방식: 하나라도 빠지면 안 되므로 도착할 때까지 다시 보낸다.
RELIABLE = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
# 추종 노드 -> 검출 노드 상태 동기화용: 늦게 켜진 구독자도 마지막 요청 상태를 즉시 받는다.
LATCHED = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)

# 3-2 추종·정지·촬영 판단 기본 파라미터 (실제 구동 시 config/params.yaml 이 덮어쓴다)
FOLLOW_DEFAULTS = dict(
    # 플로우차트에 적힌 값
    follow_stop_px=85.0,        # 각반 높이(최근 3장 평균)가 85 px 이상(약 1.4 m)이면 충분히 가까운 것으로 보고 멈춘다
    follow_slow_px=62.0,        # 62 px 이상(약 1.9 m)이면 천천히 간다. 여기서 3초 동안 더 안 커지면 그 자리에서 멈춘다
    follow_max_vel=0.15,        # 평소 전진 속도이자 전진 상한 (m/s). 후진은 하지 않는다
    follow_slow_vel=0.05,       # 가까워졌을 때의 느린 전진 속도 (m/s)
    follow_settle_s=0.5,        # 멈춘 뒤 카메라 흔들림이 가라앉을 때까지 기다렸다가 촬영한다 (초)
    follow_max_people=3,        # 한 번의 요청에서 확인해 볼 최대 사람 수. 3명 모두 아니면 끝낸다
    follow_no_progress_s=30.0,  # 30초 동안 더 가까워지지 않으면 이 사람은 포기하고 다음 사람을 찾는다
    follow_person_s=60.0,       # 한 사람을 따라가는 최대 시간 (초)
    stall_s=3.0,                # 느린 구간에서 더 커지지 않을 때 멈추기까지 기다리는 시간 (초)
    avg_frames=3,               # 정지 판단에 쓰는 최근 각반 높이 개수
    max_ang_vel=0.6,            # 회전 속도 상한 (rad/s, 약 34°/초)
    unseen_s=0.5,               # 0.5초 넘게 각반·영상·방향 정보가 안 오면 끊겼다고 본다
    lost_wait_s=3.0,            # 따라가던 각반을 놓치면 멈춘 채 3초 기다린 뒤 돌아서 찾는다
    lost_search_rad=0.52,       # 놓친 뒤 다시 찾을 때 한쪽으로 도는 각도 (약 30°)
    lost_max_fail=2,            # 다시 찾기를 2번(왼쪽·오른쪽) 실패하면 놓쳤다고 보고한다
    scan_rad=2 * math.pi,       # 처음에 아무도 안 보일 때 제자리에서 도는 각도 (한 바퀴)
    reject_half_rad=0.26,       # 이미 아니라고 판단한 사람의 방향 양쪽 약 15° 안은 다시 고르지 않는다
    shot_count=5,               # 한 번에 찍어 판독 쪽에 보내는 사진 장수
    shot_interval_s=0.2,        # 사진 사이 간격 (초)
    result_wait_s=2.0,          # 사진을 보낸 뒤 판독 답을 기다리는 시간 (초)
    roi_margin_ratio=0.2,       # 판독용으로 자를 때 각반 상자보다 사방 20% 넓게 자른다
    # 플로우차트에 숫자가 없어 정한 값
    lost_match_rad=0.52,        # 놓친 뒤 다시 찾을 때, 마지막으로 보인 방향 ±30° 안의 각반만 같은 사람으로 본다
    turn_gain=1.5,              # 좌우로 벗어난 각도에 곱해 회전 속도를 만든다
    scan_ang_vel=0.5,           # 제자리에서 둘러볼 때의 회전 속도 (rad/s)
    grow_eps_px=2.0,            # 평균 높이가 이전 최고보다 2 px 이상 커져야 더 가까워졌다고 본다
    near_ratio=3.0,             # 따라가는 중에는 직전 각반 주변(높이의 3배 여유)에서만 찾는다
    match_gate=1.5,             # 같은 각반으로 볼 중심 이동 거리 한도 (직전 높이의 1.5배)
    match_gate_min_px=40.0,     # 각반이 작게 보여도 최소 40 px 이동까지는 같은 각반으로 허용한다
    match_size_ratio=0.6,       # 높이가 직전의 60%~1/0.6배 범위여야 같은 각반으로 본다
    first_frame_wait_s=3.0,     # 시작 후 3초 동안 영상이 한 장도 안 오면 카메라 고장으로 보고 중단한다
    scan_max_s=30.0,            # 한 바퀴 둘러보기의 최대 시간 (초)
    odom_wait_s=2.0,            # 도는 중 방향 정보가 끊기면 멈춰서 기다리는 최대 시간 (초)
    capture_max_s=3.0,          # 3초 안에 사진 5장을 다 못 찍으면 다시 찍는다
)

# 3-1 검출 노드 및 카메라·인코딩 기본 파라미터 (실제 구동 시 config/params.yaml 이 덮어쓴다)
DETECTOR_DEFAULTS = dict(
    method='hsv',
    hsv_lower=[30, 80, 80],
    hsv_upper=[50, 255, 255],
    lab_lower=[0, 0, 150],
    lab_upper=[255, 115, 255],
    morph_kernel=3,
    yolo_weights='',
    yolo_conf=0.25,
    yolo_iou=0.5,
    min_area=120,
    max_area=60000,
    aspect_min=0.15,
    aspect_max=4.5,
    pose_weights='',
    pose_conf=0.4,
    pose_kpt_conf=0.4,
    roi_margin_ratio=0.2,
    fx_640=935.0,
    cx_640=323.0,
)

CAPTURE_DEFAULTS = dict(
    jpeg_quality=95,
    fx_640=935.0,
    cx_640=323.0,
)

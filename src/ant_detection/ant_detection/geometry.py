# 파일 역할: 640x640 레터박스 정규화, 원본 해상도 무손실 역환산 크롭, ROI 여백 확장 및 방위각·겹침 계산 유틸.
"""영상 좌표 변환 및 박스 기하 계산 함수 모음 (ROS 비의존)."""
from dataclasses import dataclass
import math

import cv2
import numpy as np

from .defaults import SIZE


@dataclass(frozen=True)
class Square:
    """원본 -> 640x640 변환 정보: u640 = u * s + ox."""
    s: float     # 축소 비율 (704 원본이면 640/704 ≈ 0.91)
    ox: float    # 640 화면 왼쪽에 넣은 여백 (정사각형 원본이면 0)
    oy: float    # 640 화면 위쪽에 넣은 여백
    w: int       # 원본 영상의 가로 픽셀
    h: int       # 원본 영상의 세로 픽셀


@dataclass(frozen=True)
class Det:
    """640x640 좌표계의 각반 검출 후보 1개."""
    box: tuple     # (x, y, w, h), 640 화면 픽셀
    score: float   # 검출 점수 (YOLO 신뢰도 또는 색 채움 비율, 0~1)


def to_square(img):
    """영상을 640x640 레터박스로 변환한다. 이미 640x640 이면 그대로 돌려준다."""
    h, w = img.shape[:2]
    if (w, h) == (SIZE, SIZE):
        return img, Square(1.0, 0.0, 0.0, w, h)
    s = SIZE / max(h, w)
    nw, nh = int(round(w * s)), int(round(h * s))
    ox, oy = (SIZE - nw) // 2, (SIZE - nh) // 2
    out = np.full((SIZE, SIZE, 3), 114, np.uint8)
    out[oy:oy + nh, ox:ox + nw] = cv2.resize(img, (nw, nh))
    return out, Square(s, ox, oy, w, h)


def square_meta(w: int, h: int) -> Square:
    """영상 리사이즈 없이 원본 가로·세로만으로 Square 변환 계수를 구한다."""
    if (w, h) == (SIZE, SIZE):
        return Square(1.0, 0.0, 0.0, w, h)
    s = SIZE / max(h, w)
    nw, nh = int(round(w * s)), int(round(h * s))
    return Square(s, (SIZE - nw) // 2, (SIZE - nh) // 2, w, h)


def crop_original(img, box, sq: Square):
    """640 좌표의 박스를 원본 픽셀에서 그대로 잘라 낸다. 유효 영역이 없으면 None."""
    x, y, w, h = box
    x0, y0 = max(0, math.floor((x - sq.ox) / sq.s)), max(0, math.floor((y - sq.oy) / sq.s))
    x1, y1 = min(sq.w, math.ceil((x + w - sq.ox) / sq.s)), min(sq.h, math.ceil((y + h - sq.oy) / sq.s))
    return img[y0:y1, x0:x1] if x1 > x0 and y1 > y0 else None


def clip_box(x0, y0, x1, y1):
    """실수 좌표를 정수로 반올림하고 640x640 화면 안으로 잘라 (x, y, w, h)로 돌려준다."""
    x0, y0 = max(0, int(round(x0))), max(0, int(round(y0)))
    x1, y1 = min(SIZE, int(round(x1))), min(SIZE, int(round(y1)))
    return x0, y0, max(0, x1 - x0), max(0, y1 - y0)


def make_roi(box, margin: float):
    """ArUco 판독용 ROI: 사방으로 margin(기본 20%) 넓히고 화면 경계로 제한한다."""
    x, y, w, h = box
    return clip_box(x - w * margin, y - h * margin, x + w + w * margin, y + h + h * margin)


def center(b):
    """박스 (x, y, w, h)의 중심 좌표 (cx, cy)."""
    return b[0] + b[2] / 2, b[1] + b[3] / 2


def area(d: Det):
    """검출 후보 박스의 면적."""
    return d.box[2] * d.box[3]


def iou(a, b) -> float:
    """두 박스 (x, y, w, h)의 IoU(교집합 ÷ 합집합)."""
    iw = max(0, min(a[0] + a[2], b[0] + b[2]) - max(a[0], b[0]))
    ih = max(0, min(a[1] + a[3], b[1] + b[3]) - max(a[1], b[1]))
    union = a[2] * a[3] + b[2] * b[3] - iw * ih
    return iw * ih / union if union > 0 else 0.0


def center_in(box, region) -> bool:
    """검출 박스의 중심점이 탐색 영역 안에 들어오는지 확인한다."""
    cx, cy = center(box)
    rx, ry, rw, rh = region
    return rx <= cx <= rx + rw and ry <= cy <= ry + rh


def bearing(u: float, fx: float, cx: float) -> float:
    """화면 가로 위치 u 를 로봇 정면 기준 좌우 각도(rad, 왼쪽 +)로 변환한다."""
    return math.atan2(cx - u, fx)


def wrap(a: float) -> float:
    """각도를 [-pi, pi] 범위로 정규화한다."""
    return math.atan2(math.sin(a), math.cos(a))

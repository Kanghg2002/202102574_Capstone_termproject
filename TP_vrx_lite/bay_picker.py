#!/usr/bin/env python3
# bay_picker.py — 도킹 : 카메라로 지정된 표식(기본 파랑 네모)을 찾아 어느 베이로 들어갈지 고른다
#
#   python3 bay_picker.py                              # 파랑 네모
#   python3 bay_picker.py --color 초록 --shape 원형    # 경기 당일 표식이 바뀌면 여기만
#   python3 bay_picker.py --save /tmp/bay              # 탐지 화면을 0.5 초마다 저장
#
#   하는 일은 인지·판단까지다. 배를 베이로 넣는 것은 Simulink(BayPick → BerthRef)다
#     /dock/bay  geometry_msgs/Point   x = 고른 베이 중심의 동(ENU x) [m],  y = 표식 선 북(ENU y) [m]
#                                      z = 1 이면 결정됨, 0 이면 아직 (x 는 그때까지의 1등)
#   Simulink 는 z = 1 인 첫 메시지에서 베이를 **한 번만** 잡는다 (WP2 까지 · 위치유지 중에만).
#
#   베이를 고르는 법
#     1) 화면 가운데 띠(--sky-cut ~ --water-cut)에서 **흰 판**을 찾고, 판 안의 --color 도형을 본다
#        (구조물·바다도 파랑이다. 판 밖을 보지 않으면 섞이지 않는다)
#     2) 판이 하나도 안 잡히면 --color 덩어리를 바로 보고, 표식이 아닌 것을 버린다
#          넓이가 띠의 --max-frac 초과      바다·하늘
#          폭이 화면의 --max-w-frac 초과    수평선, ⊔ 구조물의 윗보(구조물도 파랑이다)
#          가로세로비가 --aspect 밖         기둥 (세로로 길다)
#          모양이 --shape 가 아님           tp_percep.shape_of (꼭짓점 수 · 채움률)
#     3) 남은 것 중 가장 큰 덩어리의 상대방위 b = atan2(u - cx, fx)  (우현 +)
#     4) 절대방위(ENU) th = yaw - b 인 반직선을 표식 선 북 = --placard-north 와 만나게 해
#        동 좌표 E 를 얻고, --bays 중 가장 가까운 베이에 한 표 (베이 반폭 --snap 안일 때만)
#     5) 한 베이가 --votes 표를 먼저 얻고 2등보다 --lead 표 이상 앞서면 결정 — 그 뒤로는 바꾸지 않는다
#
#   왜 화면 순서(왼쪽·가운데·오른쪽)가 아니라 좌표로 고르나
#     표식 셋이 한 화면에 다 들어야 순서가 나온다. 바다·구조물에 하나라도 묻히면 순서가 틀린다.
#     좌표로 고르면 표식 하나만 보여도 된다. 베이 간격 8.6 m 에 비해 표식 선 깊이를 3 m 틀려도
#     ±25° 에서 동 오차는 1.4 m 라 베이가 바뀌지 않는다.
#
#   좌표 — 월드 ENU (Gazebo). 요구조건 3-3 의 값이 기본값이다
#     베이 중심 동 -8.6 · 0 · +8.6,  입구 북 22.5,  뒷벽 북 29.8
#     Simulink 미션 좌표와의 관계는 Nav 와 같다 — 동(미션) = ENU x - origin_east

import argparse
import math
import os
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge
import cv2
import numpy as np

import tp_percep as tp

ODOM = '/wamv/sensors/position/ground_truth_odometry'


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


# ── 영상 한 장에서 표식 찾기 (ROS 없이도 시험할 수 있게 함수로 뺀다) ───────────
def white_mask(bgr):
    """흰 판 — 채도 낮고 밝은 곳."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    m = cv2.inRange(hsv, np.array((0, 0, 170), np.uint8), np.array((179, 60, 255), np.uint8))
    #  열림(OPEN)을 쓰지 않는다 — 35 m 에서 판 테두리는 2 px 고리라 열림이 고리를 끊어
    #  판 하나가 조각 여럿이 된다. 닫힘으로 고리를 잇기만 한다
    k = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
    return cv2.morphologyEx(m, cv2.MORPH_CLOSE, k)


def symbol_in(bgr, x, y, w, h, a):
    """판 안쪽 네모 (x, y, w, h) 에서 표식 도형을 찾는다. 없으면 None."""
    crop = bgr[y:y + h, x:x + w]
    bl = tp.find_blobs(crop, a.color, max(8, int(0.10 * w * h)), top=1)
    if not bl:
        return None
    b = bl[0]
    b['모양'] = tp.shape_of(b)
    b['u'] += x
    b['v'] += y
    b['x'] += x
    b['y'] += y
    return b


def find_placard(bgr, a):
    """--color · --shape 에 맞는 표식을 큰 것부터. (덩어리 목록, 버린 까닭 목록)

    1차 — **흰 판**을 먼저 찾고 그 안에서 색 도형을 본다.
          ⊔ 구조물·바다가 표식과 같은 파랑이어도 판 밖은 보지 않으므로 섞이지 않는다.
          (색으로 바로 찾으면 판 테두리 0.2 m — 20 m 에서 4 px — 를 열림·닫힘이 메워
           표식이 파랑 벽과 한 덩어리가 된다)
    2차 — 판이 하나도 안 잡히면 색 덩어리를 바로 거른다 (넓이·폭·가로세로비).
    """
    h, w = bgr.shape[:2]
    v0, v1 = int(h * a.sky_cut), int(h * a.water_cut)
    keep, drop = [], []

    wm = white_mask(bgr)
    wm[:v0, :] = 0
    wm[v1:, :] = 0
    cnts, _ = cv2.findContours(wm, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    n_plate = 0
    for c in cnts:
        x, y, bw, bh = cv2.boundingRect(c)
        if bw * bh < a.min_area or bw > w * a.max_w_frac:
            continue
        if not (1.0 / a.aspect <= bw / float(bh) <= a.aspect):
            continue
        n_plate += 1
        b = symbol_in(bgr, x, y, bw, bh, a)
        if b is None:
            drop.append('plate w/o %s' % a.color)
            continue
        if a.shape != '아무거나' and b['모양'] != a.shape:
            drop.append('plate shape %s' % b['모양'])
            continue
        b['판'] = (x, y, bw, bh)
        keep.append(b)
    if keep or n_plate:
        keep.sort(key=lambda b: -b['면적'])
        return keep, drop

    band = bgr[v0:v1, :]
    band_area = float(band.shape[0] * band.shape[1])
    for b in tp.find_blobs(band, a.color, a.min_area, top=10):
        ar = b['w'] / float(max(b['h'], 1))
        if b['면적'] > band_area * a.max_frac:
            drop.append('too big')
            continue
        if b['w'] > w * a.max_w_frac:
            drop.append('too wide')
            continue
        if not (1.0 / a.aspect <= ar <= a.aspect):
            drop.append('aspect %.2f' % ar)
            continue
        b['모양'] = tp.shape_of(b)
        if a.shape != '아무거나' and b['모양'] != a.shape:
            drop.append('shape %s' % b['모양'])
            continue
        b['v'] += v0
        b['y'] += v0
        keep.append(b)
    return keep, drop


def bay_of(bx, by, th, bays, n_line, snap):
    """배 위치 (bx, by) 에서 ENU 방위 th 로 뻗은 반직선이 북 = n_line 과 만나는 동 좌표와 베이 번호.
    만나지 않거나(뒤쪽·평행) 어느 베이에서도 snap 보다 멀면 (E, None)."""
    s_th = math.sin(th)
    if abs(s_th) < 1e-3:
        return float('nan'), None
    s = (n_line - by) / s_th
    if s <= 0:
        return float('nan'), None
    e = bx + s * math.cos(th)
    j = min(range(len(bays)), key=lambda i: abs(bays[i] - e))
    return e, (j if abs(bays[j] - e) <= snap else None)


class BayPicker(Node):
    def __init__(self, a):
        super().__init__('bay_picker')
        self.a = a
        self.bays = [float(v) for v in a.bays.split(',')]
        self.votes = [0] * len(self.bays)
        self.chosen = None
        self.bridge = CvBridge()
        self.fx = self.cx = None
        self.pos = None                 # ENU (x, y)
        self.yaw = None
        self.n_img = 0
        self.last_note = 'no image yet'
        self.t_save = 0.0
        self.k_save = 0

        self.create_subscription(Image, tp.CAM_IMAGE, self.on_image, tp.SENSOR_QOS)
        self.create_subscription(CameraInfo, tp.CAM_INFO, self.on_info, tp.SENSOR_QOS)
        self.create_subscription(Odometry, ODOM, self.on_odom, tp.SENSOR_QOS)
        self.pub = self.create_publisher(Point, '/dock/bay', 10)
        self.create_timer(0.2, self.on_timer)        # 5 Hz
        self.create_timer(1.0, self.on_report)

    def on_info(self, m):
        self.fx, self.cx = float(m.k[0]), float(m.k[2])

    def on_odom(self, m):
        p = m.pose.pose.position
        q = m.pose.pose.orientation
        self.pos = (p.x, p.y)
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def on_image(self, m):
        if self.fx is None or self.yaw is None:
            return
        self.n_img += 1
        bgr = self.bridge.imgmsg_to_cv2(m, desired_encoding='bgr8')
        found, drop = find_placard(bgr, self.a)

        note = 'NO PLACARD'
        if found:
            b = found[0]
            rel = math.atan2(b['u'] - self.cx, self.fx)
            th = wrap(self.yaw - rel)
            dist = self.a.placard_north - self.pos[1]
            e, j = bay_of(self.pos[0], self.pos[1], th, self.bays, self.a.placard_north, self.a.snap)
            if j is not None and self.a.min_dist <= dist <= self.a.max_dist and self.chosen is None:
                self.votes[j] += 1
                srt = sorted(self.votes, reverse=True)
                if srt[0] >= self.a.votes and srt[0] - (srt[1] if len(srt) > 1 else 0) >= self.a.lead:
                    self.chosen = self.votes.index(srt[0])
                    self.get_logger().info('베이 결정 — %d 번 (동 %+.1f m),  표 %s'
                                           % (self.chosen + 1, self.bays[self.chosen], self.votes))
            self.last_note = '%s %s rel %+.1f deg -> E %+.1f m (bay %s), %.0f px' % (
                self.a.color, b['모양'], math.degrees(rel), e,
                '-' if j is None else j + 1, b['면적'])
            note = 'BAY %s  E%+.1f' % ('-' if j is None else j + 1, e)
        else:
            self.last_note = 'no placard (dropped: %s)' % (', '.join(drop[:4]) or 'none')

        if self.a.view or self.a.save:
            img = tp.draw_blobs(bgr, found[:1] if found else [], note, self.fx, self.cx)
            h = img.shape[0]
            for v in (int(h * self.a.sky_cut), int(h * self.a.water_cut)):
                cv2.line(img, (0, v), (img.shape[1], v), (90, 90, 90), 1)
            if self.a.view:
                cv2.imshow('bay_picker', img)
                cv2.waitKey(1)
            now = time.monotonic()
            if self.a.save and now - self.t_save > 0.5:
                self.t_save = now
                self.k_save += 1
                cv2.imwrite('%s_%04d.png' % (self.a.save, self.k_save), img)

    def on_timer(self):
        p = Point()
        if self.chosen is not None:
            p.x, p.z = self.bays[self.chosen], 1.0
        else:
            p.x, p.z = self.bays[self.votes.index(max(self.votes))], 0.0
        p.y = self.a.placard_north
        self.pub.publish(p)

    def on_report(self):
        if self.fx is None or self.yaw is None:
            self.get_logger().info('기다리는 중 — camera_info %s, odom %s'
                                   % ('OK' if self.fx else '없음', 'OK' if self.yaw is not None else '없음'))
            return
        st = ('결정: %d 번 베이 (동 %+.1f)' % (self.chosen + 1, self.bays[self.chosen])
              if self.chosen is not None else '미정')
        self.get_logger().info('%s  표 %s  영상 %d장 | %s' % (st, self.votes, self.n_img, self.last_note))


def make_parser():
    ap = argparse.ArgumentParser()
    ap.add_argument('--color', default='파랑', help='표식 색 (빨강·초록·파랑·노랑·주황)')
    ap.add_argument('--shape', default='네모', help='표식 모양 (삼각형·원형·네모·아무거나)')
    ap.add_argument('--bays', default='-8.6,0,8.6', help='베이 중심 동 좌표, 월드 ENU x [m]')
    ap.add_argument('--placard-north', type=float, default=29.8, help='표식이 있는 북 좌표, 월드 ENU y [m]')
    ap.add_argument('--snap', type=float, default=4.0, help='베이 중심에서 이만큼 안이어야 표 [m] (베이 반폭)')
    ap.add_argument('--min-dist', type=float, default=6.0, help='표식 선까지 이보다 가까우면 표를 주지 않는다 [m]')
    ap.add_argument('--max-dist', type=float, default=30.0, help='이보다 멀면 표를 주지 않는다 [m] (35 m 넘으면 도형 11 px 로 모양 판정이 흔들린다)')
    ap.add_argument('--votes', type=int, default=10, help='결정에 필요한 표 수')
    ap.add_argument('--lead', type=int, default=5, help='1등이 2등보다 이만큼 앞서야 결정')
    ap.add_argument('--min-area', type=int, default=60, help='이보다 작은 덩어리는 버린다 [px]')
    ap.add_argument('--max-frac', type=float, default=0.04, help='띠 넓이의 이 비율 초과는 버린다 (바다)')
    ap.add_argument('--max-w-frac', type=float, default=0.20, help='화면 폭의 이 비율 초과는 버린다 (수평선·윗보)')
    ap.add_argument('--aspect', type=float, default=2.2, help='가로세로비가 1/a ~ a 밖이면 버린다 (기둥)')
    ap.add_argument('--sky-cut', type=float, default=0.20, help='화면 위쪽 이 비율은 보지 않는다')
    ap.add_argument('--water-cut', type=float, default=0.75, help='화면 아래쪽 이 비율 밑은 보지 않는다')
    ap.add_argument('--view', action='store_true', help='탐지 화면을 창으로 띄운다')
    ap.add_argument('--save', default=None, help='탐지 화면을 저장할 경로 앞부분 (예: /tmp/bay)')
    return ap


def main():
    a, ros_args = make_parser().parse_known_args()
    if a.save:
        os.makedirs(os.path.dirname(a.save) or '.', exist_ok=True)
    rclpy.init(args=ros_args)
    node = BayPicker(a)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

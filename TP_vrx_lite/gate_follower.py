#!/usr/bin/env python3
# gate_follower.py — 항로추종 : 카메라로 빨강·초록 공 한 쌍을 묶어 그 가운데 방위를 Simulink 로 낸다
#
#   python3 gate_follower.py                  # 터미널에 1 초마다 상태를 찍는다
#   python3 gate_follower.py --view           # 탐지 화면을 창으로 띄운다 (WSLg 필요)
#   python3 gate_follower.py --save /tmp/g    # 탐지 화면을 0.5 초마다 /tmp/g_0001.png ... 로
#
#   하는 일은 인지까지다 — 9주차 회피기와 같은 꼴로 지령만 낸다. 배를 돌리는 것은 Simulink 다
#     /gate/command  geometry_msgs/Twist  angular.z = 게이트 가운데의 **절대 방위각** (ENU, rad)
#                                         linear.x  = 0 (쓰지 않음. Simulink 는 u_ref 로 간다)
#     /gate/flag     std_msgs/Bool        지금 게이트 한 쌍을 보고 있으면 true
#   Simulink(termproject_oa.slx 의 GateSeam)가 flag 가 true 이고 명령이 신선하고
#   구간 1(출발점 -> WP1) 일 때만 이 방위를 쓰고, 아니면 LOS 로 간다.
#
#   한 쌍을 고르는 법
#     1) 빨강·초록 덩어리를 각각 찾는다 (tp_percep.find_blobs — 제공 코드의 HSV 문턱값)
#     2) 빨강이 초록보다 **오른쪽**(우현)에 있는 조합만 남긴다 — 북향에서 빨강이 우현이다
#     3) 두 덩어리의 면적 비가 --ratio 이하인 것만 — 같은 거리(같은 게이트)여야 크기가 비슷하다
#     4) 남은 조합 중 면적 합이 가장 큰 것 = 가장 가까운 게이트
#     가까운 게이트의 한쪽이 화면 밖으로 나가면 3) 에서 걸러져 다음 게이트로 넘어간다.
#     그 사이(--hold 초)는 마지막 방위를 유지한다.
#
#   방위 계산
#     상대방위 b = atan2(u_mid - cx, fx)   (우현 +, u_mid = 두 공 중심의 가운데 픽셀)
#     절대방위(ENU) = yaw_ENU - b          (ENU 는 반시계 + 이므로 우현으로 돌면 줄어든다)
#     yaw 는 ground truth 오도메트리에서 읽는다 — Simulink 가 쓰는 것과 같은 자(9주차 ca_bridge 와 같은 까닭)
#
#   유의 사항
#     카메라는 4 m 안에서는 폭 9 m 게이트가 화면에 다 들지 않는다 (요구조건 7-1).
#     그래서 게이트 바로 앞에서는 쌍이 끊기는 것이 정상이다 — --hold 와 Simulink 의 LOS 가 받친다.

import argparse
import math
import os
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import Bool
from cv_bridge import CvBridge
import cv2

import tp_percep as tp

ODOM = '/wamv/sensors/position/ground_truth_odometry'


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class GateFollower(Node):
    def __init__(self, a):
        super().__init__('gate_follower')
        self.a = a
        self.bridge = CvBridge()
        self.fx = self.cx = None
        self.yaw = None                 # ENU yaw [rad]
        self.cmd = None                 # 마지막으로 낸 절대 방위각 (ENU) [rad]
        self.t_ok = -1e9                # 마지막으로 쌍을 본 시각 [s]
        self.n_img = 0
        self.n_pair = 0
        self.last_note = 'no image yet'
        self.t_save = 0.0
        self.k_save = 0

        self.create_subscription(Image, tp.CAM_IMAGE, self.on_image, tp.SENSOR_QOS)
        self.create_subscription(CameraInfo, tp.CAM_INFO, self.on_info, tp.SENSOR_QOS)
        self.create_subscription(Odometry, ODOM, self.on_odom, tp.SENSOR_QOS)
        self.pub_cmd = self.create_publisher(Twist, '/gate/command', 10)
        self.pub_flag = self.create_publisher(Bool, '/gate/flag', 10)

        self.create_timer(0.05, self.on_timer)       # 20 Hz — Simulink 제어 주기와 같게
        self.create_timer(1.0, self.on_report)

    # ── 받기 ────────────────────────────────────────────────────────────────
    def on_info(self, m):
        self.fx, self.cx = float(m.k[0]), float(m.k[2])

    def on_odom(self, m):
        q = m.pose.pose.orientation
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def on_image(self, m):
        if self.fx is None or self.yaw is None:
            return
        self.n_img += 1
        bgr = self.bridge.imgmsg_to_cv2(m, desired_encoding='bgr8')
        red = tp.find_blobs(bgr, '빨강', self.a.min_area, top=6)
        grn = tp.find_blobs(bgr, '초록', self.a.min_area, top=6)
        pair = self.pick_pair(red, grn)

        if pair:
            r, g = pair
            u_mid = 0.5 * (r['u'] + g['u'])
            b_rel = math.atan2(u_mid - self.cx, self.fx)          # 우현 +
            target = wrap(self.yaw - b_rel)                       # ENU 절대 방위
            if self.cmd is None:
                self.cmd = target
            else:                                                 # 1차 저역통과 (각도 접힘 고려)
                self.cmd = wrap(self.cmd + self.a.alpha * wrap(target - self.cmd))
            self.t_ok = time.monotonic()
            self.n_pair += 1
            self.last_note = 'pair: rel %+.1f deg, red %.0f px / green %.0f px' % (
                math.degrees(b_rel), r['면적'], g['면적'])
            note = 'GATE rel %+.1fdeg' % math.degrees(b_rel)
        else:
            self.last_note = 'no pair (red %d, green %d)' % (len(red), len(grn))
            note = 'NO PAIR'

        if self.a.view or self.a.save:
            shown = list(pair) if pair else red + grn
            img = tp.draw_blobs(bgr, shown, note, self.fx, self.cx)
            if pair:
                u = int(0.5 * (pair[0]['u'] + pair[1]['u']))
                cv2.line(img, (u, 0), (u, img.shape[0]), (0, 255, 255), 2)
            if self.a.view:
                cv2.imshow('gate_follower', img)
                cv2.waitKey(1)
            now = time.monotonic()
            if self.a.save and now - self.t_save > 0.5:
                self.t_save = now
                self.k_save += 1
                cv2.imwrite('%s_%04d.png' % (self.a.save, self.k_save), img)

    def pick_pair(self, red, grn):
        best, best_score = None, 0.0
        for r in red:
            for g in grn:
                if r['u'] <= g['u']:                       # 빨강이 우현(오른쪽)이어야 한다
                    continue
                big, small = max(r['면적'], g['면적']), min(r['면적'], g['면적'])
                if small <= 0 or big / small > self.a.ratio:   # 같은 게이트면 크기가 비슷하다
                    continue
                score = r['면적'] + g['면적']             # 가까울수록 크다
                if score > best_score:
                    best, best_score = (r, g), score
        return best

    # ── 내기 ────────────────────────────────────────────────────────────────
    def on_timer(self):
        fresh = (time.monotonic() - self.t_ok) <= self.a.hold and self.cmd is not None
        if self.cmd is not None:
            t = Twist()
            t.angular.z = float(self.cmd)
            self.pub_cmd.publish(t)
        f = Bool()
        f.data = bool(fresh)
        self.pub_flag.publish(f)

    def on_report(self):
        fresh = (time.monotonic() - self.t_ok) <= self.a.hold and self.cmd is not None
        if self.fx is None or self.yaw is None:
            self.get_logger().info('기다리는 중 — camera_info %s, odom %s'
                                   % ('OK' if self.fx else '없음', 'OK' if self.yaw is not None else '없음'))
            return
        cmd_ned = math.degrees(wrap(math.pi / 2 - self.cmd)) if self.cmd is not None else float('nan')
        self.get_logger().info('flag=%d  명령 선수각(NED) %6.1f deg  영상 %d장 중 쌍 %d  | %s'
                               % (fresh, cmd_ned, self.n_img, self.n_pair, self.last_note))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--min-area', type=int, default=80, help='이보다 작은 덩어리는 버린다 [px]')
    ap.add_argument('--ratio', type=float, default=3.0, help='한 쌍으로 볼 두 덩어리의 최대 면적 비')
    ap.add_argument('--hold', type=float, default=1.0, help='쌍을 놓친 뒤 마지막 방위를 유지할 시간 [s]')
    ap.add_argument('--alpha', type=float, default=0.5, help='방위 저역통과 계수 (1 = 거르지 않음)')
    ap.add_argument('--view', action='store_true', help='탐지 화면을 창으로 띄운다')
    ap.add_argument('--save', default=None, help='탐지 화면을 저장할 경로 앞부분 (예: /tmp/gate)')
    a, ros_args = ap.parse_known_args()
    if a.save:
        os.makedirs(os.path.dirname(a.save) or '.', exist_ok=True)

    rclpy.init(args=ros_args)
    node = GateFollower(a)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        #  끝낼 때 깃발을 내린다. Ctrl+C 를 받으면 rclpy 가 먼저 닫혀 못 보낼 수 있다 —
        #  그때는 Simulink 의 gate_timeout(0.5 s) 이 받친다
        try:
            f = Bool()
            f.data = False
            node.pub_flag.publish(f)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

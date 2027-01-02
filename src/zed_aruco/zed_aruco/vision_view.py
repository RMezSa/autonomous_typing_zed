"""Shows what the typing software sees: in a window, on /keyboard/vision and as one video per word.

A separate program on purpose: it only listens, so drawing can never slow down or change the arm.
"""
from collections import deque
import json
import time

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

from zed_aruco.find_keyboard import rough_homographies

CYAN, YELLOW, GREEN, RED, WHITE = (255, 220, 0), (0, 220, 255), (0, 230, 0), (60, 60, 255), (255, 255, 255)

WINDOW = 'What the software sees'


def text(im, s, at, color=WHITE, size=0.9):
    cv2.putText(im, s, at, cv2.FONT_HERSHEY_SIMPLEX, size, (0, 0, 0), 5, cv2.LINE_AA)
    cv2.putText(im, s, at, cv2.FONT_HERSHEY_SIMPLEX, size, color, 2, cv2.LINE_AA)


def project(K, pose, pts):
    """Points (x, y) in metres on the keyboard to pixels."""
    p = K @ (pose[:3, :2] @ np.asarray(pts, float).T + pose[:3, 3:4])
    return (p[:2] / p[2]).T


def box(x, y, w, h):
    return [[x - w/2, y - h/2], [x + w/2, y - h/2], [x + w/2, y + h/2], [x - w/2, y + h/2]]


def outline(im, px, color, thick=2):
    cv2.polylines(im, [np.round(px).astype(np.int32)], True, color, thick, cv2.LINE_AA)


def markers(im, corners, ids):
    for c, i in zip(corners, [] if ids is None else ids.ravel()):
        outline(im, c[0], CYAN, 3)
        text(im, f'id {i}', tuple(int(v) for v in c[0].min(0) - (0, 10)), CYAN, 0.7)


def found(im, K, case, rough, pose, score, points, n):
    """The moment the keyboard is found: the guess from the markers, and the answer from the photo."""
    lines = [(f'1. ArUco markers used: {n}', CYAN)]
    if rough is not None:
        w, h = 1000*np.array(case)
        px = cv2.perspectiveTransform(np.array([box(0, 0, w, h)]), rough)[0]
        outline(im, px, YELLOW)
        p = cv2.perspectiveTransform(np.zeros((1, 1, 2)), rough)[0, 0]
        ray = pose[:3, :3].T @ np.linalg.solve(K, [*p, 1.0])
        eye = -pose[:3, :3].T @ pose[:3, 3]
        off = (eye - ray*eye[2]/ray[2])[:2]
        lines.append((f'2. Guess from the markers alone: {1000*np.linalg.norm(off):.0f} mm off', YELLOW))
    outline(im, project(K, pose, box(0, 0, *case)), GREEN, 3)
    lines.append((f'3. Matched with the photo: {100*score:.0f}% alike, {points} points', GREEN))
    for i, (s, color) in enumerate(lines):
        text(im, s, (30, 110 + 40*i), color)


def following(im, K, keys, case, pose, target):
    """Every frame after that: the keys are followed, not the markers."""
    outline(im, project(K, pose, box(0, 0, *case)), GREEN, 3)
    for x, y in project(K, pose, [k[:2] for k in keys.values()]):
        cv2.circle(im, (int(x), int(y)), 2, GREEN, -1)
    if target and target['key'] in keys:
        k = keys[target['key']]
        outline(im, project(K, pose, box(*k)), YELLOW, 3)
        if target.get('land') is not None:       # where the finger would touch if it extended now
            a, b = project(K, pose, [target['land'], k[:2]]).round().astype(int)
            cv2.line(im, tuple(a), tuple(b), RED, 2, cv2.LINE_AA)
            cv2.drawMarker(im, tuple(a), RED, cv2.MARKER_CROSS, 22, 3)
            text(im, f"error {target['error']:.1f} mm", (30, 110), RED if target['error'] > 1.5 else GREEN, 1.2)


class VisionView(Node):
    def __init__(self):
        super().__init__('vision_view')
        self.declare_parameter('keymap', '')
        self.declare_parameter('record', '')       # folder for the videos; empty: do not save them
        self.declare_parameter('window', False)
        self.window = self.get_parameter('window').value
        with open(self.get_parameter('keymap').value) as f:
            k = json.load(f)
        self.keys, self.case, self.marker_size = k['keys'], k['case'], k['marker_size']
        self.folder, self.video, self.count = self.get_parameter('record').value, None, 0
        self.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.detector = cv2.aruco.DetectorParameters_create()
        self.detector.perspectiveRemovePixelPerCell = 8
        self.bridge, self.images, self.state = CvBridge(), deque(maxlen=12), None
        self.moment, self.hold = None, 0.0        # the picture of when the keyboard was found
        self.pub = self.create_publisher(Image, '/keyboard/vision', 2)
        self.create_subscription(Image, '/zed/image', self.images.append, qos_profile_sensor_data)
        self.create_subscription(String, '/keyboard/vision_state', self.on_state, 2)

    def nearest(self, stamp):
        return min(self.images, key=lambda m: abs(m.header.stamp.sec + m.header.stamp.nanosec*1e-9 - stamp))

    def on_state(self, m):
        if not self.images:
            return
        s, last = json.loads(m.data), self.state
        self.state = s
        if s['found'] and (not last or not last['found'] or last['found']['stamp'] != s['found']['stamp']):
            self.moment, self.hold = self.draw(s, s['found']), time.time() + 2.0
        im = self.moment if time.time() < self.hold else self.draw(s, None)
        self.pub.publish(self.bridge.cv2_to_imgmsg(im, 'bgr8'))
        self.record(s, im)
        if self.window:
            cv2.imshow(WINDOW, im)
            cv2.waitKey(1)

    def draw(self, s, found_now):
        K, track = np.array(s['K']), s['track']
        source = found_now or track
        m = self.nearest(source['stamp']) if source else self.images[-1]
        im = self.bridge.imgmsg_to_cv2(m, 'bgr8').copy()
        corners, ids, _ = cv2.aruco.detectMarkers(cv2.cvtColor(im, cv2.COLOR_BGR2GRAY), self.dictionary,
                                                  parameters=self.detector)
        markers(im, corners, ids)
        if found_now:
            pose, quads = np.array(found_now['pose']), [np.array(q, np.float32) for q in found_now['quads']]
            centre = project(K, pose, [[0, 0]])[0]
            rough = min(rough_homographies(quads, self.case, K, np.array(found_now['facing']), self.marker_size),
                        default=None, key=lambda H: np.linalg.norm(H[:2, 2]/H[2, 2] - centre))
            found(im, K, self.case, rough, pose, found_now['score'], found_now['points'], len(quads))
        elif track and track['pose']:
            following(im, K, self.keys, self.case, np.array(track['pose']), s['target'])
        elif track:
            text(im, 'keyboard not clear in this frame', (30, 110), RED)
        text(im, 'found the keyboard' if found_now else s['phase'], (30, 55), size=1.2)
        text(im, f"word: {s['word']}    typed: {s['typed']}", (30, im.shape[0] - 30), size=1.1)
        return cv2.resize(im, (960, 540), interpolation=cv2.INTER_AREA)

    def record(self, s, im):
        idle = s['phase'].startswith('waiting')
        if self.video and (idle or s['count'] != self.count):
            self.video.release()
            self.video = None
        if self.folder and not idle:
            if not self.video:
                self.count = s['count']
                self.video = cv2.VideoWriter(f'{self.folder}/vision_{self.count}.mp4',
                                             cv2.VideoWriter_fourcc(*'mp4v'), 10, (960, 540))
            self.video.write(im)


def main():
    cv2.setNumThreads(2)
    rclpy.init()
    rclpy.spin(VisionView())


if __name__ == '__main__':
    main()

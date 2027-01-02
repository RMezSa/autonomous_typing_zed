"""Types a launch key on an ArUco-framed keyboard, closing the loop on the camera.

1. Look: the markers show roughly where the keyboard is, and matching a photo of the keyboard shows
   exactly where. From then on follow the keys themselves, which the arm never hides completely.
2. Hover: send the arm near the key using that pose.
3. Align: on every frame, measure where the finger will land and where the key is, both in the
   same image, and let the PI loop close the gap. Camera mounting errors shift both, so they cancel.
4. Press: the arm holds still and the linear actuator extends until the fingertip feels the key.
   No contact means the key was not typed, and the word fails.

The actuator only understands out, in and stop, and nothing tells where it is. So it goes out until
contact or for a limited time, comes back for longer than it went out, and the camera checks it is in.
The arm node decides if anything may move (/keyboard/safety); this program only asks.
"""
from collections import deque
import json
import math
import threading
import time

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.duration import Duration
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, Empty, Float64, Float64MultiArray, String
import tf2_ros

from zed_aruco.find_keyboard import KeyboardTracker, find, pose_from_homography
from zed_aruco.pi_align import KI, KP, PIAlign

BASE, CAMERA, TIP = 'base', 'camera_optical_frame', 'finger_tip'
# Places to look from, in order, until the keyboard is found: arm goal and pitch in degrees.
# A tall keyboard hides different markers from each one.
LOOKS = (((0.42, 0.0, 0.20), 30.0),      # low, looking slightly up
         ((0.36, 0.0, 0.32), 0.0),       # farther back, looking down
         ((0.42, 0.0, 0.28), 20.0))      # level with the keyboard
FOLDED = (0.15, 0.0, 0.35)   # close to the body (HOME in arm_node). The first move passes through here, because
                             # the arm can start anywhere and going straight would stretch it into the keyboard
BACK_OFF = 0.10              # m. Stop this far in front of the first key, look again, and then go straight in
LOOK_TIME = 5.0              # seconds to try at each place
FACING_ARM = np.array([[0., 0, 1], [-1, 0, 0], [0, -1, 0]])   # upright keyboard in front of the arm, in the base frame
TIP_AHEAD = 0.208            # tip is roughly this far past the IK goal point
GLIDE_SPEED = 0.25          # m/s, average, for the moves between keys
GLIDE_MIN = 0.4             # seconds. Longer than one swing of the arm, so that starting and stopping do not shake it
TOO_CLOSE = 0.004            # m. Closer than this to the keys with the finger in: back off and look again
STANDOFF = 0.020             # finger travel from hover to the key surface
SIDE_ERROR = 0.035           # m. How far to one side the arm can be when it gets to a key. With the finger at a slant
                             # that also brings it closer to the keys, so it waits farther out
MAX_SLANT_DEG = 17.0         # more than this from straight at the keys, and the open gripper touches them first
DEPTH = 0.004                # extra travel past the key surface without a contact sensor
FINGER_SPEED = 0.020         # m/s, a guess. Measure it on the real actuator
FINGER_SLACK = 1.5           # keep pushing this much longer than that speed says, in case it is slower
RELEASE = 1.5                # seconds for the contact sensor to let go
HOLD = 0.1                   # seconds held down
SEARCH = 0.015               # keep looking for contact this far past it
FINGER_MAX = 0.055
HOVER_TOL = 0.0015
MAX_CORRECTIONS = 8
ALIGN_TOL = 0.0015           # finger-to-key distance, measured in the image
ALIGN_HOLD = 0.3             # seconds inside the tolerance before pressing. The arm can swing 3 to 4 times a
                             # second with its joints still, so a shorter time can catch it passing by
ALIGN_TIMEOUT = 30.0
ALIGN_TOL_MAX = 0.004        # if it cannot hold ALIGN_TOL, accept a little more as time passes. A key is 8 mm each way
ALIGN_PATIENCE = 5.0         # seconds before starting to accept more, and then to reach ALIGN_TOL_MAX
LOST_FOR = 3.0               # seconds without seeing the keyboard or the fingertip before looking again
RETRIES = 2                  # times to look again for one key
JUST_SEEN = 0.1              # seconds a sighting of the keyboard limits where it can be now
FINGER_RADIUS, FINGER_LENGTH = 0.004, 0.06
FINGER_ORANGE = 1.2         # how much redder than its surroundings the orange tip is: log of red over blue
FINGER_ORANGE_NO_BLUE = 0.6  # the same over green, for light with almost no blue. Too much sun hides this one
TIP_MEMORY = 30              # sightings of the fingertip to average
TIP_MIN = 5                  # sightings needed before trusting the memory alone
TIP_JUMP = 0.003             # m. A sighting farther than this from the memory is bad light, not the finger
TIP_OUT = 0.006              # m. Seen this far from where it is when in: the finger is about 1 cm out, or more


def orange(bgr):
    """Mask of what is much redder than its surroundings. Comparing cancels the colour of the light."""
    light = (bgr.astype(np.float32) / 255)**2.2 + 1e-3
    blue, _, usual = np.median(light.reshape(-1, 3), axis=0) - 1e-3
    other, more = (0, FINGER_ORANGE) if blue > 0.1*usual else (1, FINGER_ORANGE_NO_BLUE)
    red = np.log(light[..., 2] / light[..., other])
    return ((red - np.median(red) > more) & (light.max(2) > 0.004)).astype(np.uint8) * 255


class TypingError(Exception):
    pass


class Stopped(TypingError):
    """The arm node froze everything."""


class NotAligned(TypingError):
    """Could not line up with the key. Nothing was pressed, so it is safe to look again and retry."""


def to_matrix(tf):
    q, t = tf.transform.rotation, tf.transform.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    m = np.eye(4)
    m[:3, :3] = [[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                 [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                 [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]
    m[:3, 3] = [t.x, t.y, t.z]
    return m


class KeyTyper(Node):
    def __init__(self):
        super().__init__('key_typer')
        self.declare_parameter('keymap', '')
        self.declare_parameter('visual_servo', True)
        self.visual_servo = self.get_parameter('visual_servo').value
        self.declare_parameter('contact_sensor', True)   # False: push a fixed distance, unconfirmed
        self.contact_sensor = self.get_parameter('contact_sensor').value
        self.contact = False
        self.declare_parameter('max_slant_deg', MAX_SLANT_DEG)     # the limit without the gripper in the way is higher
        self.max_slant_deg = self.get_parameter('max_slant_deg').value
        self.declare_parameter('save_look', '')          # write the image used to find the keyboard here
        self.save_look = self.get_parameter('save_look').value
        # For vision_view, the program that draws what this one sees. Nothing here depends on it.
        self.phase, self.target, self.found = 'waiting for a word', None, None
        self.asked, self.typed, self.count, self.moved_last = '', '', 0, False     # moved_last: the last word ended well
        self.vision_pub = self.create_publisher(String, '/keyboard/vision_state', 2)
        self.create_timer(0.1, self.tell)
        self.declare_parameter('kp', KP)
        self.declare_parameter('ki', KI)
        self.declare_parameter('compensate_delay', True)
        self.kp, self.ki = self.get_parameter('kp').value, self.get_parameter('ki').value
        self.compensate_delay = self.get_parameter('compensate_delay').value
        with open(self.get_parameter('keymap').value) as f:
            k = json.load(f)
        self.keys, self.case, self.marker_size = k['keys'], k['case'], k['marker_size']
        self.face = cv2.imread(k['face'], cv2.IMREAD_GRAYSCALE)   # straight photo of the keyboard, 1 px per mm
        self.tracker, self.track = None, None    # track: (image, keyboard pose in the camera frame, camera pose)
        self.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.detector = cv2.aruco.DetectorParameters_create()
        self.detector.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.detector.perspectiveRemovePixelPerCell = 8   # default 4 loses small markers
        self.bridge, self.image, self.K, self.word = CvBridge(), None, None, None
        self.at = None      # last arm goal and pitch sent
        self.tip_offsets = deque(maxlen=TIP_MEMORY)     # seen minus modelled fingertip, in the camera frame
        self.buf = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.buf, self)
        self.goal_pub = self.create_publisher(Float64MultiArray, '/goal', 10)
        self.finger_pub = self.create_publisher(Float64, '/keyboard/finger', 10)
        self.safety, self.safety_time, self.image_time, self.finger_out = 'no arm node', 0.0, 0.0, None
        self.create_subscription(String, '/keyboard/safety', self.on_safety, 10)
        self.alive_pub = self.create_publisher(Empty, '/keyboard/alive', 10)
        self.create_timer(0.1, self.alive)
        self.status_pub = self.create_publisher(String, '/keyboard/typing_status', 10)
        self.create_subscription(Image, '/zed/image', self.on_image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/zed/camera_info', self.on_info, qos_profile_sensor_data)
        self.create_subscription(String, '/keyboard/launch_key', self.on_word, 10)
        self.create_subscription(Bool, '/keyboard/contact_pressed', self.on_contact, 10)

    def on_image(self, m):
        self.image, self.image_time = m, time.time()

    def on_safety(self, m):
        self.safety, self.safety_time = m.data, time.time()

    def alive(self):
        """Tell the arm node that this program runs and still sees. When it stops hearing it, it freezes."""
        if time.time() - self.image_time < 1.0:
            self.alive_pub.publish(Empty())

    def check(self):
        if time.time() - self.safety_time > 2.0:
            raise Stopped('the arm node is silent')
        if self.safety != 'go':
            raise Stopped(self.safety)

    def wait(self, seconds):
        """Sleep, unless everything was stopped. Every wait while typing goes through here."""
        end = time.time() + seconds
        while True:
            self.check()
            left = end - time.time()
            if left <= 0:
                return
            time.sleep(min(left, 0.02))

    def on_info(self, m):
        self.K = np.array(m.k).reshape(3, 3)

    def on_contact(self, m):
        self.contact = m.data

    def on_word(self, m):
        self.word = m.data.lower()

    def status(self, s):
        self.status_pub.publish(String(data=s))

    def tf(self, frame, stamp=None):
        return to_matrix(self.buf.lookup_transform(BASE, frame, stamp or Time()))

    def move(self, goal, pitch_deg=0.0):
        self.check()
        self.at = np.array([*goal, pitch_deg], float)
        self.goal_pub.publish(Float64MultiArray(data=[float(v) for v in goal] + [0.0, float(pitch_deg)]))

    def glide(self, goal, pitch_deg=0.0):
        """Move there speeding up and slowing down gently: a sudden stop can swing the finger into the keys."""
        start, end = self.at, np.array([*goal, pitch_deg], float)
        if start is not None:            # where the arm is before the first move is not known as a goal
            seconds, began = GLIDE_MIN + np.linalg.norm(end[:3] - start[:3]) / GLIDE_SPEED, time.time()
            while (u := (time.time() - began) / seconds) < 1:
                now = start + u*u*(3 - 2*u) * (end - start)
                self.move(now[:3], now[3])
                self.wait(0.02)
        self.move(goal, pitch_deg)

    def settle(self, frame, timeout=12.0):
        """Wait until the frame stops moving; return its pose."""
        self.wait(0.25)
        last, still, end = self.tf(frame), 0, time.time() + timeout
        while time.time() < end:
            self.wait(0.05)
            now = self.tf(frame)
            still = still + 1 if np.linalg.norm(now[:3, 3]-last[:3, 3]) < 1e-4 else 0
            last = now
            if still >= 4:
                return now
        raise TypingError('arm did not settle')

    def finger(self, order):
        """1: out, -1: in, 0: stop."""
        self.finger_pub.publish(Float64(data=float(order)))

    def finger_in(self, seconds):
        """Bring the finger in. Longer than needed does no harm: the actuator stops at its end."""
        for extra in (0.0, 1.0, 1.0):
            self.finger(-1)
            self.wait(seconds + extra)
            self.finger(0)
            self.wait(0.15)
            if not self.seen_out():
                self.finger_out = False
                return
        raise TypingError('the finger did not come back in')

    def seen_out(self):
        """True if the camera clearly shows the fingertip away from where it is when it is in."""
        if len(self.tip_offsets) < TIP_MIN:
            return False
        m = self.image
        model = self.tip_model(m.header.stamp)
        seen = None if model is None else self.tip_in_camera(self.bridge.imgmsg_to_cv2(m, 'bgr8'), model)
        return seen is not None and np.linalg.norm(seen - model[:3, 3] - np.median(self.tip_offsets, axis=0)) > TIP_OUT

    def find_markers(self, gray):
        corners, ids, _ = cv2.aruco.detectMarkers(gray, self.dictionary, parameters=self.detector)
        # Other 4x4 markers on the field are farther away, so the keyboard's are the biggest.
        found = sorted((c.reshape(4, 2) for c in corners), key=cv2.contourArea, reverse=True)
        return found[:4]

    def follow(self):
        """Keep the keyboard pose up to date on every frame, also while the arm moves."""
        done = None
        while rclpy.ok():
            m, track = self.image, self.track
            if track is None or m is done:
                time.sleep(0.003)
                continue
            done = m
            try:
                camera = self.camera_at(m.header.stamp)
            except tf2_ros.TransformException:
                continue
            last_seen = self.last_seen
            guess = np.linalg.inv(camera) @ last_seen[1] @ last_seen[0]
            # Only for a moment: the arm swings in ways the joints do not show, so an old sighting proves nothing.
            age = (Time.from_msg(m.header.stamp) - Time.from_msg(last_seen[2])).nanoseconds*1e-9
            just_seen = age < JUST_SEEN and np.linalg.norm(camera[:3, 3] - last_seen[1][:3, 3]) < 0.03
            pose, _ = self.tracker.track(self.bridge.imgmsg_to_cv2(m, 'mono8'), guess, just_seen)
            if self.track is not track:        # look() started over meanwhile
                continue
            if pose is not None:
                self.last_seen = pose, camera, m.header.stamp
            self.track = m, pose, camera

    def camera_at(self, stamp):
        return to_matrix(self.buf.lookup_transform(BASE, CAMERA, Time.from_msg(stamp), Duration(seconds=0.3)))

    def project(self, p):
        q = self.K @ p
        return q[:2] / q[2]

    def tip(self, bgr, model):
        """Fingertip in the camera frame, or None while it has never been seen well.

        The camera and the finger ride on the same link, so the error of the model stays the same.
        Average it, and keep using it when the light hides the colour of the finger.
        """
        seen, known = self.tip_in_camera(bgr, model), len(self.tip_offsets) >= TIP_MIN
        usual = np.median(self.tip_offsets, axis=0) if known else None
        if seen is not None and (not known or np.linalg.norm(seen - model[:3, 3] - usual) < TIP_JUMP):
            self.tip_offsets.append(seen - model[:3, 3])
        return model[:3, 3] + np.median(self.tip_offsets, axis=0) if len(self.tip_offsets) >= TIP_MIN else None

    def tip_in_camera(self, bgr, model):
        """Correct the modelled fingertip position with where the image really shows it, or None.

        Draw the finger where the model expects it, find the orange one, and compare the same
        point (the far end) in both. The distance to the tip comes from the model.
        """
        tip, axis = model[:3, 3], model[:3, 2]
        rim = [tip + FINGER_RADIUS*(math.cos(a)*model[:3, 0] + math.sin(a)*model[:3, 1]) - b*axis
               for a in np.linspace(0, 2*math.pi, 24) for b in (0, FINGER_LENGTH)]
        rim = np.array([self.project(p) for p in rim])
        lo = np.maximum(rim.min(0) - 60, 0).astype(int)
        hi = np.minimum(rim.max(0) + 60, (bgr.shape[1], bgr.shape[0])).astype(int)
        if (hi - lo < 20).any():
            return None
        seen = orange(bgr[lo[1]:hi[1], lo[0]:hi[0]])
        n, labels, stats, _ = cv2.connectedComponentsWithStats(seen)
        if n < 2:
            return None
        big = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
        drawn = np.zeros_like(seen)
        cv2.fillConvexPoly(drawn, cv2.convexHull((rim - lo).round().astype(np.int32)), 255)
        if not 0.5 < stats[big, cv2.CC_STAT_AREA] / cv2.countNonZero(drawn) < 1.5:
            return None
        along = self.project(tip) - self.project(tip - 0.03*axis)
        along /= np.linalg.norm(along)
        across = np.array([-along[1], along[0]])

        def far_end(mask):
            pts = np.argwhere(mask)[:, ::-1].astype(float)
            u, v = pts @ along, pts @ across
            # The middle of a long stretch: a red letter that touches the finger hardly moves it.
            return u.max() * along + np.median(v[u > u.max() - 40]) * across

        px = self.project(tip) + far_end(labels == big) - far_end(drawn > 0)
        ray = np.linalg.solve(self.K, [px[0], px[1], 1.0])
        return ray / np.linalg.norm(ray) * np.linalg.norm(tip)

    def tip_model(self, stamp):
        """Modelled finger pose in the camera frame when the image was taken."""
        end = time.time() + 0.5
        while True:
            try:
                return to_matrix(self.buf.lookup_transform(CAMERA, TIP, Time.from_msg(stamp)))
            except tf2_ros.ExtrapolationException:
                if time.time() > end:
                    return None
                time.sleep(0.005)

    def unseen_motion(self, goal, ref_goal, ref_tip, stamp):
        """Motion already commanded that had not happened yet when the image was taken.

        ref_goal and ref_tip are a goal and the tip position once the arm had stopped there. Moving
        the goal sideways turns the whole arm, so the tip, being farther out, moves more.
        """
        side = np.array([-ref_goal[1], ref_goal[0], 0]) / math.hypot(ref_goal[0], ref_goal[1])
        lever = math.hypot(ref_tip[0], ref_tip[1]) / math.hypot(ref_goal[0], ref_goal[1])
        moved = goal - ref_goal
        return ref_tip + moved + (lever - 1)*(moved @ side)*side - self.tf(TIP, Time.from_msg(stamp))[:3, 3]

    def align(self, goal, label):
        """PI loop on the camera. Return the distance from the tip to the panel once aligned.

        The camera shows every move late. Without compensation the loop corrects the same error
        again and hunts, so the motion that is still on its way is subtracted from the error.
        """
        ref_goal, ref_tip, commanded = goal, self.tf(TIP)[:3, 3], time.time()
        began = time.time()
        pi, inside, seen = PIAlign(self.kp, self.ki), None, self.image.header.stamp     # inside: since when
        key, trace, lost, end = np.array(self.keys[label][:2]), [], 0, time.time() + ALIGN_TIMEOUT
        last_good = time.time()
        while time.time() < min(end, last_good + LOST_FOR):
            m, board, _ = self.track
            if m.header.stamp == seen:
                self.wait(0.003)
                continue
            seen = m.header.stamp
            bgr = self.bridge.imgmsg_to_cv2(m, 'bgr8')
            model = self.tip_model(seen)
            tip = None if board is None or model is None else self.tip(bgr, model)
            if tip is None:          # never move or press on a frame that does not show both
                inside, lost, blind = None, lost + 1, 'keyboard' if board is None else 'fingertip'
                continue
            last_good = time.time()
            axis, normal = model[:3, 2], board[:3, 2]
            gap = normal @ (board[:3, 3] - tip) / (normal @ axis)
            if gap < TOO_CLOSE:
                raise NotAligned(f'fingertip {1000*gap:.0f} mm from the keys while lining up with {label}')
            land = (board[:3, :3].T @ (tip + gap*axis - board[:3, 3]))[:2]
            error = key - land
            trace.append(round(1000*float(np.linalg.norm(error)), 1))
            self.target = {'key': label, 'land': land.tolist(), 'error': trace[-1]}
            now = seen.sec + seen.nanosec*1e-9
            late = min(max(time.time() - began - ALIGN_PATIENCE, 0) / ALIGN_PATIENCE, 1)
            tolerance = ALIGN_TOL + late*(ALIGN_TOL_MAX - ALIGN_TOL)
            inside = (inside or now) if np.linalg.norm(error) < tolerance else None
            if inside and now - inside >= ALIGN_HOLD:
                self.get_logger().info(f'{label}: error per frame {trace} mm, lost {lost}, gap {1000*gap:.1f} mm, took {time.time()-began:.1f} s')
                return gap
            to_base = self.tf(CAMERA)[:3, :3] @ board[:3, :2]
            if self.compensate_delay:
                if time.time() - commanded > 0.6:      # stopped: start again from where the arm really is
                    ref_goal, ref_tip = goal, self.tf(TIP, Time.from_msg(seen))[:3, 3]
                error = error - to_base.T @ self.unseen_motion(goal, ref_goal, ref_tip, seen)
            dx, dy = pi.step(error, now)
            if dx or dy:
                goal, commanded = goal + to_base @ [dx, dy], time.time()
                self.move(goal)
        why = f', {lost} frames lost, last without the {blind}' if lost else ''
        raise NotAligned(f'could not align with {label}: error per frame {trace[-8:]} mm{why}')

    def released(self):
        """Give the contact sensor a moment to let go."""
        end = time.time() + RELEASE
        while self.contact and time.time() < end:
            self.wait(0.02)
        return not self.contact

    def push(self, gap, label):
        """Push the key: out until the fingertip feels it, hold, and back in."""
        if not self.released():
            raise TypingError(f'contact before pressing {label}: too close, or the sensor is stuck')
        reach = min(gap + (SEARCH if self.contact_sensor else DEPTH), FINGER_MAX)
        self.finger_out, began, touched = True, time.time(), False
        self.finger(1)
        longest = reach / FINGER_SPEED * (FINGER_SLACK if self.contact_sensor else 1)
        while time.time() - began < longest and not touched:
            self.wait(0.002)
            touched = self.contact_sensor and self.contact
        self.finger(0)
        out = time.time() - began
        self.wait(HOLD)
        self.finger_in(1.5*out + 0.2)
        if self.contact_sensor and not touched:
            raise TypingError(f'no contact with {label} after pushing for {out:.1f} s')
        if touched and not self.released():
            raise TypingError(f'the sensor still feels {label} with the finger in')
        self.get_logger().info(f'{label}: pressed after {out:.2f} s, camera said {1000*gap:.1f} mm')

    def look(self):
        """Find the keyboard, start following it and return its pose in the arm base frame."""
        self.track, seen, end = None, self.image.header.stamp, time.time() + LOOK_TIME
        self.tracker = self.tracker or KeyboardTracker(self.face, self.K)
        most, score = 0, 0.0
        while time.time() < end:
            m = self.image
            if m.header.stamp == seen:
                self.wait(0.02)
                continue
            seen = m.header.stamp
            gray = self.bridge.imgmsg_to_cv2(m, 'mono8')
            if self.save_look:
                cv2.imwrite(self.save_look, gray)
            quads = self.find_markers(gray)
            most = max(most, len(quads))
            if not quads:
                continue
            camera = self.camera_at(seen)
            facing = camera[:3, :3].T @ FACING_ARM
            H, s = find(gray, quads, self.face, self.case, self.K, facing, self.marker_size)
            score = max(score, s)
            if H is None:
                continue
            pose, points = self.tracker.track(gray, pose_from_homography(H, self.K))
            if pose is not None:
                self.last_seen = pose, camera, seen
                self.track = m, pose, camera
                self.found = m, quads, facing, pose, float(s), int(points)
                self.get_logger().info(f'keyboard found with {len(quads)} markers, photo match {s:.2f}, {points} points')
                return camera @ pose
        raise TypingError(f'keyboard not found: saw {most} markers, photo match {score:.2f}')

    def aim(self, board, label, away):
        """Where the key is, and the arm goal that leaves the fingertip about this far in front of it."""
        x, y = self.keys[label][:2]
        key = (board @ [x, y, 0, 1])[:3]
        r = math.hypot(key[0], key[1])
        scale = (r - TIP_AHEAD - away) / r
        return key, np.array([key[0]*scale, key[1]*scale, key[2]])

    def check_place(self, board, word):
        """Refuse, before touching anything, if the arm stands too far to one side of the keyboard.

        Where the rover points does not matter, because the base of the arm turns. Only where it stands.
        """
        side = float(-board[:3, 3] @ board[:3, 0])        # the arm's base, to the right of the middle of the keyboard
        away = float(board[:3, 3] @ board[:3, 2])
        slant = max(abs(math.degrees(math.atan2(self.keys[c][0] - side, away))) for c in word)
        self.get_logger().info(f'the arm stands {100*away:.0f} cm away and {100*abs(side):.0f} cm to the '
                               f"{'right' if side > 0 else 'left'}, finger up to {slant:.0f} degrees from straight")
        if slant > self.max_slant_deg:
            raise TypingError(f"move the rover {100*abs(side):.0f} cm to the {'left' if side > 0 else 'right'}: "
                              f'the finger would come in {slant:.0f} degrees from straight')

    def approach(self, board, label):
        """Stop in front of the key and return where the keyboard is seen from there.

        From the looking place the finger would come in sideways and brush the keys. And loose joints
        move the arm by centimetres between both places, so the first answer is not good enough.
        """
        self.phase, self.target = f'going to  {label}', {'key': label}
        self.glide(self.aim(board, label, BACK_OFF)[1])
        self.settle(TIP)
        still, end = Time.from_msg(self.image.header.stamp), time.time() + LOST_FOR
        while time.time() < end:
            m, pose, camera = self.track
            if pose is not None and Time.from_msg(m.header.stamp) > still:
                return camera @ pose
            self.wait(0.02)
        raise TypingError('lost the keyboard on the way to it')

    def press(self, board, label):
        self.phase, self.target = f'going to  {label}', {'key': label}
        key, goal = self.aim(board, label, STANDOFF)
        straight = min(1.0, float(key[:2] @ board[:2, 2]) / math.hypot(key[0], key[1]))      # cosine of the slant
        standoff = STANDOFF + SIDE_ERROR * math.sqrt(1 - straight**2) / straight
        key, goal = self.aim(board, label, standoff)
        for _ in range(MAX_CORRECTIONS):
            self.glide(goal)
            tip = self.settle(TIP)
            # The finger moves along the tool axis, so hover on that line through the key.
            miss = key - standoff * tip[:3, 2] - tip[:3, 3]
            if np.linalg.norm(miss) < (0.005 if self.visual_servo else HOVER_TOL):
                break
            goal = goal + miss
        else:
            raise TypingError(f'could not reach {label}: {1000*np.linalg.norm(miss):.1f} mm off')
        gap = standoff
        if self.visual_servo:
            self.phase = f'lining up with  {label}'
            gap = self.align(goal, label)
            tip = self.settle(TIP)
            if not 0.005 < gap < 0.050:
                raise TypingError(f'panel is {1000*gap:.0f} mm from the finger')
        self.phase = f'pressing  {label}'
        self.push(gap, label)
        # Remember where the key really was, so the next key starts close.
        if self.visual_servo:
            board[:3, 3] += tip[:3, 3] + gap*tip[:3, 2] - key

    def type_word(self, word):
        word = ['space' if c == ' ' else c for c in word.strip()]
        missing = sorted({c for c in word if c not in self.keys})
        if missing or not word:          # say so before the arm moves
            raise TypingError(f"this keyboard has no key for {' '.join(missing)}" if missing else 'empty word')
        if self.finger_out is not False:      # never move the arm with the finger out
            self.finger_in(1.5*FINGER_MAX / FINGER_SPEED)
        board = self.find_keyboard(word[0])
        self.check_place(board, word)
        for i, c in enumerate(word):
            self.typed = ''.join(k if len(k) == 1 else ' ' for k in word[:i])
            for tries_left in range(RETRIES, -1, -1):
                try:
                    self.press(board, c)
                    break
                except NotAligned as e:
                    if not tries_left:
                        raise
                    self.get_logger().info(f'{e}. Looking again')
                    board = self.find_keyboard(c)

    def find_keyboard(self, label):
        """Look from each place until the keyboard is found, and stop in front of this key.

        Return the pose of the keyboard in the arm base frame.
        """
        for i, (goal, pitch) in enumerate(LOOKS):
            self.track, self.target, self.phase = None, None, 'looking for the keyboard'
            if self.at is None:
                self.move(FOLDED)
                self.settle(CAMERA)
                self.move(goal, pitch)
            else:
                self.glide(goal, pitch)
            self.settle(CAMERA)
            try:
                return self.approach(self.look(), label)
            except Stopped:
                raise
            except TypingError as e:
                self.get_logger().info(f'place {i + 1}: {e}')
                if i == len(LOOKS) - 1:
                    raise

    def tell(self):
        """What a viewer needs to draw: numbers only, so it costs the control loop almost nothing."""
        if self.K is None or not self.vision_pub.get_subscription_count():
            return
        track, found, target = self.track, self.found, self.target
        stamp = lambda m: m.header.stamp.sec + m.header.stamp.nanosec*1e-9
        self.vision_pub.publish(String(data=json.dumps({
            'phase': self.phase, 'word': self.asked, 'typed': self.typed, 'count': self.count, 'K': self.K.tolist(),
            'target': target, 'track': track and {
                'stamp': stamp(track[0]), 'pose': None if track[1] is None else track[1].tolist()},
            'found': found and {'stamp': stamp(found[0]), 'quads': [q.tolist() for q in found[1]],
                                'facing': found[2].tolist(), 'pose': found[3].tolist(),
                                'score': found[4], 'points': found[5]}})))

    def work(self):
        while rclpy.ok() and not (self.image and self.K is not None and self.buf.can_transform(BASE, TIP, Time())):
            time.sleep(0.2)
        while rclpy.ok():
            word, self.word = self.word, None
            if word is None:
                self.status('ready')
                time.sleep(0.1)
                continue
            self.typed, self.count = '', self.count + 1
            self.asked = word
            self.at, self.finger_out = (self.at, self.finger_out) if self.count > 1 and self.moved_last else (None, None)
            self.moved_last = False
            try:
                self.check()
                self.type_word(word)
                self.moved_last = True
                self.typed = word
                self.status('done' if self.contact_sensor else 'done, not confirmed')
            except (TypingError, tf2_ros.TransformException) as e:
                self.status(f'fail: {e}')
            self.phase, self.target = 'waiting for a word', None
            time.sleep(0.3)


def main():
    rclpy.init()
    node = KeyTyper()
    threading.Thread(target=node.work, daemon=True).start()
    threading.Thread(target=node.follow, daemon=True).start()
    ex = MultiThreadedExecutor(3)
    ex.add_node(node)
    ex.spin()


if __name__ == '__main__':
    main()

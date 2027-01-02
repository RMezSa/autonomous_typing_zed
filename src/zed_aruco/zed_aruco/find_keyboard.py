"""Find the keyboard with the markers, then follow the keys themselves.

The rules only promise markers "by the corners", so their exact place, angle and numbers are unknown,
and a tall keyboard hides them from some angles. They only show roughly where the keyboard is.
A straight photo of the keyboard (the face), matched to the camera image, gives its exact pose.
"""
from itertools import permutations

import cv2
import numpy as np

MM = 1000            # the face photo and the flattened view use 1 pixel per millimetre
MARGIN = 45          # mm searched around the rough position
MIN_SCORE = 0.7      # below this, the photo does not match what the camera sees (real keyboard in the sun: 0.73)
MIN_LEAD = 0.05      # and how much better than any other position, which is usually one key away

MARKER_PX = 3.0      # how far off a marker corner can be in the image


def _flat(im):
    """Keep the pattern of the keys, drop slow changes of light and very bright or dark spots."""
    im = cv2.GaussianBlur(60*np.log1p(im.astype(np.float32)), (0, 0), 1.2)    # log: a shadow only shifts it
    mean = cv2.GaussianBlur(im, (0, 0), 12)
    dev = np.sqrt(cv2.GaussianBlur((im - mean)**2, (0, 0), 12)) + 4
    return np.clip((im - mean) / dev, -1.5, 1.5)


def rough_homographies(quads, size, K, facing, marker):
    """Keyboard plane (mm) to image, best guess first, from 1 to 4 markers near the corners of the case.

    Least squares on three facts: every marker is a square of known size lying on one plane (sharp,
    a fraction of a pixel), it is within a couple of centimetres of its usual spot (loose), and the
    keyboard faces the arm within some degrees (loose; facing is that rotation in the camera frame).
    With markers missing, which corner each one belongs to is a guess, so return the best two, or
    all four with a single marker. The photo of the keyboard decides, and it has to be a clear match.
    """
    if len(quads) == 4:
        c = [q.mean(0) for q in quads]
        upper = sorted(sorted(range(4), key=lambda i: c[i][1])[:2], key=lambda i: c[i][0])
        lower = sorted(set(range(4)) - set(upper), key=lambda i: -c[i][0])
        return [_fit([quads[i] for i in upper + lower], [0, 1, 2, 3], size, K, facing, marker)[0]]
    fits = [_fit(quads, list(spots), size, K, facing, marker) for spots in permutations(range(4), len(quads))]
    return [H for H, cost in sorted(fits, key=lambda f: f[1])[:4 if len(quads) == 1 else 2] if np.isfinite(cost)]


def _fit(quads, spots, size, K, facing, marker):
    """quads[i] is the marker at corner spots[i], clockwise from the upper left. Return (homography, cost)."""
    n = len(quads)
    quads = [q.astype(np.float64) for q in quads]
    w, h, half = size[0]/2 + 0.015, size[1]/2, marker/2
    usual = np.array([[-w, -h], [w, -h], [w, h], [-w, h]])[spots]
    corners = half*np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]])
    r0 = cv2.Rodrigues(facing)[0].ravel()
    middle = np.mean(quads, axis=(0, 1))
    far = K[0, 0]*marker / np.mean([np.linalg.norm(q - np.roll(q, 1, 0), axis=1).max() for q in quads])
    t0 = far*np.linalg.solve(K, [*middle, 1]) - facing[:, :2] @ usual.mean(0)

    def plane(x):
        R = cv2.Rodrigues(x[:3])[0]
        return K @ np.column_stack([R[:, 0], R[:, 1], x[3:6]])

    def turned(a):
        return np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])

    def residual(x):
        H, out = plane(x), []
        for q, (u, v, a) in zip(quads, x[6:].reshape(n, 3)):
            pts = corners @ turned(a).T + [u, v]
            uvw = np.column_stack([pts, np.ones(4)]) @ H.T
            out.append(((uvw[:, :2]/uvw[:, 2:] - q) / MARKER_PX).ravel())
        out.append(((x[6:].reshape(n, 3)[:, :2] - usual) / 0.012).ravel())
        out.append((x[:3] - r0) / 0.15)
        return np.concatenate(out)

    back, start = np.linalg.inv(plane(np.r_[r0, t0])), []
    for q, (u, v) in zip(quads, usual):
        e = cv2.perspectiveTransform(q[None], back)[0]
        start += [u, v, np.arctan2(*(e[1] - e[0])[::-1])]
    x = np.r_[r0, t0, start]
    for _ in range(12):
        f = residual(x)
        J = np.column_stack([(residual(x + d) - f) / 1e-6 for d in 1e-6*np.eye(len(x))])
        step = np.linalg.lstsq(J, -f, rcond=None)[0]
        x = x + step
        if np.linalg.norm(step) < 1e-7:
            break
    H = plane(x) @ np.diag([1/MM, 1/MM, 1])
    cost = float(np.sum(residual(x)**2))
    return H, cost if x[5] > 0 and np.isfinite(cost) else np.inf


def find(gray, quads, face, size, K, facing, marker=0.02):
    """Return (homography from keyboard mm, centred, to the image, or None if unclear; match score 0..1)."""
    fits = [f for rough in rough_homographies(quads, size, K, facing, marker) for f in _match(gray, rough, face)]
    if not fits:
        return None, 0.0
    h, w = face.shape
    middle = np.array([[[(w - 1)/2, (h - 1)/2]]])
    score, F = max(fits, key=lambda f: f[0])

    def away(G):        # how far another answer puts the keyboard from the best one, in mm
        return np.linalg.norm(cv2.perspectiveTransform(cv2.perspectiveTransform(middle, G), np.linalg.inv(F)) - middle)

    second = max([s for s, G in fits if away(G) > 8], default=0.0)
    if score < MIN_SCORE or score - second < MIN_LEAD:
        return None, score
    return F @ np.array([[1, 0, (w - 1)/2], [0, 1, (h - 1)/2], [0, 0, 1]]), score


def _match(gray, H, face, tries=6):
    """Slide, turn and scale the photo around the rough position, then refine the best few places.

    Return [(score, homography from face pixels to the image)].
    """
    h, w = face.shape
    W2, H2 = w + 2*MARGIN, h + 2*MARGIN
    centre = np.array([[1, 0, -(W2 - 1)/2], [0, 1, -(H2 - 1)/2], [0, 0, 1]])
    tmpl, maps, views = _flat(face), [], []
    for turn in np.radians(np.arange(-6, 6.1, 2)):
        for grow in (0.98, 1.03, 1.08, 1.13):      # the keys are closer to the camera than the markers
            c, s = np.cos(turn)*grow, np.sin(turn)*grow
            A = H @ np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]) @ centre
            view = _flat(cv2.warpPerspective(gray, A, (W2, H2), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP))
            maps.append(cv2.matchTemplate(view, tmpl, cv2.TM_CCOEFF_NORMED))
            views.append(A)
    maps, fits = np.array(maps), []
    best = maps.max(0)
    for _ in range(tries):
        _, _, _, (x, y) = cv2.minMaxLoc(best)
        F = views[int(maps[:, y, x].argmax())] @ np.array([[1, 0, x], [0, 1, y], [0, 0, 1]])
        cv2.circle(best, (x, y), 8, -1.0, -1)
        view = _flat(cv2.warpPerspective(gray, F, (w, h), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP))
        try:
            score, warp = cv2.findTransformECC(tmpl, view, np.eye(3, dtype=np.float32), cv2.MOTION_HOMOGRAPHY,
                                               (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 60, 1e-5), None, 5)
        except cv2.error:
            continue
        fits.append((float(score), F @ warp))
    return fits


def pose_from_homography(H, K):
    """Keyboard pose in the camera frame (4x4, metres) from a homography in keyboard mm."""
    A = np.linalg.inv(K) @ H @ np.diag([MM, MM, 1])
    A /= (np.linalg.norm(A[:, 0]) + np.linalg.norm(A[:, 1])) / 2 * np.sign(A[2, 2])
    u, _, v = np.linalg.svd(np.column_stack([A[:, 0], A[:, 1], np.cross(A[:, 0], A[:, 1])]))
    pose = np.eye(4)
    pose[:3, :3], pose[:3, 3] = u @ v, A[:, 2]
    return pose


class KeyboardTracker:
    """Follow the keys: slide the whole photo to the right key, then refine with optical flow.

    Every frame is compared with the photo and not with the previous frame, so errors do not add up.
    RANSAC ignores whatever the finger or the gripper covers.
    """
    MIN_POINTS = 40
    MAX_FLOW = 0.006     # m. Keys repeat every 19 mm, so flow alone could lock onto the next key
    MAX_SLIDE = 0.012    # m. Less than one key: how far it can really have moved if it was just seen
    SETTLED = 0.001      # m. Repeat until the answer stops moving; a bad fit never does
    SEARCH = 80          # mm searched around the guess, which is off when joints are loose or the arm swings.
                         # Too small is worse than slow: with the real spot outside, it can take the next key
    MIN_PEAK = 0.25      # how well the photo must match there (low, because the arm covers part of it)
    MIN_LEAD = 0.05      # and how much better than anywhere else. At 0.03 it once took the next key

    def __init__(self, face, K):
        self.K, (self.h, self.w) = K.astype(float), face.shape
        self.photo = self._prepare(face)
        self.points = cv2.goodFeaturesToTrack(self.photo, 400, 0.02, 6)
        self.centre = np.array([(self.w - 1)/2, (self.h - 1)/2])
        self.object = np.column_stack([(self.points[:, 0] - self.centre)/MM, np.zeros(len(self.points))])

    @staticmethod
    def _prepare(im):
        return np.clip(128 + 80*_flat(im), 0, 255).astype(np.uint8)

    def track(self, gray, guess, just_seen=False):
        """Return (pose in the camera frame or None, points used), starting from a close guess.

        just_seen: the keyboard was followed until here and the arm has hardly moved, so the guess is
        much closer than one key and may be used even if the arm covers too much for a clear match.
        """
        first = guess
        guess = self._search(gray, guess)
        if guess is None and just_seen:
            guess = first
        for _ in range(4 if guess is not None else 0):
            pose, n = self._flow(gray, guess)
            if pose is None:
                return None, n
            if np.linalg.norm(pose[:3, 3] - guess[:3, 3]) < self.SETTLED:
                slid = np.linalg.norm((first[:3, :3].T @ (pose[:3, 3] - first[:3, 3]))[:2])
                return (pose if not just_seen or slid < self.MAX_SLIDE else None), n
            guess = pose
        return None, 0

    def _homography(self, pose, margin=0):
        """From pixels of the flattened view (1 per mm) to the image."""
        return self.K @ np.column_stack([pose[:3, 0]/MM, pose[:3, 1]/MM, pose[:3, 3]]) \
            @ np.array([[1, 0, -self.centre[0] - margin], [0, 1, -self.centre[1] - margin], [0, 0, 1]])

    def _search(self, gray, guess):
        """Slide the whole photo around the guess. Return the better guess or None."""
        m = self.SEARCH
        view = cv2.warpPerspective(gray, self._homography(guess, m), (self.w + 2*m, self.h + 2*m),
                                   flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP)
        scores = cv2.matchTemplate(self._prepare(view), self.photo, cv2.TM_CCOEFF_NORMED)
        _, peak, _, at = cv2.minMaxLoc(scores)
        cv2.circle(scores, at, 8, -1.0, -1)
        self.peak, self.lead = peak, peak - float(scores.max())
        if peak < self.MIN_PEAK or self.lead < self.MIN_LEAD:
            return None
        better = guess.copy()
        better[:3, 3] += guess[:3, :2] @ ((np.array(at) - m) / MM)
        return better

    def _flow(self, gray, guess):
        H = self._homography(guess)
        view = cv2.warpPerspective(gray, H, (self.w, self.h), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP)
        moved, ok, _ = cv2.calcOpticalFlowPyrLK(self.photo, self._prepare(view), self.points, None,
                                                winSize=(17, 17), maxLevel=2)
        ok = ok.ravel() == 1
        if ok.sum() < self.MIN_POINTS:
            return None, int(ok.sum())
        px, obj = cv2.perspectiveTransform(moved[ok].astype(float), H), self.object[ok]
        _, used = cv2.findHomography(obj[:, :2], px, cv2.RANSAC, 1.5)
        used = np.zeros(0) if used is None else np.flatnonzero(used)
        if len(used) < self.MIN_POINTS:
            return None, len(used)
        # Refine from the guess. Solving from nothing can return the mirror tilt, because a flat
        # keyboard leaning one way looks almost like one leaning the other way.
        r, t = cv2.solvePnPRefineLM(obj[used], px[used], self.K, None, cv2.Rodrigues(guess[:3, :3])[0],
                                    guess[:3, 3:4].copy())
        pose = np.eye(4)
        pose[:3, :3], pose[:3, 3] = cv2.Rodrigues(r)[0], t.ravel()
        slid = (guess[:3, :3].T @ (pose[:3, 3] - guess[:3, 3]))[:2]
        return (pose if np.linalg.norm(slid) < self.MAX_FLOW else None), len(used)

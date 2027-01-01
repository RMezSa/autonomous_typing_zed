"""Find the keyboard itself, and from it where the markers really are.

The rules only promise markers "by the corners", so their exact place, angle and numbers are unknown.
They show roughly where the keyboard is. A straight photo of the keyboard (the face), matched to the
camera image, gives its exact pose. Each marker is then measured relative to the keys.
"""
import cv2
import numpy as np

MM = 1000            # the face photo and the flattened view use 1 pixel per millimetre
MARGIN = 45          # mm searched around the rough position
MIN_SCORE = 0.85     # below this, the photo does not match what the camera sees


def _flat(im):
    """Keep the pattern of the keys, drop slow changes of light."""
    im = cv2.GaussianBlur(im.astype(np.float32), (0, 0), 1.2)
    mean = cv2.GaussianBlur(im, (0, 0), 12)
    dev = np.sqrt(cv2.GaussianBlur((im - mean)**2, (0, 0), 12)) + 4
    return (im - mean) / dev


def rough_homography(quads, size, K, marker):
    """Keyboard plane (mm) to image, from 3 or 4 markers somewhere near the corners of the case.

    Least squares on two facts: every marker is a square of known size lying on one plane (sharp,
    a fraction of a pixel), and it is within a couple of centimetres of its usual spot (loose).
    With one marker missing, try each corner as the empty one and keep the best fit.
    """
    if len(quads) == 3:
        quads = sorted(quads, key=lambda q: np.arctan2(*(q.mean(0) - np.mean(quads, axis=(0, 1)))[::-1]))
        fits = [_fit([quads[(i + turn) % 3] for i in range(3)], [c for c in range(4) if c != gone], size, K, marker)
                for gone in range(4) for turn in range(3)]
        return min(fits, key=lambda f: f[1])[0]
    c = [q.mean(0) for q in quads]
    upper = sorted(sorted(range(4), key=lambda i: c[i][1])[:2], key=lambda i: c[i][0])
    lower = sorted(set(range(4)) - set(upper), key=lambda i: -c[i][0])
    return _fit([quads[i] for i in upper + lower], [0, 1, 2, 3], size, K, marker)[0]


def _fit(quads, spots, size, K, marker):
    """quads[i] is the marker at corner spots[i], clockwise from the upper left. Return (homography, cost)."""
    n = len(quads)
    quads = [q.astype(np.float64) for q in quads]
    w, h, half = size[0]/2 + 0.015, size[1]/2, marker/2
    usual = np.array([[-w, -h], [w, -h], [w, h], [-w, h]])[spots]
    corners = half*np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]])
    flat = (usual[:, None] + corners).reshape(-1, 2)
    _, r, t = cv2.solvePnP(np.column_stack([flat, np.zeros(4*n)]), np.concatenate(quads), K, None)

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
            out.append(((uvw[:, :2]/uvw[:, 2:] - q) / 0.3).ravel())
        out.append(((x[6:].reshape(n, 3)[:, :2] - usual) / 0.012).ravel())
        return np.concatenate(out)

    back, start = np.linalg.inv(plane(np.r_[r.ravel(), t.ravel()])), []
    for q, (u, v) in zip(quads, usual):
        e = cv2.perspectiveTransform(q[None], back)[0]
        start += [u, v, np.arctan2(*(e[1] - e[0])[::-1])]
    x = np.r_[r.ravel(), t.ravel(), start]
    for _ in range(12):
        f = residual(x)
        J = np.column_stack([(residual(x + d) - f) / 1e-6 for d in 1e-6*np.eye(len(x))])
        step = np.linalg.lstsq(J, -f, rcond=None)[0]
        x = x + step
        if np.linalg.norm(step) < 1e-7:
            break
    cost = float(np.sum(residual(x)**2)) if x[5] > 0 else np.inf
    return plane(x) @ np.diag([1/MM, 1/MM, 1]), cost if np.isfinite(cost) else np.inf


def find(gray, quads, face, size, K, marker=0.02):
    """Return (homography from keyboard mm, centred, to the image; match score 0..1)."""
    h, w = face.shape
    H = rough_homography(quads, size, K, marker)
    W2, H2 = w + 2*MARGIN, h + 2*MARGIN
    centre = np.array([[1, 0, -(W2 - 1)/2], [0, 1, -(H2 - 1)/2], [0, 0, 1]])
    tmpl, best = _flat(face), (-1,)
    for turn in np.radians(np.arange(-6, 6.1, 1)):
        for grow in (0.97, 1.0, 1.03):
            c, s = np.cos(turn)*grow, np.sin(turn)*grow
            A = H @ np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]) @ centre
            view = _flat(cv2.warpPerspective(gray, A, (W2, H2), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP))
            _, score, _, at = cv2.minMaxLoc(cv2.matchTemplate(view, tmpl, cv2.TM_CCOEFF_NORMED))
            if score > best[0]:
                best = (score, A @ np.array([[1, 0, at[0]], [0, 1, at[1]], [0, 0, 1]]))
    # best[1] maps face pixels to the image. Refine it with all the pixels at once.
    score, F = best
    warp = np.eye(3, dtype=np.float32)
    view = _flat(cv2.warpPerspective(gray, F, (w, h), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP))
    try:
        score, warp = cv2.findTransformECC(tmpl, view, warp, cv2.MOTION_HOMOGRAPHY,
                                           (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 80, 1e-6), None, 3)
    except cv2.error:
        return None, 0.0
    F = F @ warp
    return F @ np.array([[1, 0, (w - 1)/2], [0, 1, (h - 1)/2], [0, 0, 1]]), float(score)


def measure_markers(H, found):
    """{number: 4 corners (x, y, 0) in metres in the keyboard frame}, for markers on the keyboard plane."""
    back = np.linalg.inv(H)
    out = {}
    for i, q in found.items():
        p = cv2.perspectiveTransform(q.reshape(1, 4, 2).astype(np.float64), back)[0] / MM
        out[i] = np.column_stack([p, np.zeros(4)])
    return out

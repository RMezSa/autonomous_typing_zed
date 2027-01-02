"""The PI alignment loop of typing_coordinator.compute_yz_servo_delta, working in metres and slower.

Same structure: P, leaky I with anti-windup, deadband, limited step. There the error was image centre
-> key in pixels, times depth / focal length. Here the caller passes the distance from where the
finger will land to the key, already in metres.

It is slow on purpose. The base is loose by a degree or two, which is centimetres at the fingertip and
which the encoders cannot see. Moving fast, the arm coasts through that free play, bounces off the
other side, and the loop keeps it swinging.
"""
import math

KP = 2.0                # 1/s. Per second and not per image, so the camera speed does not change the loop
KI = 0.0                # 1/s2. Not needed: every step adds to the last goal, which already removes a constant
                        # error. With free play it only adds overshoot
SPEED_MAX = 0.012       # m/s. The one that matters: above about 0.018 a loose arm starts swinging
DEADBAND_M = 0.001
LEAK_PER_SEC = 0.5
DT_MAX = 0.1            # s. After a gap without images, do not catch up with one big step


def clamp(v, limit):
    return max(-limit, min(limit, v))


class PIAlign:
    def __init__(self, kp=KP, ki=KI):
        self.kp, self.ki = kp, ki
        self.integral, self.last = [0.0, 0.0], None

    def step(self, error, now):
        """Return the (x, y) move for this error; now in seconds."""
        dt = 0.0 if self.last is None else max(0.0, min(DT_MAX, now - self.last))
        self.last = now
        inside = math.hypot(*error) <= DEADBAND_M
        out = []
        for i, e in enumerate(error):
            self.integral[i] *= 1.0 - LEAK_PER_SEC * dt
            if not inside:
                self.integral[i] = clamp(self.integral[i] + self.ki * e * dt, SPEED_MAX)
            out.append(0.0 if inside else clamp(self.kp * e + self.integral[i], SPEED_MAX) * dt)
        return out

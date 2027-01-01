"""The PI alignment loop of typing_coordinator.compute_yz_servo_delta, working in metres.

Same structure and limits: P, leaky I with anti-windup, deadband, 3 mm step limit. There the
error was image centre -> key in pixels, times depth / focal length. Here the caller passes the
distance from where the finger will land to the key, already in metres.
"""
import math

KP = 0.4                # the coordinator's depth / fx is 1.0, which hunts: the camera shows a move about
                        # two frames late, and with that delay a gain above about 0.6 never settles
KI_PER_SEC = 0.14       # 0.0001 m/px/s at 0.0007 m/px
DEADBAND_M = 0.001
STEP_MAX_M = 0.003
LEAK_PER_SEC = 0.5
INTEGRAL_MAX_M = 0.005


def clamp(v, limit):
    return max(-limit, min(limit, v))


class PIAlign:
    def __init__(self, kp=KP):
        self.kp = kp
        self.integral, self.last = [0.0, 0.0], None

    def step(self, error, now):
        """Return the (x, y) move for this error; now in seconds."""
        dt = 0.0 if self.last is None else max(0.0, min(1.0, now - self.last))
        self.last = now
        inside = math.hypot(*error) <= DEADBAND_M
        decay = max(0.0, 1.0 - LEAK_PER_SEC * dt)
        out = []
        for i, e in enumerate(error):
            self.integral[i] *= decay
            if not inside:
                self.integral[i] += KI_PER_SEC * e * dt
            self.integral[i] = clamp(self.integral[i], INTEGRAL_MAX_M)
            out.append(0.0 if inside else clamp(self.kp * e + self.integral[i], STEP_MAX_M))
        return out

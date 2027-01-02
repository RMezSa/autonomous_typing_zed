#!/usr/bin/env python3
"""Break things on purpose and check that the arm node freezes. No robot or simulator needed.

Starts the real arm_node with fake motors that go where they are told. Run: python3 guard_check.py
"""
import subprocess
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Empty, Float64, Float64MultiArray, String

NEAR, FAR = [0.42, 0.0, 0.20, 0.0, 0.0], [0.42, 0.25, 0.30, 0.0, 0.0]


class Check(Node):
    def __init__(self):
        super().__init__('guard_check')
        self.ordered, self.real = {}, {1: 0.0, 2: 90.0, 3: 0.0, 4: 0.0}
        self.finger, self.safety, self.orders = None, '', 0
        self.alive = self.feedback = True
        self.stuck, self.mode = False, None
        for i in range(1, 5):
            self.create_subscription(Float64, f'/arm_teleop/joint{i}', lambda m, i=i: self.on_joint(i, m.data), 10)
        self.create_subscription(Float64, '/arm_teleop/linear_actuator', self.on_finger, 10)
        self.create_subscription(String, '/keyboard/safety', lambda m: setattr(self, 'safety', m.data), 10)
        self.go, self.goal = self.create_publisher(Bool, '/keyboard/go', 10), self.create_publisher(Float64MultiArray, '/goal', 10)
        self.push, self.life = self.create_publisher(Float64, '/keyboard/finger', 10), self.create_publisher(Empty, '/keyboard/alive', 10)
        self.joints, self.modes = self.create_publisher(JointState, '/joint_states', 10), self.create_publisher(String, '/arm_mode/current', 10)
        self.create_timer(0.03, self.tick)

    def on_joint(self, i, deg):
        self.orders += 1
        self.ordered[i] = deg
        if not (self.stuck and i == 1):
            self.real[i] = deg

    def on_finger(self, m):
        self.finger = m.data

    def tick(self):
        if self.alive:
            self.life.publish(Empty())
        if self.mode:
            self.modes.publish(String(data=self.mode))
        if self.feedback:
            self.joints.publish(JointState(name=[f'joint{i}' for i in self.real], position=[v*0.0174533 for v in self.real.values()]))

    def run(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.005)

    def start(self):
        self.alive = self.feedback = True
        self.stuck, self.mode = False, None
        self.run(1.2)
        self.go.publish(Bool(data=False))
        self.run(0.1)
        self.go.publish(Bool(data=True))
        self.run(0.2)
        self.goal.publish(Float64MultiArray(data=NEAR))
        self.run(3.5)

    def broken(self, name, cause, reason, limit, finger=True):
        """Cause it while the arm crosses to another place with the finger pushing; nothing may move after."""
        self.start()
        ok = self.safety == 'go'
        self.goal.publish(Float64MultiArray(data=FAR))
        self.push.publish(Float64(data=1.0))
        self.run(0.25)
        ok = ok and self.orders > 0 and self.finger == 1.0
        cause()
        t0 = time.time()
        while self.safety == 'go' and time.time() - t0 < 12:
            self.run(0.01)
        took = time.time() - t0
        self.run(0.1)
        self.orders, pushed = 0, self.finger
        for _ in range(10):                 # the program may keep asking: it must be ignored
            self.goal.publish(Float64MultiArray(data=NEAR))
            self.push.publish(Float64(data=1.0))
            self.run(0.1)
        gap = max(abs(self.ordered[i] - self.real[i]) for i in self.real)
        ok = ok and reason in self.safety and took < limit and self.orders == 0 and pushed == 0.0 and self.finger == 0.0
        ok = ok and gap < 0.5               # not pushing against whatever stopped it
        print(f"{'ok  ' if ok else 'FAIL'} {name:28s} {took:4.2f} s  {self.safety}", flush=True)
        return ok


def main():
    rclpy.init()
    node, c = subprocess.Popen(['ros2', 'run', 'arm_ik', 'arm_node'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL), Check()
    c.run(2.0)
    c.goal.publish(Float64MultiArray(data=FAR))
    c.push.publish(Float64(data=1.0))
    c.run(0.5)
    good = [c.orders == 0 and c.finger != 1.0]
    print('ok  ' if good[0] else 'FAIL', 'nothing moves before GO')
    good += [
        c.broken('operator stops it', lambda: c.go.publish(Bool(data=False)), 'operator', 0.2),
        c.broken('typing program or camera dies', lambda: setattr(c, 'alive', False), 'quiet', 2.5),
        c.broken('joystick takes over', lambda: setattr(c, 'mode', 'jog'), 'manual', 0.2),
        c.broken('a joint gets stuck', lambda: setattr(c, 'stuck', True), 'blocked', 4.0),
        c.broken('joint feedback dies', lambda: setattr(c, 'feedback', False), 'stopped answering', 2.5),
        c.broken('finger pushes forever', lambda: None, 'finger', 8.5),
    ]
    c.start()
    c.alive = c.feedback = False
    c.run(1.3)
    c.alive = c.feedback = True
    c.run(1.0)
    good.append(c.safety == 'go')
    print('ok  ' if good[-1] else 'FAIL', 'a hiccup of 1.3 s does not stop it')
    c.mode = 'jog'
    c.run(0.3)
    c.go.publish(Bool(data=False))
    c.run(0.1)
    c.go.publish(Bool(data=True))
    c.run(0.3)
    good.append(c.safety != 'go')
    print('ok  ' if good[-1] else 'FAIL', 'GO is refused while the joystick drives')
    c.start()
    good.append(c.safety == 'go' and max(abs(c.ordered[i] - c.real[i]) for i in c.real) < 0.5)
    print('ok  ' if good[-1] else 'FAIL', 'and works again after that')
    subprocess.run(['pkill', '-f', 'lib/arm_ik/arm_node'])
    node.wait()
    raise SystemExit(0 if all(good) else 1)


if __name__ == '__main__':
    main()

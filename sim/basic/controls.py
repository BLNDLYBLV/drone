from math import sqrt
from constants import MAX_W2, HOVER_THROTTLE, ROLL_AUTH, PITCH_AUTH, YAW_AUTH

def cmd(throttle, roll, pitch, yaw, dur=1.0):
    """Sticks: throttle 0..1, roll/pitch/yaw -1..1.
    pitch > 0 = nose up, roll > 0 = roll right, yaw > 0 = clockwise from above."""
    throttle = min(max(throttle, 0.0), 1.0)
    roll, pitch, yaw = (min(max(s, -1.0), 1.0) for s in (roll, pitch, yaw))

    r, p, y = ROLL_AUTH*roll, PITCH_AUTH*pitch, YAW_AUTH*yaw
    m = [
        throttle + p + y,   # motor 1 (front)
        throttle - r - y,   # motor 2 (right)
        throttle - p + y,   # motor 3 (back)
        throttle + r - y,   # motor 4 (left)
    ]

    # desaturate: keep differences, sacrifice total thrust
    if max(m) > 1: m = [x - (max(m) - 1) for x in m]
    if min(m) < 0: m = [x - min(m) for x in m]
    m = [min(max(x, 0.0), 1.0) for x in m]

    ws = [sqrt(MAX_W2 * x) for x in m]
    return InputCommand(*ws, dur)

class InputCommand:
    def __init__(self, w1=0, w2=0, w3=0, w4=0, time_dur=1):
        self.w1 = w1
        self.w2 = w2
        self.w3 = w3
        self.w4 = w4
        self.time_dur = time_dur
        self.ws = [w1, w2, w3, w4]

class DroneCommand(InputCommand):
    def __init__(self, throttle=HOVER_THROTTLE, roll=0.0, pitch=0.0, yaw=0.0, dur=1.0):
        self.throttle = throttle
        self.roll = roll
        self.pitch = pitch
        self.yaw = yaw

        input = cmd(throttle, roll, pitch, yaw, dur)
        super().__init__(input.w1, input.w2, input.w3, input.w4, input.time_dur)
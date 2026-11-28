from math import sqrt
import numpy as np

from constants import MAX_W, HOVER_THROTTLE, ROLL_AUTH, PITCH_AUTH, YAW_AUTH, Ax, Ay, Az, MAX_TILT_RAD
from schema import State
from utils import unit

def cmd(state: State, altitude, roll, pitch, yaw, dur=1.0):
    """Sticks: altitude/roll/pitch/yaw -1..1.
    pitch > 0 = nose up, roll > 0 = roll right, yaw > 0 = clockwise from above."""

    altitude, roll, pitch, yaw = (
        min(max(s, -1.0), 1.0) for s in (altitude, roll, pitch, yaw)
    )

    # 1. Signed tilt magnitude error (+ means tilt further, - means level back out)
    current_tilt_mag_rad = np.arccos(np.clip(np.dot(-state.Oz, -Az), -1.0, 1.0))
    control_tilt_mag_rad = MAX_TILT_RAD * min(np.hypot(roll, pitch), 1.0)
    delta_tilt_mag = control_tilt_mag_rad - current_tilt_mag_rad


    # 2. Signed tilt direction error (-pi to +pi)
    def signed_angle_2d(u_curr, u_ctrl):
        cross_z = u_curr * u_ctrl - u_curr * u_ctrl
        dot_prod = np.dot(u_curr, u_ctrl)
        return np.arctan2(cross_z, dot_prod)


    # Use -state.Oz so direction matches your thrust vector
    curr_dir = unit(np.array([np.dot(Ax, -state.Oz), np.dot(Ay, -state.Oz), 0.0]))
    ctrl_dir = unit(np.array([pitch, roll, 0.0]))

    if np.linalg.norm(curr_dir) > 1e-6 and np.linalg.norm(ctrl_dir) > 1e-6:
        delta_tilt_dir = signed_angle_2d(curr_dir, ctrl_dir)
    else:
        delta_tilt_dir = 0.0
    
    # limit tilt based on how much altitude adjument is needed
    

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

    ws = [MAX_W * sqrt(x) for x in m]
    return InputCommand(*ws, dur)

class InputCommand:
    def __init__(self, w1=0, w2=0, w3=0, w4=0, time_dur=1):
        self.w1 = w1
        self.w2 = w2
        self.w3 = w3
        self.w4 = w4
        self.time_dur = time_dur
        self.ws = [w1, w2, w3, w4]

class DroneCommand():
    def __init__(self, altitude=0.0, roll=0.0, pitch=0.0, yaw=0.0, dur=1.0):
        self.altitude = altitude
        self.roll = roll
        self.pitch = pitch
        self.yaw = yaw
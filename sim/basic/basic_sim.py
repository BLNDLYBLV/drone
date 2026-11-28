# State

# Rdrone vector - position
# Odrone vector - Orientation
# Vdrone vector

# Init R = (0,0,0)
# Init V = (0,0,0)
# Init O = ((1,0,0),(0,1,0),(0,0,1))

# Inputs
# w1,w2,w3,w4 static angular velocities of each fan

# these w's converge to form thrust, and gravity is always (0,-1,0) towards

# time is in secs

# Inputs given as
# [[w1,w2,w3,w4], t1]

# Assumption no ground below origin, air is sufficient but no drag for 


#                   * w1
# 
#                 up - Ox
#   w4  *             right - Oy   * w2
#            
# 
#                  *  w3

# w1 produces torque in +y due to thrust 
# w2 produces torque in -x due to thrust
# w3 produces torque in -y due to thrust
# w4 produces torque in +x due to thrust

# w1 and w3 produces reverse torque in +z axis
# w2 and w4 produces reverse torque in -z axis


import numpy as np
from math import sqrt

from schema import State, InputCommand
from constants import (
    dt, g,
    K_REVERSE, K_THRUST_LIN,
    M, L,
    MI_XX, MI_ZZ
)
from physics import simFrame
from utils import tilt_deg, check, print_run
from vis import animate

def simInputs(state: State, inputs):
    history = [(0.0, state)]
    t = 0.0
    for inp in inputs:
        for _ in range(round(inp.time_dur / dt)):
            state = simFrame(state, inp)
            t += dt
            history.append((t, state))
    return history
 
 
# ---------- tests ----------
 

init = State
 
 
def test_hover():
    h = simInputs(init(), [InputCommand(w_h, w_h, w_h, w_h, 5)])
    print_run("Test 1: hover for 5 s (expect X, V, W ~ 0)", h)
    _, s = h[-1]
    check("position and velocity stay ~0", np.linalg.norm(s.X) < 1e-6 and np.linalg.norm(s.V) < 1e-6)
    check("no rotation", np.linalg.norm(s.W) < 1e-9 and tilt_deg(s) < 1e-6)
    animate(h)
 
 
def test_freefall():
    T = 2
    h = simInputs(init(), [InputCommand(0, 0, 0, 0, T)])
    print_run("Test 2: free fall for 2 s (z is DOWN)", h)
    _, s = h[-1]
    exact = 0.5 * g * T**2
    print(f"  analytic 0.5*g*t^2 = {exact:.4f}, simulated z = {s.X[2]:.4f}  "
          f"(error {100 * (s.X[2] - exact) / exact:.2f}% from explicit Euler)")
    check("z within 1% of analytic", abs(s.X[2] - exact) / exact < 0.01)
    check("no x/y motion", abs(s.X[0]) < 1e-9 and abs(s.X[1]) < 1e-9)
    animate(h)
 
 
def test_pitch():
    h = simInputs(init(), [InputCommand(w_h * 1.05, w_h, w_h, w_h, 1)])
    print_run("Test 3: only w1 (front) higher for 1 s (expect nose up: W_y > 0, Ox z < 0)", h)
    _, s = h[-1]
    check("W_y > 0", s.W[1] > 0)
    check("W_x ~ 0", abs(s.W[0]) < 1e-6)
    # speeding up ONE prop also changes the net reaction torque, so a little yaw is expected
    yaw_expected = K_REVERSE * ((w_h * 1.05) ** 2 - w_h**2) * 1
    print(f"  small yaw expected from unbalanced reaction torque: {yaw_expected:.5f}, simulated W_z = {s.W[2]:.5f}")
    check("W_z matches reaction-torque prediction", abs(s.W[2] - yaw_expected) < 1e-6)
    check("nose up: Ox has negative z component (z is down)", s.Ox[2] < 0)
    animate(h)
 
def test_yaw():
    d, T = 0.05, 2
    w_hi, w_lo = w_h * sqrt(1 + d), w_h * sqrt(1 - d)
    h = simInputs(init(), [InputCommand(w_hi, w_lo, w_hi, w_lo, T)])
    print_run("Test 4: pure yaw, thrust held at hover (expect only W_z grows, linearly)", h)
    _, s = h[-1]
    expected = K_REVERSE * 2 * (w_hi**2 - w_lo**2) * T
    print(f"  analytic W_z = {expected:.5f}, simulated W_z = {s.W[2]:.5f}")
    check("W_z matches analytic", abs(s.W[2] - expected) < 1e-6)
    check("W_x, W_y ~ 0", abs(s.W[0]) < 1e-9 and abs(s.W[1]) < 1e-9)
    check("altitude held (|V| ~ 0)", np.linalg.norm(s.V) < 1e-6)
    animate(h)
 
def test_combined():
    inputs = [
        InputCommand(w_h, w_h, w_h, w_h, 2),
        InputCommand(w_h * 1.05, w_h, w_h * 0.95, w_h, 0.5),
        InputCommand(w_h, w_h, w_h, w_h, 2),
    ]
    h = simInputs(init(), inputs)
    print_run("Test 5: hover, pitch kick, hover again (open loop: expect it to keep rotating and drift)", h, rows=10)
    animate(h)


from controls import cmd

def test_show():
    hover = lambda d: cmd(dur=d)
    tilt_c = 1.012  # slightly more thrust while tilted ~9 deg, to hold altitude

    inputs = [
        hover(1.0),

        # Climb, then brake: speed up for 1 s, slow down for 1 s -> stops higher up
        cmd(collective=1.15, dur=1.0),
        cmd(collective=0.85, dur=1.0),
        hover(0.5),

        # Yaw spin: twist one way, then the other to stop (ends ~100 deg turned)
        cmd(yaw=+0.8, dur=1.5),
        cmd(yaw=-0.8, dur=1.5),
        hover(0.5),

        # Hop forward: kick nose down, counter-kick to stop rotating -> held ~9 deg tilt
        cmd(tilt_c, pitch=-0.2, dur=0.4),
        cmd(tilt_c, pitch=+0.2, dur=0.4),
        cmd(tilt_c, dur=1.5),                      # coast tilted: accelerates forward

        # Swing from 9 deg nose-down to 9 deg nose-up to brake
        cmd(tilt_c, pitch=+0.2, dur=0.566),
        cmd(tilt_c, pitch=-0.2, dur=0.566),
        cmd(tilt_c, dur=1.5),                      # coast tilted back: decelerates

        # Level out
        cmd(pitch=-0.2, dur=0.4),
        cmd(pitch=+0.2, dur=0.4),
        hover(2.0),
    ]
    h = simInputs(init(), inputs)
    print_run("Show: climb, yaw spin, hop forward, brake, level out", h, rows=12)
    animate(h[::4], speed=0.25)   # every 4th frame, speed = 1/4 plays at real time



#### Vis


 
if __name__ == "__main__":
    np.set_printoptions(precision=4, suppress=True)
    test_hover()
    test_freefall()
    test_pitch()
    test_yaw()
    test_combined()
    test_show()
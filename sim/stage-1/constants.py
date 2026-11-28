from math import sqrt
import numpy as np 


K_THRUST_LIN = 1.0e-6    # N per (rad/s)²   thrust of one motor = K * w²
K_REVERSE    = 1.5e-8    # N·m per (rad/s)² drag torque of one motor = K * w²

M_FRAME = 0.3   # kg
M_MOTOR = 0.03  # kg each
L = 0.12        # m, centre to motor
M = M_FRAME + 4*M_MOTOR

MI_FRAME = M_FRAME*(L**2)/3 # since x shape each stick produces (mframe/2)*l**2/12 at center
MI_ZZ = (MI_FRAME + 4*M_MOTOR*(L**2))
MI_XX = (MI_FRAME/2 + 2*M_MOTOR*(L**2))
MI_YY = (MI_FRAME/2 + 2*M_MOTOR*(L**2))

g = 9.81
dt = 0.01

w_h = sqrt(g / (4 * K_THRUST_LIN / M))  # hover speed

THRUST_TO_WEIGHT = 2.0                 # full throttle = 2x weight
HOVER_THROTTLE = 1 / THRUST_TO_WEIGHT  # 0.5
MAX_W2 = THRUST_TO_WEIGHT * w_h**2     # a motor's w² at full throttle
MAX_W = sqrt(MAX_W2)

ROLL_AUTH  = 0.10   # full stick changes each motor's w² by 10% of max
PITCH_AUTH = 0.10
YAW_AUTH   = 0.10

MAX_CONTROL = 1
MIN_CONTROL = -1

MAX_TILT_DEG = 60.0
MAX_TILT_RAD = np.radians(MAX_TILT_DEG)

Ax = np.array([1,0,0])
Ay = np.array([0,1,0])
Az = np.array([0,0,1])
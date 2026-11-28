from math import sqrt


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

ROLL_AUTH  = 0.10   # full stick changes each motor's w² by 10% of max
PITCH_AUTH = 0.10
YAW_AUTH   = 0.10
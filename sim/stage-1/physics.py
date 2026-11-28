import numpy as np

from schema import State
from controls import InputCommand
from constants import (
    K_THRUST_LIN, K_REVERSE,
    M, L, MI_XX, MI_ZZ,
    dt,g
)


def simFrame(state: State, input: InputCommand) -> State:

    newState = State()
    Ox = state.Ox
    Oy = state.Oy
    Oz = np.cross(Ox, Oy)

    # Translational
    F1 = K_THRUST_LIN * input.w1**2 * (-Oz)
    F2 = K_THRUST_LIN * input.w2**2 * (-Oz)
    F3 = K_THRUST_LIN * input.w3**2 * (-Oz)
    F4 = K_THRUST_LIN * input.w4**2 * (-Oz)
    Ft = F1 + F2 + F3 + F4
    At = Ft / M
    
    Ag = g * np.array([0,0,1.0])
    A = At + Ag
        
    newState.V = state.V + A*dt
    newState.X = state.X + newState.V*dt

    # Rotational
    T_reverse = K_REVERSE * (
        input.w1**2 * Oz + 
        input.w2**2 * -Oz + 
        input.w3**2 * Oz + 
        input.w4**2 * -Oz
    )
    T_thrust = (
        np.cross(Ox*L, F1) + 
        np.cross(Oy*L, F2) + 
        np.cross(-Ox*L, F3) + 
        np.cross(-Oy*L, F4)
    )
    AA_reverse = T_reverse / MI_ZZ
    AA_thrust = T_thrust / MI_XX
    AA = AA_thrust + AA_reverse

    newState.W = state.W + AA * dt
    Ox = (Ox + np.cross(state.W, Ox) * dt)
    Oy = (Oy + np.cross(state.W, Oy) * dt)

    Ox = Ox / np.linalg.norm(Ox)
    Oy -= (Oy @ Ox) * Ox
    Oy = Oy / np.linalg.norm(Oy)

    newState.Ox = Ox
    newState.Oy = Oy

    return newState

def findInputs()
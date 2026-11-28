import numpy as np
from typing import Optional

from controls import InputCommand
from schema import State
from constants import dt
from physics import simFrame
from utils import print_run
from vis import animate

class FinalState(State):
    def __init__(
        self, 
        V=np.zeros(3), 
        X=np.zeros(3), 
        W=np.zeros(3), 
        Ox=np.array([1.0, 0, 0]), 
        Oy=np.array([0, 1.0, 0]),
        allowed_error_V = 5.0,
        allowed_error_X = 5.0,
        allowed_error_W = 5.0,
        allowed_error_Ox = 5.0,
        allowed_error_Oy = 5.0
    ):
        super().__init__(V, X, W, Ox, Oy)

        # allowed error percentages
        self.allowed_error_V = allowed_error_V
        self.allowed_error_X = allowed_error_X
        self.allowed_error_W = allowed_error_W
        self.allowed_error_Ox = allowed_error_Ox
        self.allowed_error_Oy = allowed_error_Oy


class TestCase:
    def __init__(
        self,
        name: str,
        inputs: list[InputCommand],
        checkFinalState: bool,
        expectedFinalState: Optional[FinalState] = None,
        animate: bool = False,
        description: str = "",
        initialState: Optional[State] = None,
    ):
        self.name = name
        self.description = description
        self.inputs = inputs
        self.checkFinalState = checkFinalState
        self.expectedFinalState = expectedFinalState
        self.animate = animate
        self.initialState = initialState if initialState is not None else State()

    def getVectorError(self, V, expectedV):
        return (np.linalg.norm(V-expectedV) / np.linalg.norm(expectedV)) * 100

    def checkVectorError(self, name, V, expectedV, allowed_error_percent, abs_tol=1e-6):
        err = np.linalg.norm(V - expectedV)
        limit = abs_tol + (allowed_error_percent / 100) * np.linalg.norm(expectedV)
        ok = err <= limit
        print(f"{'Pass' if ok else 'Fail'}: {name} error {err:.3e} (limit {limit:.3e})")
        return ok

    def check(self, finalState: State) -> bool:
        quantities = [
            {'name': 'V', 'V': finalState.V, 'expectedV': self.expectedFinalState.V, 'allowed_error_percent': self.expectedFinalState.allowed_error_V},
            {'name': 'W', 'V': finalState.W, 'expectedV': self.expectedFinalState.W, 'allowed_error_percent': self.expectedFinalState.allowed_error_W},
            {'name': 'X', 'V': finalState.X, 'expectedV': self.expectedFinalState.X, 'allowed_error_percent': self.expectedFinalState.allowed_error_X},
            {'name': 'Ox', 'V': finalState.Ox, 'expectedV': self.expectedFinalState.Ox, 'allowed_error_percent': self.expectedFinalState.allowed_error_Ox},
            {'name': 'Oy', 'V': finalState.Oy, 'expectedV': self.expectedFinalState.Oy, 'allowed_error_percent': self.expectedFinalState.allowed_error_Oy},
        ]

        ok = True
        for q in quantities:
            ok &= self.checkVectorError(**q)   # no early exit
        print("  RESULT:", "PASS" if ok else "FAIL")
        return ok



def simInputs(state: State, inputs):
    history = [(0.0, state)]
    t = 0.0
    for inp in inputs:
        for _ in range(round(inp.time_dur / dt)):
            state = simFrame(state, inp)
            t += dt
            history.append((t, state))
    return history

def runTest(test: TestCase, testNum: Optional[int] = None):
    h = simInputs(test.initialState, test.inputs)
    label = f"Test {testNum}" if testNum is not None else "Test"
    print_run(f"{label}: {test.name}", h)
    finalState = h[-1][1]
    if test.checkFinalState and test.expectedFinalState != None:
        test.check(finalState)

    if test.animate:
        animate(h)



from testing import TestCase, FinalState
from controls import DroneCommand, InputCommand

import numpy as np

tests = [
    TestCase(
        name = "hover for 5 s",
        inputs = [DroneCommand(dur = 5)],
        checkFinalState = True,
        expectedFinalState = FinalState(
            V=np.zeros(3),
            W=np.zeros(3),
            X=np.zeros(3),
            Ox=np.array([1.0, 0, 0]),
            Oy=np.array([0, 1.0, 0]),
        ),
        animate = False,
        description = ""
    ),
    TestCase(
        name = "freefall for 3 s",
        inputs = [InputCommand(time_dur = 3)],
        checkFinalState = False,
        animate = False,
        description = ""
    ),
    TestCase(
        name = "pitch forward for 3 s",
        inputs = [DroneCommand(pitch = 1.0, dur=3)],
        checkFinalState = False,
        animate = True,
        description = ""
    ),
    TestCase(
        name = "yaw for 3 s",
        inputs = [DroneCommand(yaw = 1.0, dur=3)],
        checkFinalState = False,
        animate = True,
        description = ""
    ),
    TestCase(
        name = "Combined test",
        inputs = [
            DroneCommand(pitch = 0.1, dur = 1),
            DroneCommand(throttle = 1, yaw = 0.5, dur = 2),
            DroneCommand(pitch = -0.1, yaw = -2, roll = 0.2, dur = 1),
        ],
        checkFinalState = False,
        animate = True,
        description = ""
    )
]
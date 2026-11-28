import numpy as np

class State:
    def __init__(
        self,
        V=None,
        X=None,
        W=None,
        Ox=None,
        Oy=None
    ):
        self.V = np.zeros(3) if V is None else V.copy()
        self.X = np.zeros(3) if X is None else X.copy()
        self.W = np.zeros(3) if W is None else W.copy()

        self.Ox = np.array([1., 0., 0.]) if Ox is None else Ox.copy()
        self.Oy = np.array([0., 1., 0.]) if Oy is None else Oy.copy()

    @property
    def Oz(self):
        return np.cross(self.Ox, self.Oy)
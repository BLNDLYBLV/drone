from utils import tilt_deg
from constants import dt

import numpy as np
import matplotlib
matplotlib.use("QtAgg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation


ARM = 0.5  # drawing length only, not physics

def P(v):
    # your frame is x fwd, y right, z DOWN. Plot as (x, -y, -z) so "up" looks up
    # (this is a pure rotation, so no mirror-image weirdness)
    return np.array([v[0], -v[1], -v[2]])

def animate(history, speed=1.0):
    fig = plt.figure()
    ax = fig.add_subplot(projection="3d")

    pts = np.array([P(s.X) for _, s in history])
    c = (pts.max(0) + pts.min(0)) / 2
    r = max((pts.max(0) - pts.min(0)).max() / 2, 1.0) + ARM
    ax.set_xlim(c[0]-r, c[0]+r); ax.set_ylim(c[1]-r, c[1]+r); ax.set_zlim(c[2]-r, c[2]+r)
    ax.set_box_aspect((1, 1, 1))
    ax.set_xlabel("x (forward)"); ax.set_ylabel("-y"); ax.set_zlabel("up")

    arm_a, = ax.plot([], [], [], "k-", lw=3)          # motor 1 to motor 3
    arm_b, = ax.plot([], [], [], "k-", lw=3)          # motor 2 to motor 4
    motors = ax.scatter([], [], [], s=60)
    trail, = ax.plot([], [], [], "b-", lw=0.8)
    title = ax.set_title("")

    colors = ["red", "green", "green", "green"]       # red = motor 1 (front)

    def update(i):
        t, s = history[i]
        m = [s.X + ARM*s.Ox, s.X + ARM*s.Oy, s.X - ARM*s.Ox, s.X - ARM*s.Oy]
        m = np.array([P(v) for v in m])
        arm_a.set_data_3d(*zip(m[0], m[2]))
        arm_b.set_data_3d(*zip(m[1], m[3]))
        motors._offsets3d = (m[:, 0], m[:, 1], m[:, 2])
        motors.set_color(colors)
        trail.set_data_3d(pts[:i+1, 0], pts[:i+1, 1], pts[:i+1, 2])
        title.set_text(f"t = {t:.2f} s   tilt = {tilt_deg(s):.1f} deg")
        return arm_a, arm_b, motors, trail

    anim = FuncAnimation(fig, update, frames=len(history),
                         interval=1000*dt/speed, blit=False)
    plt.show()
    return anim
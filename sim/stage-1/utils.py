import numpy as np

from schema import State

def tilt_deg(s: State):
    """Angle between the drone's 'down' axis and world down."""
    return np.degrees(np.arccos(np.clip(s.Oz[2], -1, 1)))
 
 
def fmt(v):
    return "(" + ", ".join(f"{x:+9.4f}" for x in v) + ")"
 
 
def print_run(title, history, rows=6):
    print("\n" + "=" * 100)
    print(title)
    print("=" * 100)
    print(f"{'t [s]':>6} | {'position X':^34} | {'velocity V':^34} | {'ang. vel W':^34} | tilt")
    idx = np.linspace(0, len(history) - 1, rows).astype(int)
    for i in idx:
        t, s = history[i]
        print(f"{t:6.2f} | {fmt(s.X)} | {fmt(s.V)} | {fmt(s.W)} | {tilt_deg(s):6.2f}°")
    _, s = history[-1]
    ortho = max(abs(s.Ox @ s.Oy), abs(np.linalg.norm(s.Ox) - 1), abs(np.linalg.norm(s.Oy) - 1))
    print(f"final axes: Ox={fmt(s.Ox)}  Oy={fmt(s.Oy)}  Oz={fmt(s.Oz)}   orthonormality error={ortho:.1e}")
 
 
def check(label, ok):
    print(f"  [{'PASS' if ok else 'FAIL'}] {label}")

def unit(v):
  norm = np.linalg.norm(v)
  return v / norm if norm > 1e-6 else np.zeros_like(v)

"""Joint angles that put the pads of thumb and index finger on both sides of a round knob."""

from itertools import pairwise

import numpy as np
from scipy.optimize import least_squares

from anatomy import INDEX, PAD, THUMB, Pose, skeleton

BIND_GAP = 9.0  # mm between the pads in the pose that gets sculpted
GAPS = (0.0, 4.5, BIND_GAP, 16.0, 26.0, 40.0)
CURLS = (0.0, 0.5, 1.0)  # free fingers from fanned out, as sculpted, to folded toward the palm

# Comfortable value and how far the solver may stray from it. The last two of each finger say which spot of the
# pulp touches: leaning to the tip, leaning sideways.
COMFORT = {
    "i_spread": (3, 5), "i_twist": (6, 4), "i1": (46, 10), "i2": (46, 10), "i3": (22, 7), "i_tip": (28, 7), "i_side": (0, 9),
    "t_out": (30, 9), "t_down": (44, 9), "t_roll": (-72, 14), "t2": (16, 9), "t3": (20, 10), "t_lean": (0, 5), "t_tip": (30, 7), "t_side": (0, 9),
}  # fmt: skip


def pad(at, frame, bone, tip, side):
    """Contact point and outward normal on the pulp."""
    along, reach, depth, half = PAD[bone]
    a, b = np.radians(tip), np.radians(side)
    n = np.array([np.sin(b) * np.cos(a), np.sin(a), -np.cos(b) * np.cos(a)])
    r = np.array([half, reach, depth])
    p = r * r * n / np.sqrt(((r * n) ** 2).sum()) + (0, along, 0)
    return at[bone] + frame[bone] @ p, frame[bone] @ n


# The free fingers: their angles fanned out, how much these open with a pinch that is 31 mm wider, and folded.
FREE = {
    "middle": ((-4, 0, 25, 42, 20), (-1, 0, 12, 12, 6), (-3, 0, 58, 78, 34)),
    "ring": ((-11, -4, 15, 38, 18), (1, 0, 9, 12, 6), (-6, -2, 56, 80, 34)),
    "little": ((-20, -9, 6, 33, 16), (2, 0, 6, 10, 5), (-11, -5, 52, 76, 32)),
}


def posture(x, gap, curl=0.0):
    v, free = dict(zip(COMFORT, x, strict=True)), {}
    for name, (fanned, give, folded) in FREE.items():
        fanned = np.array(fanned) - (gap - BIND_GAP) / 31 * np.array(give)
        free[name] = tuple(fanned * (1 - curl) + np.array(folded) * curl)
    return v, Pose(
        index=(v["i_spread"], v["i_twist"], v["i1"], v["i2"], v["i3"]),
        thumb=(v["t_out"], v["t_down"], v["t_roll"], v["t2"], v["t3"], v["t_lean"]),
        **free,
    )


def contact(x, gap, curl=0.0):
    v, pose = posture(x, gap, curl)
    at, frame = skeleton(pose)
    pi, ni = pad(at, frame, INDEX + 2, v["i_tip"], v["i_side"])
    pt, nt = pad(at, frame, THUMB + 2, v["t_tip"], v["t_side"])
    return pose, at, frame, pi, ni, pt, nt


def solve(gap, start=None, across=None):
    """`across`: direction from index finger to thumb, to keep it while the pinch opens."""
    mean = np.array([m for m, _ in COMFORT.values()], float)
    spread = np.array([s for _, s in COMFORT.values()], float)

    def miss(x):
        _, _, _, pi, ni, pt, nt = contact(x, gap)
        rows = [(pi + gap * ni - pt) / 0.05, (ni + nt) / 0.01, (x - mean) / spread]
        if across is not None:
            rows.append((ni - across) / 0.02)
        return np.concatenate(rows)

    return least_squares(miss, mean if start is None else start, x_scale=spread).x


def grips():
    """Skeleton and center of the pinch, by curl and gap. The palm keeps its direction while the pinch opens."""
    bound = solve(BIND_GAP)
    across = contact(bound, BIND_GAP)[4]
    at_bind = GAPS.index(BIND_GAP)
    angles = {BIND_GAP: bound}
    for gaps in (GAPS[at_bind::-1], GAPS[at_bind:]):  # outward from the sculpted pose
        for last, gap in pairwise(gaps):
            angles[gap] = solve(gap, angles[last], across)
    out = {}
    for curl in CURLS:
        for gap in GAPS:
            pose, at, frame, pi, _, pt, _ = contact(angles[gap], gap, curl)
            out[curl, gap] = pose, at, frame, (pi + pt) / 2
    return out


def grip_frame():
    """Frame of the export: +z leaves the model along the axis of the knob, the arm leans to -y."""
    _, at, frame, pi, _, pt, _ = contact(solve(BIND_GAP), BIND_GAP)
    u = (pi - pt) / np.linalg.norm(pi - pt)
    z = -(frame[INDEX + 2][:, 1] + frame[THUMB + 2][:, 1])
    z -= (z @ u) * u
    z /= np.linalg.norm(z)
    y = np.array([0, 1.0, 0]) - z[1] * z
    y /= np.linalg.norm(y)
    return np.stack([np.cross(y, z), y, z], 1), u

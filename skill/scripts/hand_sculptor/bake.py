"""Where the nails are, which finger a point belongs to, and the color of the skin."""

import numpy as np

from anatomy import FINGERS, FOREARM, INDEX, LITTLE, MIDDLE, PAD, RING, THUMB

TIPS = (THUMB + 2, INDEX + 2, MIDDLE + 2, RING + 2, LITTLE + 2)
FIRST = (THUMB, INDEX, MIDDLE, RING, LITTLE)
# Nail: start and end along the last bone, half width of the finger there.
NAIL = {THUMB + 2: (12.5, 27.2, 10.0), INDEX + 2: (10.6, 22.4, 7.4), MIDDLE + 2: (11.2, 23.6, 7.6),
        RING + 2: (11.2, 23.4, 7.2), LITTLE + 2: (10.0, 20.9, 6.4)}  # fmt: skip


def smooth(a, b, x):
    t = np.clip((x - a) / (b - a), 0, 1)
    return t * t * (3 - 2 * t)


def local(points, at, frame, bone):
    return (points - at[bone]) @ frame[bone]


def owner(field, points):
    """0 for palm and forearm, 1 to 5 for the finger that a point belongs to."""
    return field.parts(points).argmin(1)


def tones(field, points, normals, at, frame, group):
    """Skin in sRGB: paler palm, redder knuckles, joints and finger tips."""
    c = np.tile([0.895, 0.668, 0.553], (len(points), 1))

    def paint(rgb, share):
        nonlocal c
        s = np.clip(share, 0, 1)[:, None]
        c = c * (1 - s) + np.array(rgb) * s

    near = np.stack([np.abs(field.parts(points)[:, g]) for g in range(6)], 1)
    palmar = np.zeros(len(points))
    palmar[group == 0] = smooth(0.15, 0.75, -normals[group == 0, 2])
    for g, first in enumerate(FIRST, 1):
        for bone in range(first, first + 3):
            q = local(points, at, frame, bone)
            m = (group == g) & (q[:, 1] > -2)
            palmar[m] = smooth(0.05, 0.7, -(normals[m] @ frame[bone][:, 2]))
    paint((0.920, 0.690, 0.595), 0.85 * palmar)
    red = np.zeros(len(points))
    for g, first in enumerate(FIRST, 1):
        mine = np.exp(-((near[:, g] / 5.0) ** 2))
        for bone, r, height, share in ((first + 1, 9.0, 5.5, 0.75), (first + 2, 7.0, 4.5, 0.55)):
            if first == THUMB and bone == THUMB + 1:
                share = 0.5
            q = local(points, at, frame, bone) - (0, 0, height)
            red = np.maximum(red, share * mine * np.exp(-0.5 * (q / (r, r * 0.75, r)) ** 2 @ np.ones(3)))
        s, cap, _, half = PAD[first + 2]
        q = local(points, at, frame, first + 2)
        red = np.maximum(red, 0.95 * mine * smooth(s - 6, s + cap, q[:, 1]) * smooth(9, -4, q[:, 2]) ** 0.5)
    for first, (root, _, g) in FINGERS.items():
        q = points - np.array(root) - (0, 1, 9.0 * g)
        red = np.maximum(red, 0.6 * np.exp(-0.5 * (q / (7.5, 7.5, 6.0)) ** 2 @ np.ones(3)))
    paint((0.900, 0.545, 0.455), 0.70 * red)
    # The forearm is a little less pink.
    paint((0.878, 0.662, 0.540), 0.6 * smooth(10, 70, local(points, at, frame, FOREARM)[:, 1]))
    return c

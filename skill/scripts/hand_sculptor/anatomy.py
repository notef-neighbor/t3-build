"""A right hand: bones, joint angles and the flesh around them.

Frame of the palm, in mm: x to the little finger, y to the fingertips, z out of the back of the hand, origin in the
middle of the wrist. Every bone has its own frame of the same kind (x across, y along, z back). Bending a finger is a
negative turn around x.
"""

from dataclasses import dataclass, field

import numpy as np

from field import Field

# Numbers of the bones. The thumb and each finger have three in a row, from the hand to the tip.
PALM, FOREARM, THUMB, INDEX, MIDDLE, RING, LITTLE = 0, 1, 2, 5, 8, 11, 14
BONES = 17

# Joint at the knuckle, lengths of the three bones, thickness.
FINGERS = {
    INDEX: ((-24.0, 86.0, 0.5), (41.0, 24.0, 17.5), 1.00),
    MIDDLE: ((-4.0, 90.0, 2.5), (45.0, 28.0, 18.5), 1.03),
    RING: ((14.0, 85.5, 1.0), (41.5, 26.5, 18.5), 0.98),
    LITTLE: ((29.5, 77.0, -3.0), (33.0, 19.5, 16.5), 0.87),
}
# Where the ray of each finger starts at the wrist.
RAYS = {INDEX: (-9, 12, 1.0), MIDDLE: (-2.5, 12, 2.0), RING: (5, 12, 1.5), LITTLE: (11, 11, 0)}
THUMB_ROOT = (-19.0, 20.0, -8.5)
THUMB_LENGTHS = (45.0, 32.0, 21.5)
# Pulp of the finger tips: where the round cap starts, its length, depth to the palm side, half width.
PAD = {THUMB + 2: (14.0, 14.5, 8.9, 10.0), INDEX + 2: (11.0, 12.3, 7.3, 7.4), MIDDLE + 2: (11.7, 12.8, 7.5, 7.6),
       RING + 2: (11.7, 12.6, 7.1, 7.2), LITTLE + 2: (10.4, 11.3, 6.3, 6.4)}  # fmt: skip
FOREARM_LENGTH = 215.0


def turn(axis, degrees):
    a = np.radians(degrees)
    c, s = np.cos(a), np.sin(a)
    x, y, z = np.asarray(axis, float) / np.linalg.norm(axis)
    return np.array([
        [c + x * x * (1 - c), x * y * (1 - c) - z * s, x * z * (1 - c) + y * s],
        [y * x * (1 - c) + z * s, c + y * y * (1 - c), y * z * (1 - c) - x * s],
        [z * x * (1 - c) - y * s, z * y * (1 - c) + x * s, c + z * z * (1 - c)],
    ])  # fmt: skip


def rx(d):
    return turn((1, 0, 0), d)


def ry(d):
    return turn((0, 1, 0), d)


def rz(d):
    return turn((0, 0, 1), d)


@dataclass
class Pose:
    """Angles in degrees. Fingers: spread to the thumb side, twist, and the bend of the three joints."""

    index: tuple
    # Thumb: direction of the first bone (to the thumb side, to the palm), roll, bend of the two others, sideways lean.
    thumb: tuple
    middle: tuple
    ring: tuple
    little: tuple
    # Wrist: bend to the back of the hand (negative: to the palm), lean to the thumb side.
    wrist: tuple = (-32, 0)
    fingers: dict = field(init=False)

    def __post_init__(self):
        self.fingers = {INDEX: self.index, MIDDLE: self.middle, RING: self.ring, LITTLE: self.little}


def skeleton(pose):
    """Origin and frame (columns: across, along, back) of every bone."""
    at, frame = np.zeros((BONES, 3)), np.zeros((BONES, 3, 3))
    frame[PALM] = np.eye(3)
    extend, lean = pose.wrist
    # The forearm points away from the hand, so its frame is turned around by half a turn.
    frame[FOREARM] = rx(extend) @ rz(-lean) @ rz(180)
    out, down, roll, b2, b3, side = pose.thumb
    at[THUMB] = THUMB_ROOT
    frame[THUMB] = rz(out) @ rx(-down) @ ry(roll)
    for i, (length, bend, tilt) in enumerate(((THUMB_LENGTHS[0], b2, side), (THUMB_LENGTHS[1], b3, 0)), THUMB + 1):
        at[i] = at[i - 1] + frame[i - 1][:, 1] * length
        frame[i] = frame[i - 1] @ rz(tilt) @ rx(-bend)
    for first, (root, lengths, _) in FINGERS.items():
        spread, twist, *bends = pose.fingers[first]
        at[first] = root
        frame[first] = rz(spread) @ ry(twist) @ rx(-bends[0])
        for i in (1, 2):
            at[first + i] = at[first + i - 1] + frame[first + i - 1][:, 1] * lengths[i - 1]
            frame[first + i] = frame[first + i - 1] @ rx(-bends[i])
    return at, frame


def flesh(pose):
    """The field of the hand in this pose."""
    at, frame = skeleton(pose)
    f = Field(groups=6)
    eye = np.eye(3)

    def on(bone, x, y, z):
        return at[bone] + frame[bone] @ np.array([x, y, z], float)

    # Where two solids overlap completely the blend adds a sixth of its width. Ends inside a joint are thinner by that.
    def ends(values, scale=1.0, first=0.0, last=0.0):
        v = np.array(values, float) * scale
        v[0] -= first / 6
        v[-1] -= last / 6
        return v

    # Forearm and the block of the palm meet inside the wrist.
    wrist = 20.0
    mm = np.array([0, 14, 34, 60, 95, 135, 178, FOREARM_LENGTH]) / FOREARM_LENGTH
    f.segment(0, 0, at[FOREARM], frame[FOREARM], FOREARM_LENGTH, (mm, [22.8, 23.6, 24.9, 27.0, 30.4, 34.2, 37.6, 39.5]),
              (mm, [12.0, 13.2, 15.4, 18.2, 21.5, 25.0, 28.2, 30.0]), (mm, [13.0, 14.4, 17.0, 19.8, 23.4, 27.2, 30.6, 32.5]),
              caps=(10, 14), power=2.2)  # fmt: skip
    f.segment(0, wrist, (0, 0, 0), eye, 76, ([0, 0.18, 0.4, 0.7, 1], [22.8, 24.4, 28.5, 32.6, 33.5]),
              ([0, 0.18, 0.4, 0.7, 1], [12.0, 13.2, 13.3, 10.5, 7.5]), ([0, 0.2, 0.45, 0.75, 1], [13.0, 15.0, 16.8, 14.0, 10.0]),
              side=([0, 0.4, 1], [0, 0.6, 3.0]), caps=(10, 12), power=2.4)  # fmt: skip

    # Four rays from the wrist to the knuckles.
    for first, (root, _, g) in FINGERS.items():
        a, b = np.array(RAYS[first], float), np.array(root)
        along = b - a
        length = np.linalg.norm(along)
        along /= length
        across = np.cross(along, (0, 0, 1))
        across /= np.linalg.norm(across)
        ray = np.stack([across, along, np.cross(across, along)], 1)
        f.segment(0, 9, a, ray, length, ([0, 0.5, 1], [7.5, 9.2 * g, 10.0 * g]), ([0, 0.4, 0.8, 1], [6.5, 9.0, 8.4, 9.3 * g]),
                  ([0, 0.5, 1], [8.0, 13.0, 12.6 * g]), caps=(7, 9.3 * g))  # fmt: skip
    # Ball of the thumb, edge of the hand, pads below the fingers, muscle between thumb and index finger.
    f.segment(0, 13, at[THUMB], frame[THUMB], THUMB_LENGTHS[0], ([0, 0.4, 0.75, 1], [12.0, 13.2, 11.6, 10.0]),
              ([0, 0.5, 1], [9.4, 9.6, 8.9]), ([0, 0.35, 0.7, 1], [13.0, 15.0, 12.6, 10.0]), caps=(12, 9.0))  # fmt: skip
    f.ellipsoid(0, 14, (23.5, 35, -7.5), rz(-6), (11.5, 31, 12))
    f.cone(0, 10, (-21, 80, -8), (26, 70, -9.5), 6.6, 6.0)
    f.ellipsoid(0, 12, (-23, 56, -1.5), rz(12), (7.5, 26, 9))
    # Web: ribs from the root of the thumb to a sagging line between both knuckles.
    p, q = on(THUMB, 3, 40, 2), np.array([-27.5, 71.0, -4.0])
    sag = on(THUMB, 9, 16, 0) * 0.5 + np.array([-21.0, 44.0, -3.0]) * 0.5
    root = np.array([-16.0, 34.0, -6.0])
    for s in np.linspace(0.06, 0.94, 9):
        edge = (1 - s) ** 2 * p + 2 * s * (1 - s) * sag + s * s * q
        f.cone(0, 10, root, edge, 7.0, 3.6)
    # Webs between the fingers move with the first bones.
    for a, b in ((INDEX, MIDDLE), (MIDDLE, RING), (RING, LITTLE)):
        f.cone(0, 8, on(a, 0, FINGERS[a][1][0] * 0.34, -2.5), on(b, 0, FINGERS[b][1][0] * 0.34, -2.5), 4.6, 4.6)

    # Fingers.
    k2, k3 = 6.0, 5.0
    for group, (first, (_, lengths, g)) in enumerate(FINGERS.items(), 2):
        a, b, _ = lengths
        f.segment(group, 0, at[first], frame[first], a, ([0, 0.2, 0.45, 0.7, 0.88, 1], ends([9.6, 9.4, 8.9, 8.5, 8.5, 8.6], g, 0, k2)),
                  ([0, 0.2, 0.45, 0.7, 0.88, 1], ends([9.0, 8.4, 7.7, 7.4, 7.6, 7.9], g, 0, k2)),
                  ([0, 0.25, 0.5, 0.75, 1], ends([9.5, 9.8, 9.3, 8.3, 7.2], g, 0, k2)), caps=(8.5 * g, 7.0 * g))  # fmt: skip
        f.segment(group, k2, at[first + 1], frame[first + 1], b, ([0, 0.3, 0.6, 1], ends([8.6, 8.0, 7.6, 7.5], g, k2, k3)),
                  ([0, 0.3, 0.6, 1], ends([7.9, 7.0, 6.4, 6.3], g, k2, k3)), ([0, 0.3, 0.6, 1], ends([7.2, 7.9, 7.7, 6.6], g, k2, k3)),
                  caps=(7.0 * g, 5.8 * g))  # fmt: skip
        start, cap, depth, half = PAD[first + 2]
        f.segment(group, k3, at[first + 2], frame[first + 2], start, ([0, 0.5, 0.9, 1], ends([7.5 * g, 7.25 * g, half, half], 1, k3)),
                  ([0, 0.5, 0.9, 1], ends([6.3, 5.6, 5.2, 5.2], g, k3)), ([0, 0.5, 0.9, 1], ends([6.6 * g, 7.1 * g, depth, depth], 1, k3)),
                  caps=(5.8 * g, cap), power=2.2)  # fmt: skip
    # Thumb.
    f.segment(1, 0, at[THUMB + 1], frame[THUMB + 1], THUMB_LENGTHS[1], ([0, 0.25, 0.5, 0.75, 1], ends([10.2, 9.9, 9.5, 9.5, 9.8], 1, 0, k2)),
              ([0, 0.25, 0.5, 0.75, 1], ends([9.2, 8.6, 7.9, 7.8, 8.2], 1, 0, k2)),
              ([0, 0.25, 0.5, 0.75, 1], ends([10.4, 10.1, 9.4, 8.6, 8.1], 1, 0, k2)), caps=(9.5, 7.4))  # fmt: skip
    start, cap, depth, half = PAD[THUMB + 2]
    f.segment(1, k2, at[THUMB + 2], frame[THUMB + 2], start, ([0, 0.5, 0.9, 1], ends([9.8, 9.8, half, half], 1, k2)),
              ([0, 0.5, 0.9, 1], ends([8.2, 7.0, 6.3, 6.3], 1, k2)), ([0, 0.5, 0.9, 1], ends([8.1, 8.7, depth, depth], 1, k2)),
              caps=(7.4, cap), power=2.2)  # fmt: skip

    # Bony ends of the forearm at the wrist, knuckles, tendons.
    f.spot(0, 1.7, on(FOREARM, -18.0, 17, 12), frame[FOREARM], (7.0, 9.0, 7.0))
    f.spot(0, 0.9, on(FOREARM, 21.0, 9, 2), frame[FOREARM], (7.0, 11.0, 8.0))
    for first, (root, _, g) in FINGERS.items():
        top = np.array(root) + (0, 0, 9.0 * g)
        f.stroke(0, 0.75, np.array(RAYS[first]) + (0, 6, 11), top + (0, -16, -0.5), 2.7)
        f.spot(0, 0.7, top + (0, 1, 0), eye, (5.5 * g, 6.5, 5.0))
    return f.freeze(), at, frame

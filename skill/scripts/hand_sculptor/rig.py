"""How the sculpted mesh follows the bones, and round probes that stand for the hand in collision checks."""

import numpy as np

from anatomy import BONES, FINGERS, FOREARM, INDEX, PALM, RAYS, THUMB
from bake import FIRST, local, smooth
from grip import BIND_GAP


def joint_share(points, at, frame, bone, parent, half):
    """0 before the joint at the start of `bone`, 1 behind it, measured across the plane that halves the bend."""
    along = frame[bone][:, 1] + frame[parent][:, 1]
    return smooth(-half, half, (points - at[bone]) @ (along / np.linalg.norm(along)))


def weights(field, points, at, frame):
    """Up to three bones per point with their shares."""
    d = field.parts(points)
    w = np.zeros((len(points), BONES))
    near = np.exp(-(d[:, 1:] - d[:, 1:].min(1, keepdims=True)) / 2.5)
    near /= near.sum(1, keepdims=True)
    for g, first in enumerate(FIRST, 1):
        root = THUMB + 1 if first == THUMB else first
        parent = THUMB if first == THUMB else PALM
        share = joint_share(points, at, frame, root, parent, 10.0) * near[:, g - 1] * smooth(13, 3, d[:, g])
        for bone in range(root, first + 3):
            on = share if bone == first + 2 else share * (1 - joint_share(points, at, frame, bone + 1, bone, 6.5))
            w[:, bone] += on
            share = share - on
    # Ball of the thumb: close to the first thumb bone, fading to the wrist and to the bone of the index finger.
    q = local(points, at, frame, THUMB)
    line = np.clip(q[:, 1], 0, 45)
    to_thumb = np.linalg.norm(q - np.stack([0 * line, line, 0 * line], 1), axis=1)
    base, ray = np.array(RAYS[INDEX]), np.array(FINGERS[INDEX][0]) - RAYS[INDEX]
    s = np.clip((points - base) @ ray / (ray @ ray), 0, 1)
    to_index = np.linalg.norm(points - base - s[:, None] * ray, axis=1)
    ball = smooth(-12, 14, to_index - to_thumb) * smooth(-2, 26, q[:, 1])
    rest = 1 - w.sum(1)
    w[:, THUMB] += rest * ball
    rest = rest * (1 - ball)
    arm = smooth(-16, 20, local(points, at, frame, FOREARM)[:, 1])
    w[:, FOREARM] = rest * arm
    w[:, PALM] = rest * (1 - arm)
    order = np.argsort(-w, axis=1)[:, :3]
    share = np.take_along_axis(w, order, 1)
    return order, share / share.sum(1, keepdims=True)


def pose_matrices(grips, R):
    """Per curl, gap and bone a 3x4 matrix from the sculpted hand to the posed hand, both in the grip frame."""
    _, at0, frame0, mid0 = grips[0.0, BIND_GAP]
    out = np.zeros((len(grips), BONES, 3, 4))
    for k, (_, at, frame, mid) in enumerate(grips.values()):
        for b in range(BONES):
            turn = R.T @ frame[b] @ frame0[b].T @ R
            out[k, b, :, :3] = turn
            out[k, b, :, 3] = R.T @ (at[b] - mid) - turn @ (R.T @ (at0[b] - mid0))
    return out


def probes(field, points, spacing=3.0, slack=2.2, cover=0.975):
    """Few balls inside the flesh that reach every part of the surface up to `slack` mm (more in the big forearm)."""
    low, high = points.min(0), points.max(0)
    axes = [np.arange(a, b, spacing) for a, b in zip(low, high, strict=True)]
    c = np.stack(np.meshgrid(*axes, indexing="ij"), -1).reshape(-1, 3)
    r = -field.distance(c)
    c, r = c[r > 3.5], r[r > 3.5]
    allowed = np.interp(points[:, 1], [-120, -30], [4.0, slack])
    covers = np.zeros((len(c), len(points)), bool)
    for i in range(0, len(c), 2000):
        covers[i : i + 2000] = np.linalg.norm(c[i : i + 2000, None] - points[None], axis=2) - r[i : i + 2000, None] < allowed
    left, picked = np.ones(len(points), bool), []
    while left.mean() > 1 - cover:
        gain = covers[:, left].sum(1)
        best = int(gain.argmax())
        if gain[best] == 0:
            break
        picked.append(best)
        left &= ~covers[best]
    return c[picked], r[picked]


def nearest_bone(centers, points, bones):
    return bones[((centers[:, None] - points[None]) ** 2).sum(2).argmin(1), 0]


def capsules(at, frame, out):
    """A dozen rounded sticks that cast the soft shadow of the hand: bone, both ends, both radii."""

    def on(bone, x, y, z):
        return at[bone] + frame[bone] @ np.array([x, y, z], float)

    sticks = [(FOREARM, on(FOREARM, 0, 8, 0), on(FOREARM, 0, 205, 0), 17, 33), (PALM, (-8, 6, -2), (-20, 78, -3), 14, 11),
              (PALM, (8, 6, -2), (22, 72, -4), 14, 10)]  # fmt: skip
    for first, (_, lengths, g) in FINGERS.items():
        sticks.append((first, on(first, 0, 0, 0), on(first, 0, lengths[0], 0), 9 * g, 8 * g))
        sticks.append((first + 1, on(first + 1, 0, 0, 0), on(first + 2, 0, lengths[2] - 2, -1), 7.6 * g, 6.6 * g))
    sticks.append((THUMB, on(THUMB, 0, 6, 0), on(THUMB + 1, 0, 0, 0), 12, 10))
    sticks.append((THUMB + 1, on(THUMB + 1, 0, 0, 0), on(THUMB + 2, 0, 20, -1), 9.6, 8.4))
    return [[int(b), *np.round(out(p), 1).tolist(), *np.round(out(q), 1).tolist(), round(r, 1), round(s, 1)] for b, p, q, r, s in sticks]

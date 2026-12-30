"""Smooth distance fields that are fast enough to sculpt with.

A shape is a list of solids (tapered segments, ellipsoids, round cones) that melt into each other, plus soft
brush strokes that raise or lower the finished surface by a fraction of a millimeter.
"""

import numpy as np
from numba import njit, prange
from scipy.interpolate import PchipInterpolator

KNOTS = 17  # samples per segment profile, read back with a cubic so that shading never shows them
SEGMENT, ELLIPSOID, CONE = 0, 1, 2
SPOT, STROKE = 0, 1


def profile(ts, values):
    """Even samples of a curve through a few hand-picked radii, without overshoot."""
    return PchipInterpolator(ts, values)(np.linspace(0, 1, KNOTS))


class Field:
    """Collects solids and strokes per group. Group 0 melts into the others. Those melt into each other close to
    group 0, like the webs between fingers, and only touch further out."""

    def __init__(self, groups, melt=9.0, web=(8.0, 14.0), touch=1.2):
        self.groups, self.join = groups, (melt, *web, touch)
        self.solids, self.strokes = [], []

    def segment(self, group, k, origin, frame, length, half, back, front, *, side=None, caps=(6.0, 6.0), power=2.0):
        """`half`, `back`, `front`, `side`: half width, height above and below the bone, and its shift across, as (t, values)."""
        rows = np.zeros((4, KNOTS))
        for row, curve in zip(rows, (half, back, front, side), strict=True):
            if curve is not None:
                row[:] = profile(*curve)
        self.solids.append((group, k, SEGMENT, origin, frame, (length, *caps, power), rows))

    def ellipsoid(self, group, k, center, frame, radii):
        self.solids.append((group, k, ELLIPSOID, center, frame, (*radii, 2.0), np.zeros((4, KNOTS))))

    def cone(self, group, k, a, b, ra, rb):
        frame = np.zeros((3, 3))
        frame[0] = np.subtract(b, a)
        self.solids.append((group, k, CONE, a, frame, (ra, rb, 0, 0), np.zeros((4, KNOTS))))

    def spot(self, group, height, center, frame, sigma):
        self.strokes.append((group, height, SPOT, center, frame, sigma))

    def stroke(self, group, height, a, b, sigma):
        frame = np.zeros((3, 3))
        frame[0] = np.subtract(b, a)
        self.strokes.append((group, height, STROKE, a, frame, (sigma, sigma, sigma)))

    def freeze(self):
        order = sorted(range(len(self.solids)), key=lambda i: self.solids[i][0])
        s = [self.solids[i] for i in order]
        b = self.strokes or [(0, 0.0, SPOT, (0, 0, 0), np.eye(3), (1, 1, 1))]
        self.packed = (
            np.array([x[0] for x in s], np.int64), np.array([x[1] for x in s], float), np.array([x[2] for x in s], np.int64),
            np.array([x[3] for x in s], float), np.array([x[4] for x in s], float), np.array([x[5] for x in s], float),
            np.array([x[6] for x in s], float),
            np.array([x[0] for x in b], np.int64), np.array([x[1] for x in b], float), np.array([x[2] for x in b], np.int64),
            np.array([x[3] for x in b], float), np.array([x[4] for x in b], float), np.array([x[5] for x in b], float),
            np.array(self.join, float), int(self.groups),
        )  # fmt: skip
        return self

    def distance(self, points):
        return _many(np.ascontiguousarray(points, float).reshape(-1, 3), self.packed)

    def parts(self, points):
        """Distance to every group alone, one column per group."""
        return _groups(np.ascontiguousarray(points, float).reshape(-1, 3), self.packed)

    def normals(self, points, eps=0.45):
        g = _gradient(np.ascontiguousarray(points, float).reshape(-1, 3), eps, self.packed)
        return g / np.maximum(np.linalg.norm(g, axis=1, keepdims=True), 1e-12)

    def project(self, points, steps=6, eps=0.3):
        """Move points onto the surface."""
        p = np.array(points, float)
        for _ in range(steps):
            d = self.distance(p)
            g = _gradient(p, eps, self.packed)
            p -= np.clip(d / np.maximum((g * g).sum(1), 0.05), -1.5, 1.5)[:, None] * g
        return p

    def occlusion(self, points, normals, rays=192, reach=55.0, lift=0.7):
        return _occlusion(np.ascontiguousarray(points, float), np.ascontiguousarray(normals, float), rays, reach, lift, self.packed)


@njit(cache=True, inline="always")
def _melt(a, b, k):
    # Cubic blend: its second derivative is continuous, so the seam does not show in the highlights.
    if k <= 0.0:
        return min(a, b)
    h = max(k - abs(a - b), 0.0) / k
    return min(a, b) - h * h * h * k / 6.0


@njit(cache=True)
def _curve(row, t):
    x = t * (KNOTS - 1)
    i = min(int(x), KNOTS - 2)
    f = x - i
    p1, p2 = row[i], row[i + 1]
    p0 = row[i - 1] if i > 0 else 2 * p1 - p2
    p3 = row[i + 2] if i < KNOTS - 2 else 2 * p2 - p1
    return p1 + 0.5 * f * (p2 - p0 + f * (2 * p0 - 5 * p1 + 4 * p2 - p3 + f * (3 * (p1 - p2) + p3 - p0)))


@njit(cache=True)
def _solid(px, py, pz, kind, o, m, a, rows):
    x, y, z = px - o[0], py - o[1], pz - o[2]
    if kind == CONE:
        bx, by, bz = m[0, 0], m[0, 1], m[0, 2]
        t = min(max((x * bx + y * by + z * bz) / (bx * bx + by * by + bz * bz), 0.0), 1.0)
        dx, dy, dz = x - t * bx, y - t * by, z - t * bz
        return np.sqrt(dx * dx + dy * dy + dz * dz) - (a[0] + (a[1] - a[0]) * t)
    # The columns of the frame are the axes of the bone: across, along, back of the hand.
    u = m[0, 0] * x + m[1, 0] * y + m[2, 0] * z
    v = m[0, 1] * x + m[1, 1] * y + m[2, 1] * z
    w = m[0, 2] * x + m[1, 2] * y + m[2, 2] * z
    if kind == ELLIPSOID:
        ru, rv, rw = a[0], a[1], a[2]
        power = 2.0
    else:
        c = min(max(v, 0.0), a[0])
        t = c / a[0]
        v -= c
        rv = a[1] if v < 0 else a[2]
        u -= _curve(rows[3], t)
        ru = _curve(rows[0], t)
        rw = _curve(rows[1], t) if w > 0 else _curve(rows[2], t)
        power = a[3]
    u, v, w = abs(u) / ru, abs(v) / rv, abs(w) / rw
    if power == 2.0:
        k1 = np.sqrt(u * u + v * v + w * w)
        k2 = np.sqrt((u / ru) ** 2 + (v / rv) ** 2 + (w / rw) ** 2)
        return k1 * (k1 - 1.0) / max(k2, 1e-9)
    q = power - 1.0
    uq, vq, wq = u**q, v**q, w**q
    k1 = (uq * u + vq * v + wq * w) ** (1.0 / power)
    k2 = np.sqrt((uq / ru) ** 2 + (vq / rv) ** 2 + (wq / rw) ** 2)
    return (k1 - 1.0) * k1**q / max(k2, 1e-9)


@njit(cache=True)
def _each(px, py, pz, F, out):
    group, k, kind, origin, frame, args, rows, bgroup, height, bkind, bat, bframe, sigma, join, n = F
    out[:] = 1e9
    for i in range(group.shape[0]):
        d = _solid(px, py, pz, kind[i], origin[i], frame[i], args[i], rows[i])
        g = group[i]
        out[g] = d if out[g] > 1e8 else _melt(out[g], d, k[i])
    for i in range(bgroup.shape[0]):
        x, y, z = px - bat[i, 0], py - bat[i, 1], pz - bat[i, 2]
        m = bframe[i]
        if bkind[i] == STROKE:
            bx, by, bz = m[0, 0], m[0, 1], m[0, 2]
            t = min(max((x * bx + y * by + z * bz) / (bx * bx + by * by + bz * bz), 0.0), 1.0)
            x, y, z = x - t * bx, y - t * by, z - t * bz
            e = (x * x + y * y + z * z) / (sigma[i, 0] ** 2)
        else:
            u = m[0, 0] * x + m[1, 0] * y + m[2, 0] * z
            v = m[0, 1] * x + m[1, 1] * y + m[2, 1] * z
            w = m[0, 2] * x + m[1, 2] * y + m[2, 2] * z
            e = (u / sigma[i, 0]) ** 2 + (v / sigma[i, 1]) ** 2 + (w / sigma[i, 2]) ** 2
        if e < 18.0:
            out[bgroup[i]] -= height[i] * np.exp(-0.5 * e)


@njit(cache=True)
def _one(px, py, pz, F, out):
    _each(px, py, pz, F, out)
    melt, web, reach, touch = F[13]
    near = min(max(1.0 - out[0] / reach, 0.0), 1.0)
    k = touch + (web - touch) * near * near * (3.0 - 2.0 * near)
    best = out[1]
    for g in range(2, F[14]):
        best = _melt(best, out[g], k)
    return _melt(out[0], best, melt)


@njit(cache=True, parallel=True)
def _many(P, F):
    d = np.empty(P.shape[0])
    for i in prange(P.shape[0]):
        d[i] = _one(P[i, 0], P[i, 1], P[i, 2], F, np.empty(F[14]))
    return d


@njit(cache=True, parallel=True)
def _groups(P, F):
    d = np.empty((P.shape[0], F[14]))
    for i in prange(P.shape[0]):
        _each(P[i, 0], P[i, 1], P[i, 2], F, d[i])
    return d


@njit(cache=True, parallel=True)
def _gradient(P, e, F):
    g = np.empty_like(P)
    for i in prange(P.shape[0]):
        x, y, z = P[i]
        out = np.empty(F[14])
        g[i, 0] = (_one(x + e, y, z, F, out) - _one(x - e, y, z, F, out)) / (2 * e)
        g[i, 1] = (_one(x, y + e, z, F, out) - _one(x, y - e, z, F, out)) / (2 * e)
        g[i, 2] = (_one(x, y, z + e, F, out) - _one(x, y, z - e, F, out)) / (2 * e)
    return g


@njit(cache=True, parallel=True)
def _occlusion(P, N, rays, reach, lift, F):
    """Cosine-weighted share of the sky that each point sees."""
    seen = np.empty(P.shape[0])
    golden = np.pi * (3.0 - np.sqrt(5.0))
    for i in prange(P.shape[0]):
        out = np.empty(F[14])
        n = N[i]
        if abs(n[2]) < 0.9:
            tx, ty, tz = -n[1], n[0], 0.0
        else:
            tx, ty, tz = 0.0, -n[2], n[1]
        s = 1.0 / np.sqrt(tx * tx + ty * ty + tz * tz)
        tx, ty, tz = tx * s, ty * s, tz * s
        bx, by, bz = n[1] * tz - n[2] * ty, n[2] * tx - n[0] * tz, n[0] * ty - n[1] * tx
        total = 0.0
        for j in range(rays):
            r2 = (j + 0.5) / rays
            r, c, a = np.sqrt(r2), np.sqrt(1.0 - r2), golden * j
            ca, sa = r * np.cos(a), r * np.sin(a)
            dx = ca * tx + sa * bx + c * n[0]
            dy = ca * ty + sa * by + c * n[1]
            dz = ca * tz + sa * bz + c * n[2]
            x, y, z = P[i, 0] + n[0] * lift, P[i, 1] + n[1] * lift, P[i, 2] + n[2] * lift
            t, light = 0.0, 1.0
            for _ in range(48):
                d = _one(x + dx * t, y + dy * t, z + dz * t, F, out)
                if d < 0.05:
                    # What is far away hides less.
                    light = min(1.0, t / reach) ** 1.5
                    break
                t += max(d * 0.85, 0.25)
                if t > reach:
                    break
            total += light
        seen[i] = total / rays
    return seen

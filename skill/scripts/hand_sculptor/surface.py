"""From a distance field to a closed triangle mesh: surface nets, then an adaptive remesh on the field itself."""

import numpy as np
from numba import njit


def grid(field, low, high, step):
    axes = [np.arange(a, b + step, step) for a, b in zip(low, high, strict=True)]
    shape = tuple(len(a) for a in axes)
    values = np.empty(shape)
    yz = np.stack(np.meshgrid(axes[1], axes[2], indexing="ij"), -1).reshape(-1, 2)
    points = np.empty((len(yz), 3))
    points[:, 1:] = yz
    for i, x in enumerate(axes[0]):
        points[:, 0] = x
        values[i] = field.distance(points).reshape(shape[1:])
    return values


@njit(cache=True)
def _nets(d, low, step):
    nx, ny, nz = d.shape
    index = -np.ones((nx, ny, nz), np.int64)
    verts, quads = [], []
    for i in range(nx - 1):
        for j in range(ny - 1):
            for k in range(nz - 1):
                n, sx, sy, sz = 0, 0.0, 0.0, 0.0
                for axis in range(3):
                    for a in range(2):
                        for b in range(2):
                            if axis == 0:
                                p, q = (i, j + a, k + b), (i + 1, j + a, k + b)
                            elif axis == 1:
                                p, q = (i + a, j, k + b), (i + a, j + 1, k + b)
                            else:
                                p, q = (i + a, j + b, k), (i + a, j + b, k + 1)
                            u, v = d[p], d[q]
                            if (u < 0) != (v < 0):
                                t = u / (u - v)
                                sx += p[0] + (q[0] - p[0]) * t
                                sy += p[1] + (q[1] - p[1]) * t
                                sz += p[2] + (q[2] - p[2]) * t
                                n += 1
                if n:
                    index[i, j, k] = len(verts)
                    verts.append((low[0] + step * sx / n, low[1] + step * sy / n, low[2] + step * sz / n))
    for i in range(1, nx - 1):
        for j in range(1, ny - 1):
            for k in range(1, nz - 1):
                inside = d[i, j, k] < 0
                if inside != (d[i + 1, j, k] < 0):
                    q = (index[i, j - 1, k - 1], index[i, j, k - 1], index[i, j, k], index[i, j - 1, k])
                    quads.append(q if inside else (q[3], q[2], q[1], q[0]))
                if inside != (d[i, j + 1, k] < 0):
                    q = (index[i - 1, j, k - 1], index[i - 1, j, k], index[i, j, k], index[i, j, k - 1])
                    quads.append(q if inside else (q[3], q[2], q[1], q[0]))
                if inside != (d[i, j, k + 1] < 0):
                    q = (index[i - 1, j - 1, k], index[i, j - 1, k], index[i, j, k], index[i - 1, j, k])
                    quads.append(q if inside else (q[3], q[2], q[1], q[0]))
    return np.array(verts), np.array(quads)


def nets(field, low, high, step):
    """A dense, evenly spaced closed mesh of the surface."""
    v, q = _nets(grid(field, low, high, step), np.asarray(low, float), float(step))
    v = field.project(v)
    a = np.linalg.norm(v[q[:, 0]] - v[q[:, 2]], axis=1)
    b = np.linalg.norm(v[q[:, 1]] - v[q[:, 3]], axis=1)
    short = (a <= b)[:, None]
    first = np.where(short, q[:, [0, 1, 2]], q[:, [0, 1, 3]])
    second = np.where(short, q[:, [0, 2, 3]], q[:, [1, 2, 3]])
    return v, np.concatenate([first, second])


class Remesher:
    """Splits, collapses and flips edges until every edge has the length that the local curvature asks for.

    `ring[u][v] = w` says that u, v, w is a triangle, counterclockwise from outside.
    """

    def __init__(self, field, vertices, faces, error, shortest, longest, stretch=1.8):
        self.field, self.error, self.shortest, self.longest, self.stretch = field, error, shortest, longest, stretch
        self.p = {i: p for i, p in enumerate(np.asarray(vertices, float))}
        self.ring = {i: {} for i in self.p}
        for a, b, c in np.asarray(faces).tolist():
            self.ring[a][b], self.ring[b][c], self.ring[c][a] = c, a, b
        self.next = len(self.p)
        self.measure()

    def measure(self):
        """Normals, and per vertex the metric in which a good edge has length 1."""
        keys = list(self.p)
        p = np.array([self.p[k] for k in keys])
        n = self.field.normals(p)
        t = np.cross(n, np.where(np.abs(n[:, :1]) < 0.7, [[1.0, 0, 0]], [[0, 1.0, 0]]))
        t /= np.linalg.norm(t, axis=1, keepdims=True)
        s = np.cross(n, t)
        e = 1.3
        dt = (self.field.normals(p + e * t) - self.field.normals(p - e * t)) / (2 * e)
        ds = (self.field.normals(p + e * s) - self.field.normals(p - e * s)) / (2 * e)
        shape = np.empty((len(p), 2, 2))
        shape[:, 0, 0], shape[:, 1, 1] = (dt * t).sum(1), (ds * s).sum(1)
        shape[:, 0, 1] = shape[:, 1, 0] = ((dt * s).sum(1) + (ds * t).sum(1)) / 2
        bend, axes = np.linalg.eigh(shape)
        size = np.sqrt(np.maximum(6 * self.error / np.maximum(np.abs(bend), 1e-5) - 3 * self.error**2, 1e-6))
        size = np.clip(size, self.shortest, self.longest)
        size = np.minimum(size, size.min(1, keepdims=True) * self.stretch)
        # Neighbors may not differ much, or the triangles between them get bad.
        index = {k: i for i, k in enumerate(keys)}
        a, b = np.array([(index[u], index[v]) for u in keys for v in self.ring[u]]).T
        far = np.linalg.norm(p[a] - p[b], axis=1) * 0.28
        for _ in range(12):
            for c in (0, 1):
                np.minimum.at(size[:, c], a, size[b].min(1) * self.stretch**0.5 + far)
        d = np.stack([t, s], 1)
        across = np.einsum("nki,nkc->nci", d, axes)
        metric = np.einsum("nci,ncj,nc->nij", across, across, size**-2.0) + np.einsum("ni,nj,n->nij", n, n, size.min(1) ** -2.0)
        self.n = dict(zip(keys, n, strict=True))
        self.m = dict(zip(keys, metric, strict=True))

    def length(self, u, v):
        e = self.p[u] - self.p[v]
        return float(np.sqrt(e @ (self.m[u] + self.m[v]) @ e * 0.5))

    def normal(self, a, b, c):
        return np.cross(self.p[b] - self.p[a], self.p[c] - self.p[a])

    def edges(self):
        return [(u, v) for u in self.ring for v in self.ring[u] if u < v]

    def cut(self, a, b, c):
        for u, v in ((a, b), (b, c), (c, a)):
            del self.ring[u][v]

    def add(self, a, b, c):
        self.ring[a][b], self.ring[b][c], self.ring[c][a] = c, a, b

    def split(self, u, v):
        a, b = self.ring[u][v], self.ring[v][u]
        m, self.next = self.next, self.next + 1
        self.p[m] = (self.p[u] + self.p[v]) / 2
        self.n[m] = self.n[u] + self.n[v]
        self.m[m] = (self.m[u] + self.m[v]) / 2
        self.ring[m] = {}
        self.cut(u, v, a)
        self.cut(v, u, b)
        for t in ((u, m, a), (m, v, a), (v, m, b), (m, u, b)):
            self.add(*t)
        return m

    def collapse(self, u, v):
        """Merges u into v unless that would fold or pinch the surface."""
        a, b = self.ring[u][v], self.ring[v][u]
        if set(self.ring[u]) & set(self.ring[v]) != {a, b} or len(self.ring[a]) <= 3 or len(self.ring[b]) <= 3:
            return False
        rest = [(w, x) for w, x in self.ring[u].items() if v not in (w, x)]
        for w, x in rest:
            if self.length(v, w) > 1.38:
                return False
            new, old = self.normal(v, w, x), self.normal(u, w, x)
            size = np.linalg.norm(new) * np.linalg.norm(old)
            if new @ old < 0.55 * size or new @ self.n[v] <= 0:
                return False
        for w, x in list(self.ring[u].items()):
            self.cut(u, w, x)
        for w, x in rest:
            self.add(v, w, x)
        for store in (self.ring, self.p, self.n, self.m):
            del store[u]
        return True

    def flip(self, u, v):
        """Uses the other diagonal of the two triangles at an edge when it is shorter."""
        a, b = self.ring[u][v], self.ring[v][u]
        if b in self.ring[a] or len(self.ring[u]) <= 4 or len(self.ring[v]) <= 4:
            return False
        if self.length(a, b) > 0.97 * self.length(u, v):
            return False
        first, second = self.normal(a, u, b), self.normal(b, v, a)
        mean = self.n[u] + self.n[v] + self.n[a] + self.n[b]
        if first @ mean <= 0.2 * np.linalg.norm(first) * np.linalg.norm(mean) or second @ mean <= 0.2 * np.linalg.norm(second) * np.linalg.norm(mean):
            return False
        self.cut(u, v, a)
        self.cut(v, u, b)
        self.add(a, u, b)
        self.add(b, v, a)
        return True

    def relax(self, amount=0.7):
        keys = list(self.p)
        index = {k: i for i, k in enumerate(keys)}
        p = np.array([self.p[k] for k in keys])
        n = np.array([self.n[k] for k in keys])
        n /= np.linalg.norm(n, axis=1, keepdims=True)
        m = np.array([self.m[k] for k in keys])
        a, b, c = np.array([(index[u], index[v], index[w]) for u in keys for v, w in self.ring[u].items()]).T
        middle = (p[a] + p[b] + p[c]) / 3
        area = np.linalg.norm(np.cross(p[b] - p[a], p[c] - p[a]), axis=1)
        weight = area * np.sqrt(np.linalg.det((m[a] + m[b] + m[c]) / 3)) ** (2 / 3)
        total, pull = np.zeros(len(p)), np.zeros_like(p)
        np.add.at(total, a, weight)
        np.add.at(pull, a, weight[:, None] * middle)
        move = pull / total[:, None] - p
        move -= (move * n).sum(1, keepdims=True) * n
        p = self.field.project(p + amount * move, steps=3)
        self.p = dict(zip(keys, p, strict=True))

    def improve(self):
        """One round of all steps. The mesh settles after about ten."""
        for u, v in self.edges():
            if v in self.ring[u] and self.length(u, v) > 4 / 3:
                self.split(u, v)
        for u, v in sorted(self.edges(), key=lambda e: self.length(*e)):
            if u in self.ring and v in self.ring[u] and self.length(u, v) < 0.78:
                self.collapse(u, v) or self.collapse(v, u)
        for _ in range(3):
            if sum([self.flip(u, v) for u, v in self.edges() if v in self.ring[u]]) < 5:
                break
        self.relax()
        self.measure()

    def result(self):
        index = {k: i for i, k in enumerate(self.p)}
        faces = [(index[u], index[v], index[w]) for u in self.ring for v, w in self.ring[u].items() if u < v and u < w]
        return np.array(list(self.p.values())), np.array(faces)

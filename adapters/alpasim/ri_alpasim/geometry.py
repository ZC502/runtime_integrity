"""Pose, trajectory and unordered candidate-set comparison in a declared rig frame."""

from dataclasses import dataclass

import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.spatial.transform import Rotation, Slerp


def vec(p):
    return [p.vec.x, p.vec.y, p.vec.z]


def quat(p):
    return [p.quat.x, p.quat.y, p.quat.z, p.quat.w]


def pose(p):
    if p is None or not p.HasField("vec") or not p.HasField("quat"):
        return None
    v, q = np.array(vec(p)), np.array(quat(p))
    if not np.isfinite([*v, *q]).all() or abs(np.linalg.norm(q) - 1) > 0.01:
        return None
    m = np.eye(4)
    m[:3, :3] = Rotation.from_quat(q).as_matrix()
    m[:3, 3] = v
    return m


def invert(m):
    n = np.eye(4)
    n[:3, :3] = m[:3, :3].T
    n[:3, 3] = -n[:3, :3] @ m[:3, 3]
    return n


def pose_diff(a, b):
    return dict(
        pos_mm=float(np.linalg.norm(a[:3, 3] - b[:3, 3]) * 1e3),
        angle_deg=float(np.rad2deg(Rotation.from_matrix(a[:3, :3].T @ b[:3, :3]).magnitude())),
    )


@dataclass
class Path3:
    ts: np.ndarray
    xyz: np.ndarray
    r: Rotation

    @classmethod
    def read(cls, trajectory):
        if trajectory is None or not trajectory.poses:
            return None
        p = trajectory.poses
        if any(not a.pose.HasField("vec") or not a.pose.HasField("quat") for a in p):
            return None
        t = np.array([a.timestamp_us for a in p], dtype=np.int64)
        x = np.array([vec(a.pose) for a in p])
        q = np.array([quat(a.pose) for a in p])
        if (
            (np.diff(t) <= 0).any()
            or not np.isfinite(x).all()
            or not np.isfinite(q).all()
            or np.any(abs(np.linalg.norm(q, axis=1) - 1) > 0.01)
        ):
            return None
        return cls(t, x, Rotation.from_quat(q))

    def rel(self, base):
        inv = Rotation.from_matrix(base[:3, :3]).inv()
        return Path3(self.ts, inv.apply(self.xyz - base[:3, 3]), inv * self.r)

    def at(self, targets):
        t = np.asarray(targets, dtype=np.int64)
        if t[0] < self.ts[0] or t[-1] > self.ts[-1]:
            return None
        if np.array_equal(self.ts, t):
            return self
        if len(self.ts) < 2:
            return None
        z = self.ts[0]
        x = np.stack([np.interp(t - z, self.ts - z, row) for row in self.xyz.T], axis=1)
        return Path3(t, x, Slerp(self.ts - z, self.r)(t - z))

    def matrix(self, i=0):
        m = np.eye(4)
        m[:3, :3] = self.r[i].as_matrix()
        m[:3, 3] = self.xyz[i]
        return m

    def diff(self, b, shift_us=0):
        if len(self.ts) != len(b.ts):
            return {"grid": "point_count", "counts": [len(self.ts), len(b.ts)]}
        delta = b.ts - self.ts - shift_us
        if np.any(delta):
            j = int(np.argmax(abs(delta)))
            return dict(grid="time", dt_us=int(delta[j]), point=j)
        # Relative rotations on SO(3) are invariant to a complete sign flip at any link.
        ang = np.rad2deg((self.r.inv() * b.r).magnitude())
        dx = np.linalg.norm(self.xyz - b.xyz, axis=1) * 1000
        return dict(
            pos_mm=float(dx.max()),
            angle_deg=float(ang.max()),
            point=int(np.argmax(dx)),
            angle_point=int(np.argmax(ang)),
        )

    def snapshot(self):
        return dict(t_us=self.ts.tolist(), xyz_m=self.xyz.tolist(), xyzw=self.r.as_quat().tolist())


def cost(e, limits):
    return (
        1e12
        if "grid" in e
        else max(e["pos_mm"] / limits["pos_mm"], e["angle_deg"] / limits["angle_deg"])
    )


def candidate_info(bag, plan, limits):
    if plan is None or not bag or any(a is None for a in bag):
        return dict(count=len(bag), matches=None, nearest=None)
    errors = [a.diff(plan) for a in bag]
    distances = [cost(e, limits) for e in errors]
    order = np.argsort(distances)
    nearest = int(order[0])
    return dict(
        count=len(bag),
        matches=[i for i, d in enumerate(distances) if d <= 1],
        nearest=None if "grid" in errors[nearest] else nearest,
        nearest_error=errors[nearest],
    )


def assign(a, b, limits, shift):
    """One-to-one set matching. Prioritize the count within tolerance over total cost."""
    if not a or not b or any(x is None for x in a + b):
        return None
    if len(a) != len(b):
        return dict(same=False, counts=[len(a), len(b)])
    if len(a) > 64:
        return None
    # Use vectorized quaternion distances, reducing Python overhead for multi-plan drivers.
    n = len(a)
    if all(np.array_equal(p.ts, a[0].ts) for p in a) and all(
        np.array_equal(p.ts - shift, a[0].ts) for p in b
    ):
        bx = np.array([p.xyz for p in b])
        bq = np.array([p.r.as_quat() for p in b])
        scale = []
        for p in a:
            pos = np.linalg.norm(bx - p.xyz, axis=2).max(axis=1) * 1000
            q = p.r.as_quat()
            # min chord length of equivalent signed lifts, stable near zero.
            chord = np.minimum(np.linalg.norm(bq - q, axis=2), np.linalg.norm(bq + q, axis=2)).max(
                axis=1
            )
            angle = np.rad2deg(4 * np.arcsin(np.clip(chord / 2, 0, 1)))
            scale.append(np.maximum(pos / limits["pos_mm"], angle / limits["angle_deg"]))
        score = np.array(scale)
    else:
        score = np.array([[cost(p.diff(q, shift), limits) for q in b] for p in a])
    _, idx = linear_sum_assignment((score > 1) * (n + 1) + np.minimum(score, 1))
    d = score[np.arange(n), idx]
    j = int(np.argmax(d))
    return dict(
        same=bool(np.all(d <= 1)),
        map_a_to_b=idx.tolist(),
        unmatched=int(np.sum(d > 1)),
        witness_a=j,
        witness_b=int(idx[j]),
        max_pair=a[j].diff(b[int(idx[j])], shift),
    )

"""Compute forward and inverse kinematics for a URDF chain using NumPy.

The observation mover builds the chain from the live robot description."""
import math
import xml.etree.ElementTree as ET

import numpy as np

PI = math.pi


def rot_rpy(roll, pitch, yaw):
    """URDF convention: R = Rz(yaw) * Ry(pitch) * Rx(roll)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def rot_axis(axis, angle):
    """Rodrigues rotation about a unit axis."""
    a = np.asarray(axis, dtype=float)
    a = a / np.linalg.norm(a)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * (k @ k)


def make_tf(rot, xyz):
    t = np.eye(4)
    t[:3, :3] = rot
    t[:3, 3] = xyz
    return t


def _floats(text, default):
    return [float(v) for v in text.split()] if text else list(default)


class SerialChain:
    """Revolute joints with fixed transforms in between, from `base_link` to `tip_link`."""

    def __init__(self, joint_names, fixed_tfs, axes, tip_tf, lower, upper):
        self.joint_names = joint_names
        self.fixed_tfs = fixed_tfs      # transform from the previous joint frame to this joint frame (at q = 0)
        self.axes = axes
        self.tip_tf = tip_tf            # transform from the last joint frame to the tip link
        self.lower = np.array(lower, dtype=float)
        self.upper = np.array(upper, dtype=float)

    @classmethod
    def from_urdf(cls, urdf_xml, base_link, tip_link):
        root = ET.fromstring(urdf_xml)
        joint_by_child = {j.find('child').get('link'): j for j in root.findall('joint')}
        chain = []
        link = tip_link
        while link != base_link:
            joint = joint_by_child.get(link)
            if joint is None:
                raise ValueError('link %s is not below %s in the URDF' % (tip_link, base_link))
            chain.append(joint)
            link = joint.find('parent').get('link')
        chain.reverse()

        names, fixed_tfs, axes, lower, upper = [], [], [], [], []
        pending = np.eye(4)
        for joint in chain:
            origin = joint.find('origin')
            xyz = _floats(origin.get('xyz') if origin is not None else None, (0, 0, 0))
            rpy = _floats(origin.get('rpy') if origin is not None else None, (0, 0, 0))
            pending = pending @ make_tf(rot_rpy(*rpy), xyz)
            jtype = joint.get('type')
            if jtype == 'fixed':
                continue
            if jtype not in ('revolute', 'continuous'):
                raise ValueError('joint %s has unsupported type %s' % (joint.get('name'), jtype))
            axis = joint.find('axis')
            limit = joint.find('limit')
            names.append(joint.get('name'))
            fixed_tfs.append(pending)
            axes.append(_floats(axis.get('xyz') if axis is not None else None, (1, 0, 0)))
            if jtype == 'revolute' and limit is not None:
                lower.append(float(limit.get('lower', -PI)))
                upper.append(float(limit.get('upper', PI)))
            else:
                lower.append(-2 * PI)
                upper.append(2 * PI)
            pending = np.eye(4)
        return cls(names, fixed_tfs, axes, pending, lower, upper)

    def forward(self, q):
        """4x4 pose of the tip link expressed in the base link."""
        t = np.eye(4)
        for fixed, axis, qi in zip(self.fixed_tfs, self.axes, q):
            t = t @ fixed @ make_tf(rot_axis(axis, qi), (0, 0, 0))
        return t @ self.tip_tf

    def joint_origins(self, q):
        """Positions (base frame) of every joint frame and of the tip, for clearance checks."""
        t = np.eye(4)
        points = []
        for fixed, axis, qi in zip(self.fixed_tfs, self.axes, q):
            t = t @ fixed
            points.append(t[:3, 3].copy())
            t = t @ make_tf(rot_axis(axis, qi), (0, 0, 0))
        points.append((t @ self.tip_tf)[:3, 3].copy())
        return points

    def within_limits(self, q):
        return bool(np.all(q >= self.lower - 1e-9) and np.all(q <= self.upper + 1e-9))


def pose_error(current, target):
    """6-vector (position error, small-angle orientation error) from current to target."""
    pos = target[:3, 3] - current[:3, 3]
    rc, rt = current[:3, :3], target[:3, :3]
    rot = 0.5 * (np.cross(rc[:, 0], rt[:, 0]) + np.cross(rc[:, 1], rt[:, 1]) + np.cross(rc[:, 2], rt[:, 2]))
    return np.concatenate([pos, rot])


def _jacobian(chain, q, eps=1e-6):
    base = chain.forward(q)
    jac = np.zeros((6, len(q)))
    for i in range(len(q)):
        dq = np.array(q, dtype=float)
        dq[i] += eps
        jac[:, i] = pose_error(base, chain.forward(dq)) / eps
    return jac


def solve_ik(chain, target, seed, max_iter=300, pos_tol=1e-4, rot_tol=1e-3, damping=0.05):
    """Damped least-squares IK. Returns (q, converged)."""
    q = np.array(seed, dtype=float)
    for _ in range(max_iter):
        err = pose_error(chain.forward(q), target)
        if np.linalg.norm(err[:3]) < pos_tol and np.linalg.norm(err[3:]) < rot_tol:
            return q, True
        jac = _jacobian(chain, q)
        dq = jac.T @ np.linalg.solve(jac @ jac.T + (damping ** 2) * np.eye(6), err)
        step = np.linalg.norm(dq)
        if step > 0.3:
            dq *= 0.3 / step
        q = q + dq
    err = pose_error(chain.forward(q), target)
    return q, bool(np.linalg.norm(err[:3]) < pos_tol * 5 and np.linalg.norm(err[3:]) < rot_tol * 5)


def look_down_pose(position, yaw):
    """Pose whose z axis points straight down (-Z) and whose x axis has the given yaw (camera optical frame)."""
    c, s = math.cos(yaw), math.sin(yaw)
    rot = np.array([[c, s, 0.0], [s, -c, 0.0], [0.0, 0.0, -1.0]])  # columns: x, y = z cross x, z
    return make_tf(rot, position)


def _wrap_near(q, ref):
    out = np.array(q, dtype=float)
    for i in range(len(out)):
        while out[i] - ref[i] > PI:
            out[i] -= 2 * PI
        while out[i] - ref[i] < -PI:
            out[i] += 2 * PI
    return out


def solve_look_down(chain, position, seed, yaw_candidates=None, tries_per_yaw=6, rng=None):
    """Joint angles that put the chain tip at `position` (base frame) looking straight down.

    Several yaw angles and random restarts are tried; the solution closest to `seed` and inside the joint limits
    wins. Returns the joint vector or None.
    """
    rng = rng or np.random.default_rng(0)
    seed = np.array(seed, dtype=float)
    if yaw_candidates is None:
        yaw_candidates = [0.0, PI / 2, -PI / 2, PI, PI / 4, -PI / 4]
    best, best_cost = None, float('inf')
    for yaw in yaw_candidates:
        target = look_down_pose(position, yaw)
        for k in range(tries_per_yaw):
            start = seed if k == 0 else seed + rng.normal(0.0, 0.6, len(seed))
            q, ok = solve_ik(chain, target, start)
            if not ok:
                continue
            q = _wrap_near(q, seed)
            if not chain.within_limits(q):
                continue
            cost = float(np.linalg.norm(q - seed))
            if cost < best_cost:
                best, best_cost = q, cost
    return best

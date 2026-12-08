"""Damped-least-squares IK on pib's arm, solved on a kinematics-only copy of the MuJoCo model."""
import mujoco
import numpy as np

ARM = {
    "right": ["rotation_inner_shoulder_1", "rotation_shoulder_left", "central_rotator_rotation",
              "rotation_elbow", "rotate_forearm", "rotation_wrist_right"],
    "left": ["rotation_inner_shoulder", "rotation_shoulder_left_1", "central_rotator_rotation_1",
             "rotation_elbow_1", "rotate_forearm_1", "rotation_wrist_left"],
}


_EYE6 = np.eye(6)


def _cross(a, b):
    """np.cross for two 3-vectors with numpy's own formula (the same bits), without its per-call overhead:
    np.cross was 5 of a pour layout's 31 s (21 Nov)."""
    return np.array([a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]])


class ArmIK:
    def __init__(self, m, side="right", site="grasp_right"):
        self.m, self.d = m, mujoco.MjData(m)
        self.jn = ARM[side]
        self.qadr = np.array([m.joint(n).qposadr[0] for n in self.jn])
        self.dadr = np.array([m.joint(n).dofadr[0] for n in self.jn])
        self.lo = np.array([m.joint(n).range[0] for n in self.jn])
        self.hi = np.array([m.joint(n).range[1] for n in self.jn])
        self.site = m.site(site).id
        self.jp = np.zeros((3, m.nv)); self.jr = np.zeros((3, m.nv))

    def fk(self, q, qbase=None):
        if qbase is not None:
            self.d.qpos[:] = qbase
        self.d.qpos[self.qadr] = q
        mujoco.mj_kinematics(self.m, self.d)
        mujoco.mj_comPos(self.m, self.d)
        return self.d.site_xpos[self.site].copy(), self.d.site_xmat[self.site].reshape(3, 3).copy()

    def _err(self, q, pos, axes, qbase):
        p, Rm = self.fk(q, qbase)
        e = [pos - p]
        er = np.zeros(3)
        for i, (local, want, w) in enumerate(axes):
            cur = Rm[:, local] if local >= 0 else -Rm[:, -local - 1]
            er += w * _cross(cur, want)
        return e[0], er

    def solve(self, pos, axes=(), q0=None, qbase=None, iters=200, restarts=12, tol_p=0.004, tol_r=0.12,
              seed=0, w_rot=0.35, rest=None, w_rest=0.0):
        """axes: list of (local_axis_index or -(i+1) for negative axis, desired world unit vector, weight)."""
        rng = np.random.default_rng(seed)
        best = None
        starts = [q0 if q0 is not None else (self.lo + self.hi) / 2]
        starts += [rng.uniform(self.lo, self.hi) for _ in range(restarts)]
        for q in starts:
            q = np.clip(np.array(q, float), self.lo, self.hi)
            lam = 1e-2
            for it in range(iters):
                ep, er = self._err(q, pos, axes, qbase)
                mujoco.mj_jacSite(self.m, self.d, self.jp, self.jr, self.site)
                J = np.concatenate([self.jp[:, self.dadr], w_rot * self.jr[:, self.dadr]])
                e = np.concatenate([ep, w_rot * er])
                dq = J.T @ np.linalg.solve(J @ J.T + lam * _EYE6, e)
                if rest is not None and w_rest > 0:  # null-space pull toward a comfortable posture
                    N = np.eye(6) - np.linalg.pinv(J) @ J
                    dq += N @ (w_rest * (rest - q))
                q = np.clip(q + np.clip(dq, -0.3, 0.3), self.lo, self.hi)
                if np.linalg.norm(ep) < tol_p * 0.3 and np.linalg.norm(er) < tol_r * 0.3:
                    break
            ep, er = self._err(q, pos, axes, qbase)
            score = np.linalg.norm(ep) + 0.05 * np.linalg.norm(er)
            if best is None or score < best[0]:
                best = (score, q.copy(), np.linalg.norm(ep), np.linalg.norm(er))
            if best[2] < tol_p and best[3] < tol_r:
                break
        _, q, ep, er = best
        return q, (ep < tol_p and er < tol_r), ep, er

"""
VINS-Fusion - optimisation-based odometry with several sensors (Qin et al., "A general optimization-based framework for local odometry
estimation with multiple sensors" and "... for global pose estimation with multiple sensors", 2019).

Two layers:
  LOCAL   the sliding window of VINS-Mono, here with a stereo camera: smooth and precise over seconds, but it drifts slowly.
  GLOBAL  a pose graph over the whole path. Edges between neighbours come from the local layer, GPS positions pull single poses to their
          place in the world. GPS is noisy but does not drift. The result also gives the transform from the local to the global frame.
"""
import numpy as np
from slam_core import align, ate, exp_so3, jac_right, log_so3
from slam_vinsmono import estimate
from vio_core import simulate

SR, SP, SGPS = .0015, .01, .4                                # noise of local edges (rad, m) and of GPS (m)


def pose_graph(local, gps, it=15):
    """local: list of (R, p). gps: index -> position. Gauss-Newton on all poses; the system is block tridiagonal."""
    n = len(local)
    rel = [(a[0].T @ b[0], a[0].T @ (b[1] - a[1])) for a, b in zip(local[:-1], local[1:])]
    X = [(R.copy(), p.copy()) for R, p in local]
    for _ in range(it):
        D, U, b = np.zeros((n, 6, 6)), np.zeros((n, 6, 6)), np.zeros((n, 6))
        for i, (dR, dp) in enumerate(rel):
            (Ri, pi), (Rj, pj) = X[i], X[i + 1]
            q = Ri.T @ (pj - pi)
            rR = log_so3(dR.T @ Ri.T @ Rj)
            K = np.linalg.inv(jac_right(rR))
            Ji, Jj = np.zeros((6, 6)), np.zeros((6, 6))
            Ji[:3, :3], Jj[:3, :3] = -K @ Rj.T @ Ri / SR, K / SR
            Ji[3:, :3] = np.array([[0, -q[2], q[1]], [q[2], 0, -q[0]], [-q[1], q[0], 0]]) / SP
            Ji[3:, 3:], Jj[3:, 3:] = -Ri.T / SP, Ri.T / SP
            r = np.r_[rR / SR, (q - dp) / SP]
            D[i] += Ji.T @ Ji
            D[i + 1] += Jj.T @ Jj
            U[i] += Ji.T @ Jj
            b[i] -= Ji.T @ r
            b[i + 1] -= Jj.T @ r
        for i, z in gps.items():
            r = (X[i][1] - z) / SGPS
            w = 1 / max(1., np.linalg.norm(r) / 3)           # robust against bad fixes
            D[i, 3:, 3:] += w * np.eye(3) / SGPS ** 2
            b[i, 3:] -= w * r / SGPS
        D += 1e-6 * np.eye(6)
        for i in range(1, n):                                # block Thomas algorithm: forward elimination, backward substitution
            K = np.linalg.solve(D[i - 1], U[i - 1]).T
            D[i] -= K @ U[i - 1]
            b[i] -= K @ b[i - 1]
        d = np.zeros((n, 6))
        d[-1] = np.linalg.solve(D[-1], b[-1])
        for i in range(n - 2, -1, -1):
            d[i] = np.linalg.solve(D[i], b[i] - U[i] @ d[i + 1])
        X = [(R @ exp_so3(a[:3]), p + a[3:]) for (R, p), a in zip(X, d)]
        if abs(d).max() < 1e-5:
            break
    return X


def first_guess(local, gps):
    """Rotation and translation local -> global from the GPS fixes; the worst fixes are left out in a second round."""
    i, z = np.array(list(gps)), np.array(list(gps.values()))
    P = np.array([p for _, p in local])
    for _ in range(5):
        e = np.linalg.norm(align(P[i], z) - z, axis=1)
        k = e < max(1.5 * np.median(e), 3 * SGPS)
        i, z = i[k], z[k]
    A, B = P[i] - P[i].mean(0), z - z.mean(0)
    U, _, Vt = np.linalg.svd(B.T @ A)
    R = U @ np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))]) @ Vt
    return [(R @ Q, R @ (p - P[i].mean(0)) + z.mean(0)) for Q, p in local]


def run(seed):
    s = simulate(seed, stereo=True)
    out, ref, _, _ = estimate(s, stereo=True)
    r = np.random.RandomState(seed + 1)
    gps = {i: s["p"][i] + r.normal(0, SGPS, 3) for i in range(0, len(out), 10)}   # one fix per second
    for i in list(gps)[::9]:
        gps[i] = gps[i] + r.uniform(-6, 6, 3)                                      # some fixes are wrong (multipath)
    a = r.uniform(-np.pi, np.pi)                                                   # the local layer knows neither north nor its place: hide them
    H, h = exp_so3([0, 0, a]), r.uniform(-30, 30, 3)
    local = [(H @ x[0], H @ x[1] + h) for x in out]
    X = pose_graph(first_guess(local, gps), gps)
    gt = list(s["p"])
    rms = lambda a: float(np.sqrt(np.mean(np.sum((np.array(a) - gt) ** 2, 1))))    # no alignment: the global frame is known here
    return [p for _, p in X], gt, dict(imu_only=ref, gps_fixes=len(gps), error_local_layer_aligned_m=ate([x[1] for x in out], gt), global_error_after_fusion_m=rms([p for _, p in X]), gps_only_error_m=float(np.sqrt(np.mean([np.sum((z - s["p"][i]) ** 2) for i, z in gps.items()]))))

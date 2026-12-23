"""Planar rigid transforms and the two-row Jacobi SVD."""

from math import atan2, cos, sin

import numpy as np
from numpy.linalg import norm

LENGTHS = [0.36, 0.31, 0.25, 0.18]
LIMIT = np.deg2rad(170)
DT = 1 / 120


def forward(q: np.ndarray) -> dict:
    """Multiply local SE(2) frames. J_i is the rotated lever arm."""
    H = np.eye(3)
    local = []
    frames = []
    for angle, length in zip(q, LENGTHS, strict=True):
        c, s = cos(angle), sin(angle)
        A = np.array([[c, -s, length * c], [s, c, length * s], [0, 0, 1]])
        local.append(A)
        H = H @ A
        frames.append(H)
    points = np.vstack(([0, 0], np.array(frames)[:, :2, 2]))
    tip = points[-1]
    x, y = (tip - points[:-1]).T
    return {
        "points": points,
        "tip": tip,
        "J": np.array([-y, x]),
        "local": local,
        "frames": frames,
    }


def spectral(J: np.ndarray, damping: float = 0.12, complete: bool = True) -> dict:
    """Diagonalize JJᵀ, then complete the right basis by pivoted Gram-Schmidt."""
    G = J @ J.T
    theta = 0.5 * atan2(2 * G[0, 1], G[0, 0] - G[1, 1])
    c, s = cos(theta), sin(theta)
    u = np.array([[c, s], [-s, c]])
    rows = u @ J
    sigma = norm(rows, axis=1)
    rank = int(sum(sigma > 1e-9 * sigma[0]))
    basis = list(rows[:rank] / sigma[:rank, None])
    while len(basis) < 4 and (complete or rank < 2):
        X = np.eye(4)
        for b in basis:
            X -= np.outer(X @ b, b)
        best = X[norm(X, axis=1).argmax()]
        basis.append(best / norm(best))
    v = np.array(basis)

    def inverse(lam: float) -> np.ndarray:
        d = sigma[:rank]
        return (v[:rank].T * (d / (d * d + lam * lam))) @ u[:rank]

    pinv = inverse(0)
    return {
        "G": G,
        "theta": theta,
        "u": u,
        "v": v,
        "sigma": sigma,
        "rank": rank,
        "damped": inverse(damping),
        "pinv": pinv,
        "N": np.eye(4) - pinv @ J,
        "condition": sigma[0] / sigma[1] if rank == 2 else None,
    }


def path_at(path: list, distance: float) -> np.ndarray:
    """Closed polyline sampled at constant arc speed."""
    p = np.array(path)
    edges = np.roll(p, -1, axis=0) - p
    lengths = norm(edges, axis=1)
    ends = lengths.cumsum()
    if not ends[-1]:
        return p[0]
    t = distance % ends[-1]
    i = ends.searchsorted(t, side="right")
    return p[i] + edges[i] * (1 - (ends[i] - t) / lengths[i])

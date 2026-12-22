"""Differential inverse kinematics and fixed-step trials."""

import json
from pathlib import Path

import numpy as np
from kinematics import DT, LENGTHS, LIMIT, forward, path_at, spectral
from numpy.linalg import norm

settings = json.loads(Path(__file__).with_name("settings.json").read_text())
t = np.arange(180) * np.pi / 90
figure = np.column_stack((0.54 + 0.22 * np.sin(t), 0.43 + 0.125 * np.sin(2 * t)))


def solve(q: np.ndarray, target: np.ndarray, o: dict, inspect: bool = True) -> dict:
    """Resolve tip velocity, then project secondary gradients into ker J."""
    f = forward(q)
    J = f["J"]
    S = spectral(J, o["damping"], inspect)
    e = target - f["tip"]
    b = e * o["gain"]
    M = [J.T, S["pinv"], S["damped"], S["pinv"]][o["method"]]
    primary = M @ b
    z = np.array([float(o["posture"]), 0, 0, 0])
    if o["limits"]:
        z -= np.sign(q) * 4 * np.maximum(0, (abs(q) / LIMIT - 0.72) / 0.28) ** 2
    gap_min = 1e10
    points = f["points"]
    for obs in o["obstacles"] if inspect or o["method"] == 3 else []:
        p = obs["p"]
        for i, a in enumerate(points[:-1]):
            d = points[i + 1] - a
            closest = a + d * min(1, max(0, (p - a) @ d / (d @ d)))
            delta = closest - p
            dist = norm(delta)
            gap = dist - obs["r"] - 0.035
            gap_min = min(gap, gap_min)
            if o["avoid"] and gap < 0.12:
                n = delta / dist if dist > 1e-10 else np.array([-d[1], d[0]]) / norm(d)
                z[: i + 1] += (
                    90
                    * (0.12 - gap)
                    * ((closest - points[: i + 1]) @ np.array([n[1], -n[0]]))
                )
    z *= o["weight"]
    projected = S["N"] @ z
    raw = primary + projected if o["method"] == 3 else primary
    escape = (
        S["rank"] == 1 and norm(target) < norm(f["tip"]) - 1e-5 and norm(raw) < 0.001
    )
    if escape:
        raw = 0.35 * S["v"][1]
    factor = min(1, o["speed"] / max(1e-14, max(abs(raw))))
    next_q = np.clip(q + raw * DT * factor, -LIMIT, LIMIT)
    return dict(
        **f,
        **S,
        e=e,
        b=b,
        primary=primary,
        projected=projected,
        raw=raw,
        next=next_q,
        z=z,
        clearance=gap_min,
        escape=escape,
        factor=factor,
        error=norm(e),
        active=M,
    )


def trial(q: np.ndarray, target: np.ndarray, o: dict) -> dict:
    """Six simulated seconds with fixed target."""
    trace = []
    travel = peak = clipped = worst = 0
    time = None
    for k in range(721):
        s = solve(q, target, o, inspect=False)
        if k % 4 == 0:
            trace.append(s["error"])
        if time is None and s["error"] <= 0.001:
            time = k * DT
        worst = max(worst, s["condition"] or np.inf)
        if k == 720:
            break
        travel += norm(s["next"] - q)
        peak = max(peak, max(abs(s["raw"])))
        clipped += int(s["factor"] < 1)
        q = s["next"]
    return {
        "method": settings["methods"][o["method"]],
        "trace": trace,
        "time": time,
        "travel": travel,
        "peak": peak,
        "clipped": clipped,
        "worst": worst if np.isfinite(worst) else None,
        "error": trace[-1],
    }


class Session:
    def handle(self, msg: dict) -> dict | list:
        if msg.get("init"):
            return {"figure": figure, "dt": DT, "limit": LIMIT, "lengths": LENGTHS}
        q = np.asarray(msg["q"], float)
        o = msg["o"]
        target = np.array(msg["target"])
        if msg.get("trial"):
            return [trial(q, target, dict(o, method=i)) for i in range(4)]
        if msg.get("pose"):
            target = forward(q)["tip"]
        history = []
        distance = msg["distance"]
        ticks = msg["ticks"]
        path = figure if msg["mode"] == "orbit" else msg["path"]
        for _ in range(min(24, msg["steps"])):
            if len(path):
                distance += DT * msg["rate"]
                target = path_at(path, distance)
            q = solve(q, target, o, inspect=False)["next"]
            ticks += 1
            if ticks % 4 == 0:
                r = solve(q, target, o)
                history.append({k: r[k] for k in ["tip", "sigma", "error"]})
        s = solve(q, target, o)
        J = s["J"]
        P = J @ s["pinv"]
        pb = P @ s["b"]
        s.update(
            P=P,
            pb=pb,
            residual=s["b"] - pb,
            velocity=J @ s["raw"],
            nullVelocity=J @ s["projected"],
            degrees=np.rad2deg(s["next"] - q),
            eigen=s["sigma"] ** 2,
        )
        if msg["ghost"] and (s["condition"] or np.inf) < 100:
            shadow = q.copy()
            for _ in range(14):
                d = spectral(forward(shadow)["J"], complete=False)
                if (d["condition"] or np.inf) > 100:
                    break
                shadow += 0.04 * d["N"] @ s["v"][s["rank"]]
                shadow += d["pinv"] @ (s["tip"] - forward(shadow)["tip"])
            s["shadow"] = forward(shadow)["points"]
        return {
            "q": q,
            "target": target,
            "ticks": ticks,
            "distance": distance,
            "history": history,
            "s": s,
        }

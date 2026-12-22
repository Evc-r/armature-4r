"""Analytical checks and comparison with the pre-migration reference."""

import json
from pathlib import Path

import numpy as np
import pytest
from engine import settings, solve, trial
from kinematics import DT, LIMIT, forward, path_at, spectral
from numpy.testing import assert_allclose as close

o = settings["o"]
home = np.array(settings["q"])
ref = json.loads(Path("reference.json").read_text())


@pytest.mark.parametrize("i", range(4))
def test_controller(i):
    opts = dict(o, method=i)
    actual = trial(home, np.array([0.67, 0.46]), opts)
    for k in ("time", "travel", "error", "peak", "clipped", "worst"):
        close(actual[k], ref[i][k], atol=1e-10)
    q = np.full(4, LIMIT - 0.001)
    for _ in range(50):
        r = solve(q, np.array([8, -8]), opts)
        assert max(abs(r["next"] - q)) <= DT * o["speed"] + 1e-12
        q = r["next"]
        assert max(abs(q)) <= LIMIT


@pytest.mark.parametrize(
    "q", [home, np.zeros(4), np.array([0.7, 0, 0, 0]), np.array([0, 0.00001, 0, 0])]
)
def test_spectral(q):
    f = forward(q)
    J = f["J"]
    s = spectral(J)
    A = s["pinv"]
    close(f["frames"][-1], np.linalg.multi_dot(f["local"]), atol=1e-12)
    for col, h in zip(J.T, np.eye(4) * 1e-6):
        close(col, (forward(q + h)["tip"] - forward(q - h)["tip"]) / 2e-6, atol=1e-8)
    close(J @ A @ J, J, atol=1e-8)
    close(A @ J @ A, A, atol=1e-6)
    close(J @ s["N"], 0, atol=1e-8)
    close(s["v"] @ s["v"].T, np.eye(4), atol=1e-8)
    close((J.T @ J + 0.12**2 * np.eye(4)) @ s["damped"], J.T, atol=1e-9)


def test_escape():
    result = solve(np.zeros(4), np.array([0.7, 0]), dict(o, method=1))
    assert result["escape"]
    assert spectral(forward(result["next"])["J"])["rank"] == 2


def test_soft_limits():
    q = np.array([np.deg2rad(165), -1, 1, 0.2])
    assert solve(q, forward(q)["tip"], dict(o, avoid=False))["next"][0] < q[0]


def test_clearance():
    q = home
    goal = forward(q)["tip"]
    opts = dict(o, obstacles=[{"p": [-0.18, 0.22], "r": 0.07}])
    for _ in range(120):
        q = solve(q, goal, opts)["next"]
    r = solve(q, goal, opts)
    assert r["clearance"] > 0.07 and r["error"] < 1e-5


def test_path():
    path = [[0, 0], [1, 0], [1, 0], [1, 1]]
    close(path_at(path, 1.5), [1, 0.5])
    close(path_at(path, 2 + np.sqrt(2) + 0.4), [0.4, 0])
    close(path_at([[1, 1]], 0), [1, 1])


def exercise(ws):
    ws.send_json({"init": True})
    assert len(ws.receive_json()["figure"]) == 180
    ws.send_json(
        {
            "o": o,
            "q": home.tolist(),
            "target": [0.67, 0.46],
            "steps": 4,
            "ticks": 0,
            "mode": "orbit",
            "ghost": True,
            "distance": 0,
            "rate": 0.21,
        }
    )
    data = ws.receive_json()
    assert data["ticks"] == 4 and len(data["s"]["shadow"]) == 5


def test_channel():
    from fastapi.testclient import TestClient
    from server import app

    with TestClient(app) as client:
        assert client.get("/").status_code == 200
        assert "const config=" in client.get("/client.js").text
        assert client.get("/server.py").status_code == 404
        with client.websocket_connect("/ws") as ws:
            exercise(ws)

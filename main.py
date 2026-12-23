"""Interactive planar arm."""

import copy

import numpy as np
from desktop import (
    Lab,
    blue,
    cfg,
    circle,
    colors,
    fmt,
    gray,
    green,
    ink,
    launch,
    orange,
)
from engine import Session, figure


class Arm(Lab):
    interval = 33

    def __init__(self):
        super().__init__(
            "Armature 4R",
            "Drag the orange target or obstacles · Middle drag to pan · Scroll to zoom",
            1.2,
        )
        self.o.update(rate=0.18, mode="Target", ghost=True, ellipse=True)
        self.field("method", "Solver", choices=cfg["methods"])
        self.field(
            "mode",
            "Path",
            choices=["Target", "Figure eight", "Draw"],
            change=self.newpath,
        )
        self.field("rate", "Path m/s", 0.01, 2, 0.01)
        self.button("Clear path", self.newpath)
        self.section("Joint angles · degrees")
        for i in range(4):
            self.o[str(i)] = 0.0
            self.field(str(i), f"Joint {i + 1}", -170, 170, 0.5, change=self.pose)
        self.button("Straight pose", self.straight)
        self.section("Controller")
        for k, a, b in [
            ("gain", 0.1, 40),
            ("damping", 0.001, 2),
            ("speed", 0.01, 10),
            ("posture", -5, 5),
            ("weight", 0, 5),
        ]:
            self.field(k, k.title(), a, b, 0.01)
        for k, l in [
            ("avoid", "Avoid obstacles"),
            ("limits", "Soft limits"),
            ("ghost", "Null posture"),
            ("ellipse", "Velocity ellipse"),
        ]:
            self.field(k, l)
        self.button("Add obstacle", self.add)
        self.button("Remove last obstacle", self.remove)
        self.reset()

    def add(self):
        self.o["obstacles"].append(dict(p=[-0.5, 0], r=0.09))
        self.refresh()

    def remove(self):
        if self.o["obstacles"]:
            self.o["obstacles"].pop()
            self.refresh()

    def reset(self):
        self.stop()
        self.q = np.array(cfg["q"])
        self.target = np.array([0.67, 0.46])
        self.history = []
        self.ticks = 0
        self.o["obstacles"] = copy.deepcopy(cfg["o"]["obstacles"])
        self.newpath()

    def newpath(self):
        self.path = []
        self.distance = 0
        self.refresh()

    def straight(self):
        for i in range(4):
            self.setval(str(i), 0)
        self.pose()

    def pose(self):
        self.stop()
        self.q = np.deg2rad([self.o[str(i)] for i in range(4)])
        self.setval("mode", "Target")
        self.path = []
        self.refresh(pose=True)

    def pointer(self, p, start):
        if start:
            self.drag = next(
                (a for a in self.o["obstacles"] if np.linalg.norm(a["p"] - p) < a["r"]),
                None,
            )
            if self.drag is None and self.o["mode"] == "Draw":
                self.newpath()
        if self.drag:
            self.drag["p"] = p.tolist()
        elif self.o["mode"] == "Draw":
            self.path.append(p)
            self.target = self.path[0]
        else:
            self.setval("mode", "Target")
            self.path = []
            self.target = p
        self.refresh()

    def tick(self):
        self.refresh(4 if self.timer.isActive() else 1)

    def refresh(self, steps=0, pose=False):
        r = self.session.handle(
            dict(
                o=self.o,
                q=self.q,
                target=self.target,
                path=self.path,
                distance=self.distance,
                ticks=self.ticks,
                mode="orbit" if self.o["mode"] == "Figure eight" else "",
                steps=steps,
                pose=pose,
                rate=self.o["rate"],
                ghost=self.o["ghost"],
            )
        )
        self.q, self.target, self.distance, self.ticks, self.r = [
            r[k] for k in ("q", "target", "distance", "ticks", "s")
        ]
        for i, v in enumerate(np.rad2deg(self.q)):
            self.setval(str(i), v)
        if steps:
            self.history = (
                self.history + [{k: self.r[k] for k in ("tip", "sigma", "error")}]
            )[-600:]
        self.render()

    def render(self):
        self.begin()
        s = self.r
        for i, a in enumerate(self.o["obstacles"]):
            self.draw(i, circle * a["r"] + a["p"], orange, 2)
        self.draw(
            "route", figure if self.o["mode"] == "Figure eight" else self.path, gray
        )
        self.draw("trace", [x["tip"] for x in self.history], green)
        self.draw("shadow", s.get("shadow", []), gray, 3)
        if self.o["ellipse"]:
            self.draw(
                "ellipse", (circle * s["sigma"]) @ s["u"] * 0.16 + s["tip"], green
            )
        self.draw("links", s["points"], ink, 7, 15)
        self.draw("joints", s["points"], "white", 0, 7)
        self.draw("goal", [self.target], orange, 0, 16, "+")
        self.draw("tip", [s["tip"]], blue, 0, 9)
        self.status.setText(
            f"Error {s['error'] * 1000:.2f} mm    •    Rank {s['rank']}    •    κ {fmt(s['condition']) if s['rank'] == 2 else '∞  singular'}    •    t {self.ticks / 120:.2f} s"
        )
        self.inspect(
            {
                "Solver": cfg["methods"][self.o["method"]],
                "Law": [
                    "Jᵀb follows the gradient of squared distance.",
                    "J⁺b selects the minimum norm least-squares velocity.",
                    "σ/(σ² + λ²) softens weak directions.",
                    "J⁺b + Nz preserves the linearized task while moving joints.",
                ][self.o["method"]],
                "Jacobian": s["J"],
                "Singular values": s["sigma"],
                "Δx ≈ J Δq": "Columns give joint velocities at the tip. N = I − J⁺J removes all tip motion from z. Damping limits amplification of small σ.",
                "q": self.q,
                **s,
            }
        )
        self.chart(
            "Error (m) × 100 in orange   /   σ₁ blue   /   σ₂ teal",
            [([100 * x["error"] for x in self.history], orange)]
            + [
                ([x["sigma"][i] for x in self.history], c)
                for i, c in enumerate([blue, green])
            ],
        )

    def experiment(self):
        args = copy.deepcopy(dict(o=self.o, q=self.q, target=self.target, trial=True))

        def run():
            rows = Session().handle(args)
            keys = "method error time travel peak clipped worst".split()
            return (
                keys,
                [[r[k] for k in keys] for r in rows],
                [(r["trace"], c) for r, c in zip(rows, colors)],
            )

        return run


if __name__ == "__main__":
    launch(Arm)

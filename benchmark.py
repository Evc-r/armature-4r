"""Run the deterministic reference suite without rendering or network I/O."""

import json
from pathlib import Path
from time import perf_counter

from engine import Session

config = json.loads(Path(__file__).with_name("settings.json").read_text())
o = config["o"]
session = Session()
start = perf_counter()
for q, target in [(config["q"], [0.67, 0.46]), ([0, 0.00001, 0, 0], [0.8, 0.1])]:
    for r in session.handle({"o": o, "q": q, "target": target, "trial": True}):
        print(r["method"], r["time"], r["error"], r["peak"])
print("Elapsed ms", round(1000 * (perf_counter() - start), 2))

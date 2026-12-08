"""Verify the packaged demonstration bank and layout replay inputs."""
from collections import Counter
import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent
bank = ROOT / "skills"
rows = json.loads((bank / "index.json").read_text())
counts = Counter((row["side"], row["target"].split("_")[0]) for row in rows)
assert counts == {(side, kind): 100 for side in ("left", "right") for kind in ("cola", "gopizza")}
assert len({row["file"] for row in rows}) == len(rows)
for row in rows:
    with np.load(bank / row["file"]) as data:
        actions = data["action"]
        assert actions.shape[1] == len(row["joint_names"]) and len(actions)
        assert data["joint_q"].shape == (1, actions.shape[1])
        assert np.isfinite(actions).all() and np.isfinite(data["joint_q"]).all()

layouts = sorted((ROOT / "layouts").glob("*/*/meta.json"))
assert len(layouts) == 24
for meta in layouts:
    with np.load(meta.with_name("steps.npz")) as steps, np.load(meta.with_name("replay.npz")) as replay:
        assert steps["action"].shape[1] == len(json.loads(meta.read_text())["joint_names"])
        assert len(replay["qpos"]) == len(replay["qvel"]) == 1
print(f"{len(rows)} pick demonstrations and {len(layouts)} layout replays verified")

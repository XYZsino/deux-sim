"""Compare fresh scene imports because the simulator registers grippers globally."""
import json
import os
from pathlib import Path
import subprocess
import sys

from cafe_order import sample_order

root = Path(__file__).resolve().parents[1]
template = json.loads((root / "order.json").read_text())


def load(**settings):
    env = os.environ.copy()
    for key in ("DEUX_ORDER_FILE", "DEUX_ORDER_SEED", "DEUX_DISPLAY_COUNTS"):
        env.pop(key, None)
    code = "import json, scene; print(json.dumps([scene.order, scene.shelf_center_y]))"
    output = subprocess.check_output([sys.executable, "-c", code], cwd=root, env=env | settings, text=True)
    return json.loads(output.splitlines()[-1])


initial, center = load()
assert [initial, center] == load(DEUX_DISPLAY_COUNTS=json.dumps({**template["counts"], "breadbag": 1}))
assert [item["id"] for item in initial["items"]] == [item["id"] for item in template["items"]] + ["breadbag"]
assert initial["counts"] == template["counts"]
bags, _ = load(DEUX_DISPLAY_COUNTS='{"gopizza":0,"cola":0,"breadbag":3}')
assert [i["id"] for i in bags["items"]] == ["breadbag", "breadbag_2", "breadbag_3"]
assert all(i["kind"] == "breadbag" for i in bags["items"])
assert bags["counts"] == {"gopizza": 0, "cola": 0}
assert all(b["pose"][0] - a["pose"][0] > .101 for a, b in zip(bags["items"], bags["items"][1:]))
flavors = ["mochi_blueberry", "mochi_tangerine", "mochi_caramel", "mochi_choco_banana"]
mixed, _ = load(DEUX_DISPLAY_COUNTS=json.dumps({**template["counts"], "breadbag": 1, **dict.fromkeys(flavors, 1)}))
assert mixed["counts"] == initial["counts"]
assert mixed["items"][:-4] == initial["items"]
mochi = mixed["items"][-4:]
assert [item["id"] for item in mochi] == flavors
assert all(b["pose"][0] - a["pose"][0] > .099 for a, b in zip(mochi, mochi[1:]))
assert initial.get("start_base_x", -.12) == template.get("start_base_x", -.12)
assert initial["tray"] == template["tray"]
changed, _ = load(DEUX_DISPLAY_COUNTS='{"gopizza":1,"cola":3}')
assert [item["id"] for item in changed["items"]] == ["gopizza", "cola", "cola_2", "cola_3"]
assert all(.44 < item["pose"][0] - 5.06 < .81 and abs(item["pose"][1] - center) < 1
           for item in initial["items"])
assert load(DEUX_ORDER_FILE="order.json")[0] == template
assert load(DEUX_ORDER_SEED="42")[0] == sample_order(template, 42)
print("Initial stock matches GUI restock. Explicit orders and random seeds preserved.")

pair, _ = load(DEUX_DISPLAY_COUNTS='{"mochi_caramel":1,"mochi_choco_banana":1}')
assert [i["id"] for i in pair["items"]] == flavors[2:]
assert [i["pose"][:2] for i in pair["items"]] == [i["pose"][:2] for i in mochi[:2]]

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
assert [initial, center] == load(DEUX_DISPLAY_COUNTS=json.dumps(template["counts"]))
assert [item["id"] for item in initial["items"]] == [item["id"] for item in template["items"]]
assert initial.get("start_base_x", -.12) == template.get("start_base_x", -.12)
assert initial["tray"] == template["tray"]
changed, _ = load(DEUX_DISPLAY_COUNTS='{"gopizza":1,"cola":3}')
assert [item["id"] for item in changed["items"]] == ["gopizza", "cola", "cola_2", "cola_3"]
assert all(.44 < item["pose"][0] - 5.06 < .81 and abs(item["pose"][1] - center) < 1
           for item in initial["items"])
assert load(DEUX_ORDER_FILE="order.json")[0] == template
assert load(DEUX_ORDER_SEED="42")[0] == sample_order(template, 42)
print("Initial stock matches GUI restock. Explicit orders and random seeds preserved.")

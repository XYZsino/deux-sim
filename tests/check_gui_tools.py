"""Exercise the Live panel without starting physics or a ROS bridge."""
from contextlib import nullcontext
from queue import SimpleQueue
from types import SimpleNamespace

from robosimstudio_real2sim_agent.page import LiveSession
from ros2.tool_catalog import TOOLS


class Panel:
    def __init__(self):
        self.groups = {}
        self.controls = {}

    def add_folder(self, label, **kwargs):
        self.controls = self.groups[label] = {}
        return nullcontext()

    def add_dropdown(self, label, options):
        control = SimpleNamespace(options=options, value=options[0])
        self.controls[label] = control
        return control

    def add_button(self, label):
        return SimpleNamespace(on_click=lambda fn: self.controls.update({label: fn}))


gui = Panel()
objects = {"cola": "콜라", "mochi_blueberry": "블루베리 크림치즈 찹쌀떡", "mochi_caramel": "카라멜"}
host = SimpleNamespace(ns=dict(routine_tools=TOOLS, routine_objects=objects),
                       routine_names=lambda: list(TOOLS), clicks=SimpleQueue())
page = SimpleNamespace(server=SimpleNamespace(gui=gui), host=host, buttons={})
LiveSession._build_buttons(page)
assert list(gui.groups) == ["Run Pick", "Run Place", "Run Grasp"]
for group in gui.groups.values():
    assert group["Object"].options == ("콜라", "블루베리 크림치즈 찹쌀떡")
    assert group["Hand"].options == ("left", "right")

for tool in TOOLS.values():
    if tool.kind not in objects:
        continue
    group = gui.groups["Run " + tool.group]
    group["Object"].value = objects[tool.kind]
    group["Hand"].value = tool.side
    assert host.clicks.empty()
    group[tool.action.replace("_", " ").title()](None)
    assert host.clicks.get_nowait() == ("play", tool.path)
    assert host.clicks.empty()
print("Grouped controls dispatch the selected object, hand and action.")

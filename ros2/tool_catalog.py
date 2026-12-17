"""DEUX tool identifiers shared by the scene, GUI and ROS bridge."""
from dataclasses import dataclass
from functools import partial


@dataclass(frozen=True)
class Tool:
    action: str
    side: str
    kind: str
    label: str
    group: str

    @property
    def path(self):
        return f"{self.action}/{self.side}/{self.kind}"


def _definitions():
    for side in ("left", "right"):
        for kind, word in (("cola", "coke"), ("gopizza", "pizza"), ("breadbag", "bread bag"),
                           ("mochi_blueberry", "blueberry cream cheese mochi")):
            pick = f"Pick up the {word} with your {side} hand."
            place = f"Place the {word} on the tray with your {side} hand."
            yield Tool("pick", side, kind, pick, "Pick")
            yield Tool("align_pick", side, kind, "Align: " + pick, "Pick")
            yield Tool("place", side, kind, place, "Place")
            yield Tool("align_place", side, kind, "Align: " + place, "Place")
            yield Tool("grasp", side, kind, f"Grasp the {word} with your {side} hand.", "Grasp")


TOOLS = {tool.path: tool for tool in _definitions()}


def bind_tools(pick, place, package):
    def grasp(side, kind, sim, session, stopping=None):
        yield from routines[f"align_pick/{side}/{kind}"](sim, session, stopping)
        yield from routines[f"pick/{side}/{kind}"](sim, session, stopping)

    routines = {}
    for path, tool in TOOLS.items():
        if tool.action == "grasp":
            routines[path] = partial(grasp, tool.side, tool.kind)
        elif tool.kind in ("breadbag", "mochi_blueberry"):
            routines[path] = partial(package, tool.side, tool.kind, tool.action)
        else:
            execute = pick if tool.action in ("align_pick", "pick") else place
            routines[path] = partial(execute, tool.side, tool.kind, tool.action.startswith("align_"))
    return routines

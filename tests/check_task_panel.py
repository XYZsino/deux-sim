"""PYTHONPATH=.:ros2 .venv/bin/python tests/check_task_panel.py"""
from time import monotonic
from unittest.mock import MagicMock

from task_panel import TaskPanel

gui = MagicMock()
gui.add_button.side_effect = lambda *args, **kw: MagicMock()
gui.add_text.side_effect = lambda label, value, **kw: MagicMock(value=value)
panel = TaskPanel(gui, ["align_pick/right/cola"])
session = [42, 1, 0]
manager = dict(episode="one", revision=-1, state="idle", session=session, received=monotonic(), step="")
panel.refresh(manager)
panel.queue("execute_list")
assert panel.take(manager, session) is None
panel.steps.value = " align_pick/right/cola \n\npick/right/cola "
panel.queue("execute_list")
panel.queue("execute_list")
request = panel.take(manager, session)
assert request["list_revision"] == 0 and request["steps"] == ["align_pick/right/cola", "pick/right/cola"]
assert panel.take(manager, session) is None
manager.update(revision=0, state="running", step=request["steps"][0])
panel.refresh(dict(manager, reply=dict(plan_id="old", message="stale")))
assert panel.waiting and panel.submit.disabled
manager.update(reply=dict(plan_id=request["plan_id"], message="accepted"))
panel.refresh(manager)
assert not panel.waiting and not panel.submit.disabled and panel.current.value == manager["step"]
panel.queue("execute_list")
assert panel.take(dict(manager, revision=1), session) is None
panel.queue("execute_list")
assert panel.take(manager, [42, 1, 1]) is None
panel.queue("clear_and_stop")
stop = panel.take(manager, session)
assert stop["steps"] == [] and stop["list_revision"] == 1 and stop["mode"] == "clear_and_stop"
panel.refresh(dict(manager, episode="two"))
assert not panel.waiting and not panel.result.value
panel.refresh(dict(manager, received=monotonic()-2))
assert panel.submit.disabled and panel.stop.disabled
print("GUI revision, duplicate, stale session, reply and stop checks passed.")

for first, second in (("execute_list", "clear_and_stop"), ("clear_and_stop", "execute_list")):
    panel = TaskPanel(gui, ["align_pick/right/cola"])
    panel.steps.value = "align_pick/right/cola"
    panel.refresh(manager)
    panel.queue(first)
    panel.queue(second)
    assert panel.take(manager, session)["mode"] == "clear_and_stop"
    assert panel.take(manager, session) is None

panel = TaskPanel(gui, ["align_pick/right/cola"])
panel.steps.value = "align_pick/right/cola"
panel.refresh(manager)
panel.queue("execute_list")
sent = panel.take(manager, session)
panel.refresh(manager)
assert panel.submit.disabled and not panel.stop.disabled
panel.queue("clear_and_stop")
assert panel.take(manager, session) is None
reply = dict(plan_id=sent["plan_id"], message="accepted", accepted=True)
panel.refresh(dict(manager, reply=reply))
assert panel.take(manager, session) is None
updated = dict(manager, reply=reply, revision=1)
panel.refresh(updated)
stop = panel.take(updated, session)
assert stop["mode"] == "clear_and_stop" and stop["list_revision"] == 2
panel.queue("clear_and_stop")
panel.refresh(dict(manager, episode="new"))
assert panel.take(dict(manager, episode="new"), session) is None
print("Stop priority, in-flight submission and episode isolation passed.")

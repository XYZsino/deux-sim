"""Check the DEUX wire format and wrist orientation against a known pose."""
import msgpack
import numpy as np

from run_gr00t import decode_array, encode_array, rotation_matrix

# +90 degrees about z. Column packing would reverse this command.
matrix = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])
np.testing.assert_allclose(rotation_matrix(np.array([0., -1., 0., 1., 0., 0.])), matrix)
try:
    rotation_matrix(np.ones(6))
except ValueError:
    pass
else:
    raise AssertionError("Degenerate rotations must be rejected")

action = np.arange(270, dtype="<f4").reshape(1, 30, 9)
wire = msgpack.packb(action, default=encode_array)
np.testing.assert_array_equal(msgpack.unpackb(wire, object_hook=decode_array), action)
print("DEUX rotation and GR00T action serialization passed.")

from run_gr00t import play_chunks


def check_handoffs(lead, ready, lengths=(30, 30, 30)):
    sent = []
    observations = []

    def submit():
        observed = len(sent)
        number = len(observations)
        observations.append(observed)
        size = lengths[number]
        goals = 100 * number + np.arange(size)[:, None]

        class Prediction:
            def done(self):
                return ready

            def result(self):
                return goals, goals

        return Prediction()

    queries, events = play_chunks(42, 20, lead, submit, lambda: np.array([len(sent)]),
                                  lambda goal, fingers: sent.append(int(goal[0])))
    assert queries == len(observations)
    return sent, events


sent, events = check_handoffs(0, False)
assert [e["skipped_steps"] for e in events] == [0, 0, 0]
assert sent[19:21] == [19, 100]
sent, events = check_handoffs(5, True)
assert sent[19:21] == [19, 105]
assert events[1]["old_next"] == [20] and events[1]["measured"] == [20]
sent, events = check_handoffs(5, False)
assert sent[29:31] == [29, 115]
sent, events = check_handoffs(5, False, (30, 15, 30))
assert events[1]["expired"] and events[1]["skipped_steps"] == 15
assert sent[29:31] == [29, 200]
print("Synchronous, prefetched, delayed and expired chunk checks passed.")

from run_gr00t import action_chunk, chunk_settings

for length in (1, 16, 30, 48):
    poses, _ = action_chunk(({"right_eef": np.zeros((1, length, 9)),
                              "right_hand": np.zeros((1, length, 7))}, None))
    horizon, refill = chunk_settings(len(poses), None, None)
    assert horizon == length and 0 <= refill < horizon
assert chunk_settings(30, 10, None) == (10, 4)

from run_gr00t import model_sides

both = {f"{s}_{k}": np.full((1, 30, w), i, "f4") for i, s in enumerate(("left", "right")) for k, w in (("eef", 9), ("hand", 7))}
poses, fingers = action_chunk((both, None), ("left", "right"))
assert poses.shape == (30, 18) and fingers.shape == (30, 14)
assert (poses[:, :9] == 0).all() and (poses[:, 9:] == 1).all() and (fingers[:, 7:] == 1).all()
config = lambda keys: {"state": {"as_json": {"modality_keys": keys}}}
assert model_sides(config(["right_arm", "right_hand", "right_eef"])) == ("right",)
assert model_sides(config(["left_arm", "left_hand", "left_eef", "right_arm", "right_hand", "right_eef"])) == ("left", "right")
print("Two-arm action chunk and checkpoint side checks passed.")

from types import SimpleNamespace

from run_gr00t import selected_target
from skill_runtime import bind

image = np.zeros((2, 2, 3), "u1")
session = SimpleNamespace(selected_object=dict(object="cola", world=[0, 0, 0], body="cola_1_2", prompt=image))
body, prompt = selected_target(session)
assert body == "cola_1_2" and prompt is image
# Used image, nothing selected, selected without an image, and an item the checkpoint cannot pick.
for selected in (session.selected_object, None, dict(object="cola", world=[0, 0, 0]),
                 dict(object="gopizza", body="gopizza", prompt=image)):
    try:
        selected_target(SimpleNamespace(selected_object=selected))
    except ValueError:
        continue
    raise AssertionError(f"accepted {selected}")
assert bind('{"skill": "pick_vla", "side": "left"}', {}).args["target"] is None
assert bind('{"skill": "pick_vla", "target": "cola"}', {}).args["side"] is None
for step in ('{"skill": "pick_vla", "target": "gopizza"}', '{"skill": "pick_vla", "target": 1}'):
    try:
        bind(step, {})
    except ValueError:
        continue
    raise AssertionError(f"accepted {step}")
print("Selected target image and optional pick_vla target checks passed.")

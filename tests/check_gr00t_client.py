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

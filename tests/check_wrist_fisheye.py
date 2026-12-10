"""Check wrist output ray directions against the specified fisheye projection."""
import numpy as np

import robosimstudio as rss
from camera_models import (
    _wrist_map, left_grasp_rectified_spec, right_grasp_rectified_spec,
    rgb_render_spec, sensor_rgb, wrist_lens,
)

f, k1, k2 = wrist_lens()
theta = np.deg2rad(80)
assert np.isclose(f * theta * (1 + k1 * theta**2 + k2 * theta**4), 400)
source_f = 400 / np.tan(theta)
y, x = _wrist_map(640, 480, source_f, source_f, 320, 240)
angles = np.arctan(np.hypot(x - 319.5, y - 239.5) / source_f)
r = f * angles * (1 + k1 * angles**2 + k2 * angles**4)
v, u = np.indices(r.shape)
np.testing.assert_allclose(r, np.hypot(u - 319.5, v - 239.5), atol=.001)
assert x.min() >= 0 and x.max() <= 639 and y.min() >= 0 and y.max() <= 479

images = []
for side, spec in (("left", left_grasp_rectified_spec), ("right", right_grasp_rectified_spec)):
    cam = spec(rss.CameraSpec(name=f"{side}_wrist_rgb"))
    source = rgb_render_spec(cam)
    pixels = np.random.default_rng(0).integers(256, size=(source.height, source.width, 3), dtype=np.uint8)
    images.append(sensor_rgb(cam, pixels))
assert images[0].shape == (480, 640, 3)
np.testing.assert_array_equal(*images)

"""Render current observations alongside the episode's fixed first-frame prompt."""
from contextlib import ExitStack, contextmanager

from camera_models import sensor_rgb
from collect_episode import bbox_image, policy_cameras

PROMPT = "zed2i_left_bbox_prompt"


@contextmanager
def collection_views(sim, target):
    with ExitStack() as stack:
        cameras, rigs, ids = policy_cameras(sim, target, stack)
        prompt = box = None

        def observe(state):
            nonlocal prompt, box
            views = {}
            for camera, rig in zip(cameras, rigs):
                frame = rig.render(state)[camera.name]
                rgb = sensor_rgb(camera, frame["rgb"][..., :3])
                views[camera.name] = rgb
                if prompt is None and camera is cameras[0]:
                    prompt, box = bbox_image(rgb, frame["seg"].squeeze(), ids, outline="lime")
                    if box is None:
                        raise ValueError(f"Target {target} invisible at episode start")
            views[PROMPT] = prompt
            return views, box

        yield observe

"""Restore verified original CAD surfaces for rendering; do not alter colliders."""
import hashlib
import json
from pathlib import Path

import newton
import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parent
ORIGINALS = ROOT / 'assets/deux_visuals/hand'


def original_robot_visuals(builder, shape_range):
    manifest = json.loads((ROOT/'assets/deux_visuals/hand-update-manifest.json').read_text())
    meshes = {}
    for row in manifest['meshes']:
        name = Path(row['destination']).name
        file = ORIGINALS/name
        assert hashlib.sha256(file.read_bytes()).hexdigest() == row['source_sha256'], file
        meshes[name] = file
    body_meshes = {}
    for row in json.loads((ROOT/'assets/deux_visuals/body_visual_manifest.json').read_text()):
        assert row['reproduces_source_decimation'], row['source']
        file = ROOT / row['portable_source']
        assert hashlib.sha256(file.read_bytes()).hexdigest() == row['source_sha256'], file
        body_meshes[file.stem] = file
    changed = []; body_changed = []
    for index in range(*shape_range):
        flags = int(builder.shape_flags[index])
        if not flags & int(newton.ShapeFlags.VISIBLE) or flags & int(newton.ShapeFlags.COLLIDE_SHAPES):
            continue
        body = builder.shape_body[index]
        label = builder.body_label[body].split('/')[-1] if body >= 0 else ''
        is_hand = label.startswith(('left_hand_', 'right_hand_'))
        if is_hand:
            side, part = label.split('_hand_', 1)
            basename = 'base_link' if part == 'base_link' else f'{side}_{part}'
            file = meshes.get(f'{side}_hand__{basename}.stl')
        else:
            file = body_meshes.get(label)
        if file is None:
            continue
        mesh = trimesh.load(file, force='mesh')
        builder.shape_source[index] = newton.Mesh(
            vertices=np.asarray(mesh.vertices, dtype=np.float32)*.001,
            indices=np.asarray(mesh.faces, dtype=np.int32).ravel(),
            compute_inertia=False,
        )
        (changed if is_hand else body_changed).append(label)
    assert len(changed) == 16, changed
    assert len(body_changed) == len(body_meshes), body_changed
    print(f'[DEUX] original CAD visual surfaces restored on {len(changed)} hand and {len(body_changed)} body links; collision sources unchanged')
    return len(changed)+len(body_changed)

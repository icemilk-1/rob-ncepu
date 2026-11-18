"""Import static physics geometry from the distributed competition MJB."""

from pathlib import Path
import hashlib

import mujoco
import numpy as np


def load_official_geometry(config):
    source = Path(__file__).resolve().parents[2] / config['official_scene_mjb']
    model = mujoco.MjModel.from_binary_path(str(source))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    dynamic_roots = {int(model.body_rootid[i]) for i in range(model.nbody)
                     if model.body_dofnum[i] > 0}
    types = {2: 'sphere', 3: 'capsule', 4: 'ellipsoid', 5: 'cylinder', 6: 'box', 7: 'mesh'}
    geometry = []
    for i in range(model.ngeom):
        if int(model.body_rootid[model.geom_bodyid[i]]) in dynamic_roots:
            continue
        kind = types[int(model.geom_type[i])]
        rotation = np.zeros(3)
        quat = np.zeros(4)
        mujoco.mju_mat2Quat(quat, data.geom_xmat[i])
        mujoco.mju_quat2Vel(rotation, quat, 1.0)
        angle = float(np.linalg.norm(rotation))
        shape = dict(name='official_' + str(i), type=kind,
                     position_m=data.geom_xpos[i].tolist(),
                     rotation=[*(rotation / angle).tolist(), angle] if angle > 1e-12 else None,
                     color=model.geom_rgba[i, :3].tolist(), alpha=float(model.geom_rgba[i, 3]),
                     collision=bool(model.geom_contype[i] or model.geom_conaffinity[i]),
                     mujoco_size=model.geom_size[i].tolist(),
                     friction=model.geom_friction[i].tolist(),
                     contype=int(model.geom_contype[i]), conaffinity=int(model.geom_conaffinity[i]))
        if kind == 'mesh':
            mesh = model.geom_dataid[i]
            a, n = model.mesh_vertadr[mesh], model.mesh_vertnum[mesh]
            b, count = model.mesh_faceadr[mesh], model.mesh_facenum[mesh]
            shape.update(vertices_m=model.mesh_vert[a:a+n].tolist(), faces=model.mesh_face[b:b+count].tolist())
        geometry.append(shape)
    config['official_scene_sha256'] = hashlib.sha256(source.read_bytes()).hexdigest()
    return geometry

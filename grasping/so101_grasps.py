"""Object cloud -> ranked SO101 grasps in the camera frame, with the checks GraspGen-X does not do."""
import json
from pathlib import Path

import numpy as np
import trimesh
from scipy.spatial import cKDTree

ASSETS = Path("/workspace/grasping/so101_gripper/assets")
FIXED_FACE_X = -0.0315   # fixed jaw's inner face in grasp_frame, metres (measured from the mesh)
Z_GRIP = (0.105, 0.151)  # gripping part of the fingers along the approach axis, metres
HALF_FINGER = 0.0075     # half the finger width, metres
MAX_WIDTH = 0.055        # widest object we accept, metres
MIN_WIDTH = 0.008        # narrower than this is only an edge or a corner
CLEARANCE = 0.005        # gap left between the fixed jaw and the object, metres
MAX_VIEW_ALIGN = 0.5     # reject if closing is within 60 deg of the viewing direction: the far side is unseen,
                         # so the width would be underestimated
OK = "ok"


def generate(points, num=400, seed=0):
    import torch
    from graspgenx import get_checkpoints_version_dir
    from graspgenx.grasp_server import GraspGenXSampler
    from graspgenx.samplers import run_planner_on_object
    from graspgenx.utils.checkpoint_io import load_model_cfg
    torch.manual_seed(seed); np.random.seed(seed)
    ck = str(get_checkpoints_version_dir())
    sampler = GraspGenXSampler(load_model_cfg(ck + "/gen", ck + "/dis", None, None), "so101", assets_dir=str(ASSETS),
                               use_fast_inference=False)
    centre = points.mean(0)
    g, score, source, _ = run_planner_on_object((points - centre).astype(np.float32), sampler, planner="graspmoe",
                                                grasp_threshold=-1.0, num_grasps=num, topk_num_grasps=-1)
    g = np.asarray(g, float).reshape(-1, 4, 4).copy()
    g[:, :3, 3] += centre
    return g, np.asarray(score, float).ravel(), list(source)


def check(grasps, obj, scene, table, scene_gap=0.008, table_gap=0.004, n_surface=4000):
    """Shift each grasp so the fixed jaw starts beside the object, then test it. Returns poses, status, details."""
    d = ASSETS / "x_grippers/so101"
    mesh = trimesh.load(d / "coll_mesh.obj", force="mesh")
    surf = trimesh.sample.sample_surface(mesh, n_surface, seed=0)[0]
    near_scene, near_obj = cKDTree(scene), cKDTree(obj)
    parts = mesh.split(only_watertight=True)

    def solid(p, T):
        q = (p - T[:3, 3]) @ T[:3, :3]
        return sum(int(m.contains(q).sum()) for m in parts) if len(q) else 0

    out, status, width, shift = grasps.copy(), [], [], []
    for T in out:
        q = (obj - T[:3, 3]) @ T[:3, :3]                         # object in the gripper's frame
        k = (abs(q[:, 1]) < HALF_FINGER) & (q[:, 2] > Z_GRIP[0]) & (q[:, 2] < Z_GRIP[1]) & (abs(q[:, 0]) < 0.08)
        if k.sum() < 25:
            status.append("nothing between jaws"); width.append(np.nan); shift.append(0.0); continue
        lo, hi = np.percentile(q[k, 0], [1, 99])
        w, s = hi - lo, lo - CLEARANCE - FIXED_FACE_X
        width.append(w); shift.append(s)
        if w > MAX_WIDTH:
            status.append("too wide"); continue
        if w < MIN_WIDTH:
            status.append("only an edge"); continue
        view = obj[k].mean(0)                                     # the camera is at the origin
        if abs(T[:3, 0] @ view) / np.linalg.norm(view) > MAX_VIEW_ALIGN:
            status.append("far side unseen"); continue
        T[:3, 3] += s * T[:3, 0]
        g = surf @ T[:3, :3].T + T[:3, 3]
        if (g @ table[:3] + table[3]).min() < table_gap:
            status.append("hits table")
        elif near_scene.query(g, distance_upper_bound=scene_gap)[0].min() < scene_gap:
            status.append("hits scene")
        elif (near_obj.query(g, distance_upper_bound=0.002)[0] < 0.002).sum() > 3:
            status.append("hits object")
        else:                                                     # points deep inside the gripper
            inside = lambda p: solid(p[np.linalg.norm(p - T[:3, 3] - 0.1 * T[:3, 2], axis=1) < 0.12], T)
            status.append("hits object" if inside(obj) > 3 else "hits scene" if inside(scene) else OK)
    return out, np.array(status), np.array(width), np.array(shift)


def T_grasp_gripperlink():
    return np.array(json.loads((ASSETS / "x_grippers/so101/T_grasp_gripperlink.json").read_text()))

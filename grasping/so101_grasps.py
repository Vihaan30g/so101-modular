"""Object cloud -> ranked SO101 grasps in the camera frame, with the checks GraspGen-X does not do."""
import json
from functools import lru_cache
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
CLEARANCE = 0.007        # gap left between the fixed jaw and the object, metres
MAX_VIEW_ALIGN = 0.5     # reject if closing is within 60 deg of the viewing direction: the far side is unseen,
                         # so the width would be underestimated
MAX_CONTACT_ANGLE = 25   # degrees between a jaw's push and the surface it touches. Friction of plastic holds up to about 27
OK = "ok"


def load_model():
    from graspgenx import get_checkpoints_version_dir
    from graspgenx.grasp_server import GraspGenXSampler
    from graspgenx.utils.checkpoint_io import load_model_cfg
    ck = str(get_checkpoints_version_dir())
    return GraspGenXSampler(load_model_cfg(ck + "/gen", ck + "/dis", None, None), "so101", assets_dir=str(ASSETS),
                            use_fast_inference=False)


def generate(points, sampler, num=400, seed=0):
    """Object points -> (N, 4, 4) grasps in the same frame, scores 0..1, and which method made each one."""
    import torch
    from graspgenx.samplers import run_planner_on_object
    torch.manual_seed(seed); np.random.seed(seed)
    centre = points.mean(0)
    g, score, source, _ = run_planner_on_object((points - centre).astype(np.float32), sampler, planner="graspmoe",
                                                grasp_threshold=-1.0, num_grasps=num, topk_num_grasps=-1)
    g = np.asarray(g, float).reshape(-1, 4, 4).copy()
    g[:, :3, 3] += centre
    return g, np.asarray(score, float).ravel(), list(source)


def add_flipped(grasps, source):
    """Also try every grasp turned 180 deg about the approach axis. For this gripper that is a different grasp: the fixed
    jaw goes to the other side."""
    return np.concatenate([grasps, grasps @ np.diag([-1.0, -1.0, 1.0, 1.0])]), list(source) + [f"{s}, flipped" for s in source]


def add_centred(grasps, source, obj):
    """Also try every grasp slid sideways (along the jaws' width) to the middle of what lies between the fingertips. On round
    objects this makes the jaws press on opposite sides."""
    new = grasps.copy()
    for T in new:
        q = (obj - T[:3, 3]) @ T[:3, :3]
        k = (q[:, 2] > Z_GRIP[0]) & (q[:, 2] < Z_GRIP[1]) & (abs(q[:, 0]) < 0.06) & (abs(q[:, 1]) < 0.06)
        if k.sum() >= 25:
            T[:3, 3] += (q[k, 1].min() + q[k, 1].max()) / 2 * T[:3, 1]
    return np.concatenate([grasps, new]), list(source) + [f"{s}, centred" for s in source]


def rescore(points, grasps, sampler):
    """GraspGen-X's own scoring network, applied to grasps we changed. Uses a private function of the pinned version."""
    import torch
    from graspgenx.samplers.graspmoe import _score_grasps_with_discriminator
    centre = points.mean(0)
    cloud = torch.from_numpy((points - centre).astype(np.float32)).cuda()
    if len(cloud) > 3500:                                    # what the model itself uses at most
        cloud = cloud[torch.randperm(len(cloud), generator=torch.Generator().manual_seed(0))[:3500].cuda()]
    return _score_grasps_with_discriminator(np.asarray(grasps), cloud, centre, sampler).astype(float)


def solid_faces(points, table):
    """The object as a solid: hull of the seen points and their shadow on the table. Faces as [outward normal, offset]."""
    from scipy.spatial import ConvexHull
    shadow = points - np.outer(points @ table[:3] + table[3], table[:3])
    return ConvexHull(np.concatenate([points, shadow])).equations


def contact_angle(faces, T):
    """Angle in degrees between the jaws' push (+-X of the grasp frame) and the solid's surface where they touch; the worse of
    the two jaws. nan if the jaws miss it."""
    y, z = np.meshgrid([-0.005, 0.0, 0.005], np.linspace(Z_GRIP[0], Z_GRIP[1] - 0.002, 9))
    start = np.stack([0 * y.ravel(), y.ravel(), z.ravel()], 1) @ T[:3, :3].T + T[:3, 3]
    slope, height = faces[:, :3] @ T[:3, 0], start @ faces[:, :3].T + faces[:, 3]          # line along X against every face
    with np.errstate(divide="ignore", invalid="ignore"):
        t = -height / slope
    first, last = np.where(slope < -1e-9, t, -np.inf), np.where(slope > 1e-9, t, np.inf)
    i, j = first.argmax(1), last.argmin(1)
    hit = first.max(1) < last.min(1)
    hit &= ~((abs(slope) <= 1e-9) & (height > 0)).any(1)
    if hit.sum() < 3:
        return np.nan
    return float(np.degrees(np.arccos(np.clip(min(np.median(-slope[i[hit]]), np.median(slope[j[hit]])), 0, 1))))


@lru_cache
def gripper_shape(n_surface):
    """Points on the gripper's surface, and its closed parts (to test whether a point is inside). Read from disk once."""
    mesh = trimesh.load(ASSETS / "x_grippers/so101/coll_mesh.obj", force="mesh")
    parts = mesh.split(only_watertight=True)
    return trimesh.sample.sample_surface(mesh, n_surface, seed=0)[0], parts


def check(grasps, obj, scene, table, adjust=None, max_contact_angle=MAX_CONTACT_ANGLE, scene_gap=0.008, table_gap=0.004, n_surface=4000):
    """Shift each grasp so the fixed jaw starts beside the object, then test it. Returns poses, status,
    object width, shift, and the worse of the two contact angles in degrees.

    adjust: optional function pose -> (pose, problem or None), applied after the shift. The arm's reach goes here, so that
    the collision tests below see the final pose."""
    surf, parts = gripper_shape(n_surface)
    near_scene, near_obj = cKDTree(scene), cKDTree(obj)
    faces = solid_faces(obj, table)

    def solid(p, T):
        q = (p - T[:3, 3]) @ T[:3, :3]
        return sum(int(m.contains(q).sum()) for m in parts) if len(q) else 0

    out, status, width, shift, angle = grasps.copy(), [], [], [], np.full(len(grasps), np.nan)
    for n, T in enumerate(out):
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
        if adjust:
            T[:], problem = adjust(T)
            if problem:
                status.append(problem); continue
        # Do the jaws push squarely on the surface? Off-centre on a round can, or on a corner, the object slips out.
        angle[n] = contact_angle(faces, T)
        if np.isnan(angle[n]):
            status.append("nothing between jaws"); continue
        if angle[n] > max_contact_angle:
            status.append("would slip out"); continue
        g = surf @ T[:3, :3].T + T[:3, 3]
        if (g @ table[:3] + table[3]).min() < table_gap:
            status.append("hits table")
        elif near_scene.query(g, distance_upper_bound=scene_gap)[0].min() < scene_gap:
            status.append("hits scene")
        elif (near_obj.query(g, distance_upper_bound=0.002)[0] < 0.002).sum() > 3:
            status.append("hits object")
        else:                                                     # points deep inside the gripper
            inside = lambda tree: solid(tree.data[tree.query_ball_point(T[:3, 3] + 0.1 * T[:3, 2], 0.12)], T)
            status.append("hits object" if inside(near_obj) > 3 else "hits scene" if inside(near_scene) else OK)
    return out, np.array(status), np.array(width), np.array(shift), angle


def T_grasp_gripperlink():
    return np.array(json.loads((ASSETS / "x_grippers/so101/T_grasp_gripperlink.json").read_text()))

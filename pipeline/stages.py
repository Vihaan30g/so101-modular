"""The perception and grasping stages. They run inside the GPU server (server.py), one function per stage.

Each stage reads the folders of earlier stages and writes its own: <run>/<number>_<name>/. Nothing is passed in memory, so
any stage can be inspected or run again on its own. Clouds and grasps are in the camera's optical frame; `T_base_cam`
(4x4, in 1_capture/meta_data.json) turns them into the robot's frame.
"""
import json
import sys
from collections import Counter
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

sys.path[:0] = ["/workspace/perception", "/workspace/grasping"]
import open3d as o3d
import so101_grasps as sg
from object_cloud import backproject, build, flying_pixels, load_frame
from scipy.spatial import ConvexHull
from segment import overlay
from so101_ik import SO101

ARM = SO101("/workspace/so101_description/urdf/so101.urdf")
T_GRASP_HAND = sg.T_grasp_gripperlink()
COLOURS = [(230, 60, 60), (60, 160, 60), (60, 100, 230), (220, 150, 0), (160, 60, 200), (0, 170, 170)]


def move(T, p):
    return p @ T[:3, :3].T + T[:3, 3]


def camera_pose(run):
    m = json.loads((run / "1_capture/meta_data.json").read_text())
    return np.array(m["T_base_cam"], float) if m.get("T_base_cam") else None


def inside(p, zone):
    return np.logical_and.reduce([(p[:, i] >= zone[a][0]) & (p[:, i] <= zone[a][1]) for i, a in enumerate("xyz") if a in zone])


def standing_hull(p, floor):
    """Convex hull of the seen points, extended down to the table: a solid stand-in for the object. Vertices, triangles."""
    q = np.concatenate([p, np.c_[p[:, :2], np.full(len(p), floor + 0.001)]])      # 1 mm gap: touching counts as a collision
    h = ConvexHull(q); v = q[h.vertices]
    if len(v) > 60:                                                     # planners do not need more corners than this
        i = np.arange(60) + 0.5; z = 1 - 2 * i / 60; t = np.pi * (1 + 5**0.5) * i
        d = np.stack([np.sqrt(1 - z * z) * np.cos(t), np.sqrt(1 - z * z) * np.sin(t), z], 1)
        v = v[np.unique((v @ d.T).argmax(0))]
    h = ConvexHull(v); f = h.simplices
    a, b, c = v[f[:, 0]], v[f[:, 1]], v[f[:, 2]]                        # all triangles must face outwards
    inward = np.einsum("ij,ij->i", np.cross(b - a, c - a), h.equations[:, :3]) < 0
    return v, np.where(inward[:, None], f[:, ::-1], f)


def detect(run, out, cfg, models, **_):
    """Finds things standing on the table: points above it, grouped by distance. Gives each a box for SAM."""
    rgb, depth, K = load_frame(run / "1_capture"); T = camera_pose(run); d = cfg["detect"]
    if T is None:
        raise ValueError("no camera pose in this frame, so the table cannot be located: give a --box instead")
    v, u = np.nonzero(np.isfinite(depth) & (depth > 0) & ~flying_pixels(depth))
    p = move(T, backproject(depth, K)[v, u])
    k = inside(p, cfg["workspace"]); p, u, v = p[k], u[k], v[k]
    found = []
    if len(p):
        cell, first, back = np.unique(np.floor(p / d["voxel"]).astype(int), axis=0, return_index=True, return_inverse=True)
        cloud = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(p[first]))
        lab = np.array(cloud.cluster_dbscan(eps=d["cluster_gap"], min_points=5))[back.ravel()]
        for i in range(lab.max() + 1):
            q = p[lab == i]; size = np.ptp(q, 0)
            if len(q) < d["min_points"] or size.max() > d["max_size"]:
                continue
            m = d["box_margin_px"]; uu, vv = u[lab == i], v[lab == i]
            hv, hf = standing_hull(q, cfg["table_top_z"])
            c = (hv.min(0) + hv.max(0)) / 2
            found.append(dict(box=[int(max(uu.min() - m, 0)), int(max(vv.min() - m, 0)), int(uu.max() + m), int(vv.max() + m)],
                              centre=c.round(4).tolist(), size=np.ptp(hv, 0).round(4).tolist(), points=int(len(q)),
                              done=bool(inside(c[None], cfg["place_zone"])[0]),
                              hull=dict(vertices=hv.round(5).tolist(), triangles=hf.tolist())))
    # To do first: easiest distance for the arm (about 0.22 m from its first axis)
    found.sort(key=lambda o: (o["done"], abs(np.hypot(o["centre"][0] - ARM.pan_xy[0], o["centre"][1]) - 0.22)))
    im = Image.fromarray(rgb); dr = ImageDraw.Draw(im)
    for i, o in enumerate(found):
        dr.rectangle(o["box"], outline=COLOURS[i % len(COLOURS)], width=3)
        dr.text((o["box"][0] + 4, o["box"][1] - 14), f"{i}{' (done)' if o['done'] else ''}", fill="black")
    im.save(out / "boxes.png")
    (out / "objects.json").write_text(json.dumps(found, indent=1))
    return dict(objects=len(found), to_do=sum(not o["done"] for o in found), sizes_mm=[[round(s * 1e3) for s in o["size"]] for o in found])


def segment(run, out, cfg, models, target=0, box=None, **_):
    """Box -> exact outline of the object, with SAM 2.1."""
    rgb = np.asarray(Image.open(run / "1_capture/rgb.png").convert("RGB"))
    box = box or json.loads((run / "2_detect/objects.json").read_text())[target]["box"]
    mask, quality = models.sam(rgb, box=box)
    Image.fromarray(mask.astype(np.uint8) * 255).save(out / "mask.png")
    overlay(rgb, mask, box=box).save(out / "mask_overlay.png")
    return dict(target=target, box=list(map(int, box)), pixels=int(mask.sum()), sam_quality=round(quality, 3))


def cloud(run, out, cfg, models, **_):
    """Mask + depth -> clean object cloud, surroundings, table plane. Also the object's solid stand-in for MoveIt."""
    rgb, depth, K = load_frame(run / "1_capture"); T = camera_pose(run)
    if T is not None:                                                   # the arm is no obstacle to itself: MoveIt handles it
        b = move(T, backproject(np.nan_to_num(depth, posinf=0, neginf=0), K).reshape(-1, 3)).reshape(*depth.shape, 3)
        depth = np.where(b[..., 0] < cfg["workspace"]["x"][0] - 0.02, 0, depth)
    mask = np.asarray(Image.open(run / "3_segment/mask.png")) > 0
    c = build(rgb, depth, K, mask)
    np.savez_compressed(out / "clouds.npz", **c)
    info = dict(raw_points=len(c["object_raw"]), points=len(c["object"]), scene_points=len(c["scene"]))
    if T is not None:
        v, f = standing_hull(move(T, c["object"]), cfg["table_top_z"])
        (out / "target_hull.json").write_text(json.dumps(dict(vertices=v.round(5).tolist(), triangles=f.tolist())))
        n = T[:3, :3] @ c["table"][:3]; h = c["table"][3] - n @ T[:3, 3]   # plane in base frame: n.x + h = 0
        info |= dict(size_mm=(np.ptp(v, 0) * 1e3).round().tolist(),
                     table_tilt_deg=round(float(np.degrees(np.arccos(np.clip(n[2], -1, 1)))), 2),
                     table_height_error_mm=round(float((-h - n[0] * 0.25) / n[2] - cfg["table_top_z"]) * 1e3, 1))
    return info


def grasps(run, out, cfg, models, seed=0, **_):
    """GraspGen-X proposals -> turned to fit the arm -> scored again -> fixed jaw placed beside the object -> collision checks."""
    c = np.load(run / "4_cloud/clouds.npz"); T = camera_pose(run); g = cfg["grasps"]
    G, score, source = sg.generate(c["object"], models.graspgen, num=g["num"], seed=seed)
    G, source = sg.add_flipped(G, source); G, source = sg.add_centred(G, source, c["object"])
    tried = len(G); early = {}
    turned = {}
    adjust = None
    if T is not None:
        Ti = np.linalg.inv(T); tcp = (np.linalg.inv(T_GRASP_HAND) @ [0, 0, 0.13, 1])[:3]
        first, _ = ARM.project(T @ G @ T_GRASP_HAND, tcp)
        original = G; G = Ti @ first @ np.linalg.inv(T_GRASP_HAND)
        # The checks below are slow, so drop hopeless ones now: turned too far, or out of reach
        far = np.arccos(np.clip((np.einsum("nij,nij->n", G[:, :3, :3], original[:, :3, :3]) - 1) / 2, -1, 1)) > np.radians(g["max_turn_deg"])
        reach = ARM.ik(first)[1].any(1); keep = ~far & reach
        early = {"arm cannot point that way": int(far.sum()), "out of reach": int((~far & ~reach).sum())}
        G, original, source = G[keep], original[keep], [s for s, k in zip(source, keep) if k]
        if not len(G):
            raise ValueError("no grasp is within the arm's reach")

        def adjust(P):
            hand, _ = ARM.project(T @ P @ T_GRASP_HAND, tcp)
            new = Ti @ hand @ np.linalg.inv(T_GRASP_HAND)
            back = hand.copy(); back[:3, 3] += g["approach"] * hand[:3, 2]                  # hand points along -Z
            (_, ok), (_, ok_back) = ARM.ik(hand), ARM.ik(back)
            problem = "out of reach" if not ok.any() else "no reachable approach" if not (ok & ok_back).any() else None
            return new, problem
    score = sg.rescore(c["object"], G, models.graspgen)
    P, status, width, shift, angle = sg.check(G, c["object"], c["scene"], c["table"], adjust)
    relaxed = not (status == sg.OK).any() and (status == "would slip out").any()
    if relaxed:         # seen only from the front, an object looks thin and every contact looks slanted: do without that test
        P, status, width, shift, angle = sg.check(G, c["object"], c["scene"], c["table"], adjust, max_contact_angle=90)
    if T is not None:                                                   # how far each one was turned in the end
        turn = np.degrees(np.arccos(np.clip((np.einsum("nij,nij->n", P[:, :3, :3], original[:, :3, :3]) - 1) / 2, -1, 1)))
        status = np.where(turn > g["max_turn_deg"], "arm cannot point that way", status)
    else:
        turn = np.zeros(len(P))
    status = np.where((status == sg.OK) & (score < g["min_score"]), "low score", status)
    rank_score = score - 0.01 * np.nan_to_num(angle, nan=90)            # squarer contact first: 10 degrees cost 0.1 of score
    order = np.lexsort((-rank_score, status != sg.OK))
    P, score, status, width, shift, turn, angle, rank_score = (a[order] for a in (P, score, status, width, shift, turn, angle, rank_score))
    hand = P @ T_GRASP_HAND
    np.savez_compressed(out / "grasps.npz", T_cam_grasp=P, T_cam_gripperlink=hand, score=score, status=status, width=width, shift=shift,
                        turn_deg=turn, contact_deg=angle, rank_score=rank_score, source=[source[i] for i in order],
                        **({"T_base_gripperlink": T @ hand} if T is not None else {}))
    ok = status == sg.OK
    return dict(candidates=tried, usable=int(ok.sum()), slip_test="skipped: it rejected everything" if relaxed else "used",
                outcomes=dict((Counter(status.tolist()) + Counter(early)).most_common()),
                best_score=round(float(score[ok].max()), 3) if ok.any() else None,
                median_width_mm=round(float(np.median(width[ok])) * 1e3) if ok.any() else None,
                median_turn_deg=round(float(np.median(turn[ok])), 1) if ok.any() else None,
                median_contact_deg=round(float(np.median(angle[ok])), 1) if ok.any() else None)


STAGES = {"detect": detect, "segment": segment, "cloud": cloud, "grasps": grasps}

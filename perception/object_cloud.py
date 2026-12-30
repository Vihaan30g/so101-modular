"""Mask + aligned depth + intrinsics -> clean object cloud, scene cloud and table plane.

Everything is in metres in the camera OPTICAL frame: +X right, +Y down, +Z forward.
"""
import json
from pathlib import Path

import numpy as np
import open3d as o3d
from PIL import Image
from scipy import ndimage as ndi
from scipy.spatial import cKDTree


def load_frame(folder):
    """Reads rgb.png, depth.npy (metres, along the optical axis) and the 3x3 `intrinsics` in meta_data.json."""
    folder = Path(folder)
    rgb = np.asarray(Image.open(folder / "rgb.png").convert("RGB"))
    depth = np.load(folder / "depth.npy").astype(np.float32)
    K = np.array(json.loads((folder / "meta_data.json").read_text())["intrinsics"], float)
    if rgb.shape[:2] != depth.shape:
        raise ValueError(f"depth {depth.shape} is not aligned with RGB {rgb.shape[:2]}")
    seen = depth[np.isfinite(depth) & (depth > 0)]
    if not 0.1 < np.median(seen) < 20:
        raise ValueError(f"median depth is {np.median(seen):.1f}; expected metres (is it in millimetres?)")
    return rgb, depth, K


def backproject(depth, K):
    v, u = np.indices(depth.shape)
    return np.stack([(u - K[0, 2]) * depth / K[0, 0], (v - K[1, 2]) * depth / K[1, 1], depth], -1)


def flying_pixels(depth, jump=0.015):
    """Pixels where depth jumps between neighbours: the camera mixes object and background there."""
    d = np.where(np.isfinite(depth) & (depth > 0), depth, np.nan)
    hi = ndi.maximum_filter(np.nan_to_num(d, nan=-1e3), 3)
    lo = ndi.minimum_filter(np.nan_to_num(d, nan=1e3), 3)
    return (hi - lo) > np.maximum(jump, 0.02 * np.nan_to_num(d))


def to_o3d(p):
    return o3d.geometry.PointCloud(o3d.utility.Vector3dVector(np.asarray(p, float)))


def build(rgb, depth, K, mask, shrink_px=3, crop=0.45, max_depth=3.0, table_trim=0.008):
    xyz = backproject(depth, K)
    valid = np.isfinite(depth) & (depth > 0) & (depth < max_depth)
    fly = flying_pixels(depth)

    raw = mask & valid
    inner = ndi.binary_erosion(mask, iterations=shrink_px) if shrink_px else mask
    keep = inner & valid & ~fly
    if keep.sum() < 100:
        raise ValueError("fewer than 100 object points left; check the mask and the depth")
    p, c = xyz[keep], rgb[keep]
    # scene = everything near the object that is not the object (mask grown, so its own rim is no obstacle)
    near = np.linalg.norm(xyz - np.median(p, 0), axis=-1) < crop
    other = valid & near & ~fly & ~ndi.binary_dilation(mask, iterations=6)
    s, sc = xyz[other], rgb[other]
    if len(s):                                  # one point per 3 mm is enough for obstacles, and 10x faster
        thin = to_o3d(s); thin.colors = o3d.utility.Vector3dVector(sc / 255.0); thin = thin.voxel_down_sample(0.003)
        s, sc = np.asarray(thin.points), (np.asarray(thin.colors) * 255).round().astype(np.uint8)
        _, i = to_o3d(s).remove_radius_outlier(6, 0.012)
        s, sc = s[i], sc[i]

    # table plane [n, d]: n.x + d = height above the table; n points towards the camera
    plane, inliers = to_o3d(s).segment_plane(0.006, 3, 1000)
    plane = np.array(plane) / np.linalg.norm(plane[:3])
    plane *= np.sign(plane[3]) or 1

    # object: drop points lying on the table, keep the dense pieces, drop isolated points.
    # Starting from the largest piece, neighbours are added in a chain: a box can show two faces joined by a thin edge.
    up = p @ plane[:3] + plane[3] > table_trim
    p, c = p[up], c[up]
    lab = np.array(to_o3d(p).cluster_dbscan(eps=0.007, min_points=12))
    if (lab >= 0).sum() < 100:
        raise ValueError("the object cloud falls apart; the depth is too sparse for this object")
    size = np.bincount(lab[lab >= 0])
    good, todo = [], [int(size.argmax())]
    while todo:
        good.append(k := todo.pop())
        here = cKDTree(p[lab == k])
        todo += [j for j in range(len(size)) if j not in good + todo and size[j] >= 30
                 and here.query(p[lab == j])[0].min() < 0.02]
    keep = np.isin(lab, good)
    p, c = p[keep], c[keep]
    _, i = to_o3d(p).remove_statistical_outlier(20, 2.0)
    p, c = p[i], c[i]
    return dict(object=p, object_rgb=c, object_raw=xyz[raw], object_raw_rgb=rgb[raw], scene=s, scene_rgb=sc,
                table=plane, table_inlier_fraction=np.array(len(inliers) / max(len(s), 1)))

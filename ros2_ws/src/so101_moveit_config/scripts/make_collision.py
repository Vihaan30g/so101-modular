"""Light collision shapes for Gazebo and MoveIt: every CAD part becomes one convex hull; the two jaws become a few, so the
gap between them stays open. Only needed again if the CAD meshes change. Runs in the grasping container (needs trimesh):

  docker compose -f docker/compose.yaml run --rm -v ./ros2_ws/src:/src grasping python /src/so101_moveit_config/scripts/make_collision.py /src
"""
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import trimesh

src = Path(sys.argv[1]); meshes = src / "so101_description/meshes"; out = src / "so101_moveit_config/meshes/collision"
JAWS = {"wrist_roll_follower_so101_v1": 14, "moving_jaw_so101_v1": 12}      # slices along the longest side
used = {Path(m.get("filename")).stem for c in ET.parse(src / "so101_description/urdf/so101.urdf").iter("collision") for m in c.iter("mesh")}
i = np.arange(400) + 0.5; z = 1 - 2 * i / 400; t = np.pi * (1 + 5**0.5) * i
DIRS = np.stack([np.sqrt(1 - z * z) * np.cos(t), np.sqrt(1 - z * z) * np.sin(t), z], 1)
total, worst = 0, 0.0
for old in out.glob("*.stl"):
    old.unlink()
for name in sorted(used):
    m = trimesh.load(meshes / f"{name}.stl", force="mesh")
    pieces = [m]
    if name in JAWS:
        k = int(np.argmax(m.extents)); edges = np.linspace(*m.bounds[:, k], JAWS[name] + 1); n = np.eye(3)[k]; pieces = []
        for a, b in zip(edges[:-1], edges[1:]):
            s = m.slice_plane(n * a, n).slice_plane(n * b, -n)
            # a slice through the wrist housing can hold separate walls: keep them separate
            pieces += [q for q in s.split(only_watertight=False) if q.extents.max() > 0.004 and len(q.vertices) >= 12]
    for i, q in enumerate(pieces):
        h = q.convex_hull
        if h.volume < 1e-9:
            continue
        if len(h.faces) > 200:                      # keep only the outermost corner in each of 400 directions
            small = trimesh.convex.convex_hull(h.vertices[np.unique((h.vertices @ DIRS.T).argmax(0))])
            worst = max(worst, np.linalg.norm(h.vertices - trimesh.proximity.closest_point(small, h.vertices)[0], axis=1).max())
            h = small
        h.export(out / f"{name}__{i:02d}.stl"); total += len(h.faces)
    print(f"{name:40s} {len(m.faces):6d} triangles -> {len(pieces)} hulls")
print(f"total triangles {total}; corners cut by at most {worst * 1e3:.1f} mm")

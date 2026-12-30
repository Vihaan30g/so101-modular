"""Check the wizard's config, then write the collision mesh it leaves out.

Without coll_mesh.obj GraspGen-X silently uses a 1 cm box, so collision filtering would do almost nothing.
"""
import argparse, json, shutil
from pathlib import Path

import numpy as np
import trimesh
import yourdfpy

HERE = Path(__file__).resolve().parent
p = argparse.ArgumentParser()
p.add_argument("--assets", type=Path, default=HERE / "assets/x_grippers/so101")
d = p.parse_args().assets
c = json.loads((d / "config.json").read_text())

assert np.allclose(c["base_rotation"], np.eye(4)), "Step 1 must stay unrotated: the frame is already in the URDF"
robot = yourdfpy.URDF.load(str(d / "gripper.urdf"))
robot.update_cfg(c["open"])
parts = []
for name, mesh in robot.scene.geometry.items():
    m = mesh.copy()
    m.apply_transform(robot.scene.graph.get(name)[0])
    parts.append(m)
mesh = trimesh.util.concatenate(parts)
mesh.export(d / "coll_mesh.obj")
shutil.copy2(HERE / "source/T_grasp_gripperlink.json", d)

print("open/close rad:", c["open"], c["close"], "| type:", c["type"], "| symmetric:", c["symmetric"])
for k, v in c["sweep_volume"].items():
    print(f"  {k:9s}", np.round(np.array(v) * 1000, 1).tolist(), "mm")
print("collision mesh:", len(mesh.faces), "faces, size mm", (mesh.extents * 1000).round(1).tolist())

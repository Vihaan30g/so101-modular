"""One command: RGB-D frame + box -> mask -> object cloud -> SO101 grasps -> viewer (http://localhost:8080).

  python /workspace/grasping/run_pipeline.py --frame /workspace/data/samples/scene_00 --box 655,528,712,690
Results go to /workspace/outputs/<timestamp>_<name>/.
"""
import argparse, json, subprocess, sys, time
from collections import Counter
from pathlib import Path

import numpy as np
from PIL import Image

sys.path.insert(0, "/workspace/perception")
from object_cloud import build, load_frame
import so101_grasps as sg

p = argparse.ArgumentParser()
p.add_argument("--frame", type=Path, required=True, help="folder with rgb.png, depth.npy, meta_data.json")
p.add_argument("--box", help="u0,v0,u1,v1 around the object, in pixels (most reliable)")
p.add_argument("--point", action="append", default=[], help="u,v on the object; can be repeated")
p.add_argument("--name", default="object")
p.add_argument("--no-view", action="store_true")
p.add_argument("--seed", type=int, default=0)
a = p.parse_args()

out = Path("/workspace/outputs") / f"{time.strftime('%Y%m%d_%H%M%S')}_{a.frame.name}_{a.name}"
out.mkdir(parents=True)
cmd = ["/opt/venv-sam/bin/python", "/workspace/perception/segment.py", "--rgb", a.frame / "rgb.png", "--out", out]
cmd += (["--box", a.box] if a.box else []) + [x for q in a.point for x in ("--point", q)]
subprocess.run(list(map(str, cmd)), check=True)          # a separate process, so its GPU memory is freed

rgb, depth, K = load_frame(a.frame)
mask = np.asarray(Image.open(out / "mask.png")) > 0
c = build(rgb, depth, K, mask)
np.savez_compressed(out / "clouds.npz", **c)
print(f"[cloud] object {len(c['object_raw'])} raw -> {len(c['object'])} clean points; scene {len(c['scene'])}; "
      f"table fits {c['table_inlier_fraction']:.0%} of the scene")

grasps, score, source = sg.generate(c["object"], seed=a.seed)
poses, status, width, shift = sg.check(grasps, c["object"], c["scene"], c["table"])
order = np.lexsort((-score, status != sg.OK))            # usable first, then by score
poses, score, status, width, shift = poses[order], score[order], status[order], width[order], shift[order]
source = [source[i] for i in order]
np.savez_compressed(out / "grasps.npz", T_cam_grasp=poses, T_cam_gripperlink=poses @ sg.T_grasp_gripperlink(),
                    score=score, status=status, width=width, shift=shift, source=source)
ok = status == sg.OK
summary = dict(frame=str(a.frame), box=a.box, points=a.point, seed=a.seed, candidates=len(score), usable=int(ok.sum()),
               outcomes=dict(Counter(status.tolist())), best_score=float(score[ok].max()) if ok.any() else None,
               median_width_mm=float(np.nanmedian(width[ok]) * 1e3) if ok.any() else None,
               median_shift_mm=float(np.median(abs(shift[ok])) * 1e3) if ok.any() else None)
(out / "summary.json").write_text(json.dumps(summary, indent=1))
print(f"[grasps] {ok.sum()} usable of {len(score)}:", summary["outcomes"], "| best score", summary["best_score"])
print("[saved]", out)
if not a.no_view:
    subprocess.run([sys.executable, "/workspace/grasping/viewer.py", str(out)])

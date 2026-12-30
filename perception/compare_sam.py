"""Compare SAM 2.1 sizes and prompt types on the sample scenes (their supplied masks are only approximate)."""
import json, sys, time
import numpy as np, torch
from PIL import Image
from scipy.ndimage import distance_transform_edt as edt
from segment import Segmenter, overlay

out = sys.argv[1]
torch.cuda.init()
for size in ("tiny", "small", "large"):
    torch.cuda.empty_cache(); torch.cuda.reset_peak_memory_stats()
    s, rows, times = Segmenter(size), [], []
    for scene in ("00", "01"):
        d = f"/workspace/data/samples/scene_{scene}/"
        m = json.load(open(d + "meta_data.json")); g = np.array(Image.open(d + "seg.png")); rgb = np.array(Image.open(d + "rgb.png").convert("RGB"))
        tiles = {}
        for n, l in m["label_map"].items():
            if not n.startswith("obj") or n in m["obj_denylist"] or (g == l).sum() < 100: continue
            gt = g == l; v, u = np.unravel_index(edt(gt).argmax(), gt.shape); y, x = np.nonzero(gt)
            box = [x.min() - 4, y.min() - 4, x.max() + 4, y.max() + 4]
            for kind, kw in (("point", dict(points=[[u, v]])), ("box", dict(box=box))):
                torch.cuda.synchronize(); t = time.time(); k, q = s(rgb, **kw); times.append(time.time() - t)
                rows.append((scene + " " + n, kind, (k & gt).sum() / (k | gt).sum(), (k & gt).sum() / gt.sum(), q))
                tiles.setdefault(kind, np.zeros_like(gt)); tiles[kind] |= k
        for kind, k in tiles.items(): overlay(rgb, k).save(f"{out}/{size}_{kind}_{scene}.png")
    print(f"\n{size}: peak VRAM {torch.cuda.max_memory_allocated() / 1e6:.0f} MB, median {np.median(times) * 1e3:.0f} ms per object")
    for kind in ("point", "box"):
        r = [x for x in rows if x[1] == kind]; print(f"  {kind:5s} mean IoU {np.mean([x[2] for x in r]):.2f}  mean coverage {np.mean([x[3] for x in r]):.2f}  low:", [(x[0], round(float(x[2]), 2)) for x in r if x[2] < .7])
    del s

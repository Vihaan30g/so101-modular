"""RGB image + a click or a box -> object mask, with SAM 2.1.

Runs in the SAM environment of the grasping image:
  /opt/venv-sam/bin/python /workspace/perception/segment.py --rgb rgb.png --point 684,610 --out DIR
Writes DIR/mask.png (255 = object) and DIR/mask_overlay.png.
"""
import argparse, json, os, time
from pathlib import Path

os.environ.setdefault("TRANSFORMERS_VERBOSITY", "error")   # hides a harmless "sam2_video" notice
import numpy as np
import torch
from PIL import Image, ImageDraw

MODELS = Path("/workspace/data/models")


class Segmenter:
    def __init__(self, size="tiny", device="cuda"):
        from transformers import Sam2Model, Sam2Processor
        path = MODELS / f"sam2.1-hiera-{size}"
        self.device = device
        self.processor = Sam2Processor.from_pretrained(path, local_files_only=True)
        self.model = Sam2Model.from_pretrained(path, local_files_only=True).to(device).eval()

    @torch.inference_mode()
    def __call__(self, rgb, points=None, labels=None, box=None):
        """rgb: HxWx3 uint8. points: [[u, v], ...]. labels: 1 = object, 0 = background. box: [u0, v0, u1, v1].

        Returns (HxW bool mask, SAM's own quality estimate 0..1).
        """
        kw = {}
        if points:
            kw["input_points"] = [[[[float(c) for c in p] for p in points]]]
            kw["input_labels"] = [[list(labels or [1] * len(points))]]
        if box:
            kw["input_boxes"] = [[[float(c) for c in box]]]
        x = self.processor(images=Image.fromarray(rgb), return_tensors="pt", **kw).to(self.device)
        # One click is ambiguous (label, cap or whole bottle?), so SAM offers 3 masks; keep its best one.
        ambiguous = box is None and len(points or []) == 1
        y = self.model(**x, multimask_output=ambiguous)
        masks = self.processor.post_process_masks(y.pred_masks.cpu(), x["original_sizes"].cpu())[0][0]
        q = y.iou_scores[0, 0].cpu().numpy()
        i = int(q.argmax())
        return masks[i].numpy().astype(bool), float(q[i])


def overlay(rgb, mask, points=(), labels=(), box=None):
    a = rgb.astype(float)
    a[mask] = 0.45 * a[mask] + 0.55 * np.array([0, 255, 80])
    im = Image.fromarray(a.astype(np.uint8))
    d = ImageDraw.Draw(im)
    for (u, v), l in zip(points, labels):
        d.ellipse([u - 6, v - 6, u + 6, v + 6], fill="white" if l else "red", outline="black", width=2)
    if box:
        d.rectangle(box, outline="yellow", width=2)
    return im


if __name__ == "__main__":
    ints = lambda s: [int(float(x)) for x in s.split(",")]
    p = argparse.ArgumentParser()
    p.add_argument("--rgb", required=True)
    p.add_argument("--point", type=ints, action="append", default=[], help="u,v on the object; can be repeated")
    p.add_argument("--not-point", type=ints, action="append", default=[], help="u,v on something to leave out")
    p.add_argument("--box", type=ints, help="u0,v0,u1,v1")
    p.add_argument("--model", default="tiny", choices=["tiny", "small", "large"])
    p.add_argument("--out", type=Path, required=True)
    a = p.parse_args()
    if not a.point and not a.box:
        p.error("give at least one --point or a --box")
    rgb = np.asarray(Image.open(a.rgb).convert("RGB"))
    pts, lab = a.point + a.not_point, [1] * len(a.point) + [0] * len(a.not_point)
    t = time.time()
    mask, quality = Segmenter(a.model)(rgb, pts, lab, a.box)
    a.out.mkdir(parents=True, exist_ok=True)
    Image.fromarray(mask.astype(np.uint8) * 255).save(a.out / "mask.png")
    overlay(rgb, mask, pts, lab, a.box).save(a.out / "mask_overlay.png")
    info = dict(model=a.model, points=pts, labels=lab, box=a.box, sam_quality=quality, pixels=int(mask.sum()))
    (a.out / "mask.json").write_text(json.dumps(info, indent=1))
    print(f"[segment] {mask.sum()} pixels, SAM quality {quality:.2f}, {time.time() - t:.1f} s including loading")

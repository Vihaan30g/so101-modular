"""Runs the pipeline stage by stage. Lives in the ROS container; started by ./so101 (see that file for the commands).

  1 capture  2 detect  3 segment  4 cloud  5 grasps  6 plan  7 execute  8 verify
Stages 2-5 are done by the GPU server, the others here. Every stage has its own folder in outputs/runs/<id>/, and run.json
records its result and time, so a run can be inspected afterwards or continued from any stage.
"""
import argparse
import json
import os
import shutil
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path

import numpy as np
import yaml
from PIL import Image

RUNS = Path("/workspace/outputs/runs")
SERVER = os.environ.get("GRASP_SERVER", "http://grasping:8000")
CFG = yaml.safe_load((Path(__file__).parent / "config.yaml").read_text())
STAGES = ["capture", "detect", "segment", "cloud", "grasps", "plan", "execute", "verify"]


class StageFailed(Exception):
    pass


def ask_server(stage, run, folder, params):
    q = urllib.request.Request(f"{SERVER}/stage", json.dumps(dict(stage=stage, run=str(run), folder=folder, params=params)).encode())
    try:
        return json.loads(urllib.request.urlopen(q, timeout=120).read())
    except urllib.error.HTTPError as e:
        raise StageFailed(json.loads(e.read())["error"])
    except urllib.error.URLError as e:
        raise StageFailed(f"GPU server not reachable at {SERVER} ({e.reason}). Is it still loading? See ./so101 logs grasping")


class Run:
    def __init__(self, folder):
        self.dir = folder
        self.file = folder / "run.json"
        self.info = json.loads(self.file.read_text()) if self.file.exists() else dict(id=folder.name, stages={})

    def folder(self, stage):
        return self.dir / f"{STAGES.index(stage) + 1}_{stage}"

    def do(self, stage, work, quiet=False):
        """Run one stage, time it, record the result. Later stages are forgotten: they were made from older data."""
        for s in STAGES[STAGES.index(stage):]:
            self.info["stages"].pop(s, None); shutil.rmtree(self.folder(s), ignore_errors=True)
        out = self.folder(stage); out.mkdir()
        t = time.time(); error = None; r = {}
        try:
            r = work(out) or {}
        except StageFailed as e:
            error = str(e); r = getattr(e, "info", {})
        r = dict(r, ok=error is None, seconds=r.get("seconds", round(time.time() - t, 3)))
        if error:
            r["error"] = error
        self.info["stages"][stage] = r
        self.file.write_text(json.dumps(self.info, indent=1))
        if not quiet:
            print(f"  {STAGES.index(stage) + 1} {stage:8s} {'ok  ' if r['ok'] else 'FAIL'} {r['seconds']:6.2f} s  {describe(stage, r)}", flush=True)
        if error:
            raise StageFailed(f"{stage}: {error}")
        return r.get("summary", {})


def describe(stage, r):
    if not r["ok"]:
        return r["error"]
    s = r.get("summary", {})
    return {
        "capture": lambda: f"{s['size']}, depth on {s['depth_valid']:.0%} of pixels",
        "detect": lambda: f"{s['objects']} objects, {s['to_do']} to do, sizes {s['sizes_mm']} mm",
        "segment": lambda: f"object {s['target']}: {s['pixels']} pixels, SAM quality {s['sam_quality']}",
        "cloud": lambda: f"{s['points']} points" + (f", {s['size_mm']} mm, table off by {s['table_height_error_mm']} mm" if "size_mm" in s else ""),
        "grasps": lambda: f"{s['usable']} usable of {s['candidates']}, best score {s['best_score']}",
        "plan": lambda: f"grasp {s['grasp']}, MTC needed {s['plan_seconds']:.1f} s",
        "execute": lambda: s["message"],
        "verify": lambda: s["message"],
    }[stage]()


def ros():
    """The ROS connection, made on first use: stages 2-5 do not need it."""
    global _ros
    if "_ros" not in globals():
        from ros_io import RosIO
        _ros = RosIO()
    return _ros


def at_home():
    from so101_moveit_config import ARM, cell
    q = ros().joints(); home = cell()["home"]
    return all(abs(q[j] - home[j]) < 0.1 for j in ARM)


def capture(out, frame=None, first=True):
    if frame:                                                   # a saved frame instead of the camera
        for n in ("rgb.png", "depth.npy", "meta_data.json"):
            shutil.copy(Path(frame) / n, out / n)
        depth = np.load(out / "depth.npy")
    else:
        if first and not at_home() and not (ros().recover() and at_home()):
            raise StageFailed("the arm is not at its home pose and could not get there, so it would hide the table")
        rgb, depth, K, T = ros().capture()
        Image.fromarray(rgb).save(out / "rgb.png", compress_level=1)
        np.save(out / "depth.npy", depth)
        (out / "meta_data.json").write_text(json.dumps(dict(intrinsics=K.tolist(), T_base_cam=T.tolist(), depth_unit="metres",
                                                            camera_frame="optical: x right, y down, z forward"), indent=1))
    good = np.isfinite(depth) & (depth > 0)
    near, far = np.percentile(depth[good], [1, 99])
    g = np.where(good, 255 * (1 - np.clip((np.nan_to_num(depth, posinf=0, neginf=0) - near) / (far - near), 0, 1)), 0)
    Image.fromarray(g.astype(np.uint8)).save(out / "depth.png")
    return dict(summary=dict(size=f"{depth.shape[1]}x{depth.shape[0]}", depth_valid=round(float(good.mean()), 3), source=str(frame or "camera")))


def free_places(others, target, most=12):
    """Spots where the target fits with room for the hand. First those as far from the base as the object is now: the arm only
    has to turn to get there, so they are always within reach. Then the spots of a grid."""
    z, g = CFG["place_zone"], CFG["place_grid"]; radius = lambda o: np.hypot(*o["size"][:2]) / 2
    steps = lambda r: np.arange(r[0], r[1] + 1e-6, g["step"])
    gap = lambda p: min([np.hypot(p[0] - o["centre"][0], p[1] - o["centre"][1]) - radius(o) - radius(target) for o in others] + [0.06])
    r = np.hypot(target["centre"][0] - 0.0388, target["centre"][1])                # 0.0388: the shoulder_pan axis
    arc = [(0.0388 + r * np.cos(a), r * np.sin(a)) for a in np.radians(np.arange(-75, -20, 4))]
    arc = [p for p in arc if all(z[k][0] + 0.02 <= v <= z[k][1] - 0.01 for k, v in zip("xy", p))]
    chosen = []
    for spots, share in ((arc, most // 2), ([(x, y) for x in steps(g["x"]) for y in steps(g["y"])], most)):
        for p in sorted((p for p in spots if gap(p) > CFG["hand_room"]), key=lambda p: -gap(p)):
            if len(chosen) < share and all(np.hypot(p[0] - c[0], p[1] - c[1]) > 0.025 for c in chosen):
                chosen.append([round(float(v), 3) for v in p])
    return chosen


def grown(hull, m):
    """Obstacle with a safety margin of m metres, sideways and on top (not downwards: it stands on the table)."""
    v = np.array(hull["vertices"]); c = (v.min(0) + v.max(0)) / 2; d = v[:, :2] - c[:2]
    v[:, :2] += m * d / np.maximum(np.linalg.norm(d, axis=1, keepdims=True), 1e-6)
    v[v[:, 2] > c[2], 2] += m
    return dict(vertices=v.tolist(), triangles=hull["triangles"])


def plan(run, out, execute):
    g = np.load(run.folder("grasps") / "grasps.npz")
    ok = np.flatnonzero(g["status"] == "ok")[: CFG["grasps"]["max_candidates"]]
    if not len(ok):
        raise StageFailed("no usable grasp for this object")
    file = run.folder("detect") / "objects.json"
    if not file.exists():
        raise StageFailed("planning needs the detect stage (it knows the other objects): run without --box")
    objects = json.loads(file.read_text())
    target = run.info["stages"]["segment"]["summary"]["target"]
    others = [o for i, o in enumerate(objects) if i != target]
    places = free_places(others, objects[target])
    if not places:
        raise StageFailed("no free place left")
    r = ros().pick_place(g["T_base_gripperlink"][ok], 1 - g["rank_score"][ok], json.loads((run.folder("cloud") / "target_hull.json").read_text()),
                         [grown(o["hull"], CFG["plan"]["obstacle_margin"]) for o in others], places, CFG["plan"]["timeout"], execute)
    (out / "mtc.json").write_text(json.dumps(r, indent=1))
    width = max(map(len, r["stages"]["name"]))
    lines = [f"{'stage':{width}s}  solutions  failures  most common reason"]
    lines += [f"{n:{width}s}  {s:9d}  {f:8d}  {c}" for n, s, f, c in zip(*(r["stages"][k] for k in ("name", "solutions", "failures", "comment")))]
    (out / "mtc.txt").write_text("\n".join(lines) + "\n")
    summary = dict(grasp=r["grasp"], plan_seconds=r["plan_seconds"], candidates=len(ok), places=len(places))
    if r["grasp"] < 0:
        e = StageFailed(f"{r['message']}; see {out.name}/mtc.txt"); e.info = dict(summary=summary); raise e
    return dict(summary=summary, seconds=round(r["plan_seconds"], 3)), r


def verify(run, out):
    """Look again: has the object left its old spot, and is something of that size standing in the place zone?"""
    capture(out, first=False)
    link = run.dir / "tmp_verify"; shutil.rmtree(link, ignore_errors=True); link.mkdir()
    (link / "1_capture").symlink_to(out)
    try:
        ask_server("detect", link, "2_detect", {})
        now = json.loads((link / "2_detect/objects.json").read_text()); shutil.copy(link / "2_detect/boxes.png", out / "boxes.png")
    finally:
        shutil.rmtree(link)
    before = json.loads((run.folder("detect") / "objects.json").read_text())
    old = before[run.info["stages"]["segment"]["summary"]["target"]]
    gone = all(np.linalg.norm(np.subtract(o["centre"][:2], old["centre"][:2])) > 0.03 for o in now)
    placed = [o for o in now if o["done"] and all(np.linalg.norm(np.subtract(o["centre"][:2], b["centre"][:2])) > 0.03 for b in before if b["done"])]
    upright = bool(placed) and abs(placed[0]["size"][2] - old["size"][2]) < 0.015
    summary = dict(left_old_spot=gone, in_place_zone=bool(placed), same_height=upright, places=[o["centre"] for o in placed],
                   message="object moved to the place zone" + ("" if upright else ", but it is not standing as before"))
    if not (gone and placed):
        e = StageFailed("object is still at its old spot" if not gone else "object left its spot but is not in the place zone")
        e.info = dict(summary=summary); raise e
    return dict(summary=summary)


def go(run, first, last, target=None, box=None, frame=None, seed=0):
    """Run stages first..last. Returns True when all of them worked."""
    todo = STAGES[STAGES.index(first): STAGES.index(last) + 1]
    server = lambda stage, **p: run.do(stage, lambda out: ask_server(stage, run.dir, out.name, p))
    try:
        for stage in todo:
            if stage == "capture": run.do(stage, lambda out: capture(out, frame))
            elif stage == "detect":
                if box: continue                                 # the user already said where the object is
                if not server(stage)["to_do"]:
                    print("  nothing left to do"); return None
            elif stage == "segment": server(stage, target=target or 0, box=box)
            elif stage == "cloud": server(stage)
            elif stage == "grasps": server(stage, seed=seed)
            elif stage == "plan":
                if not (run.folder("cloud") / "target_hull.json").exists():
                    print("  no camera pose in this frame: stopping before planning"); break
                box_ = {}
                def work(out):
                    r, box_["r"] = plan(run, out, execute="execute" in todo)
                    return r
                run.do(stage, work)
                # planning and execution are one ROS action, so that the robot moves exactly along the plan that was made
                if "execute" in todo:
                    r = box_["r"]
                    def work(out):
                        (out / "result.json").write_text(json.dumps(dict(success=r["success"], message=r["message"]), indent=1))
                        if not r["success"]:
                            e = StageFailed(r["message"]); e.info = dict(seconds=round(r["execute_seconds"], 2)); raise e
                        return dict(summary=dict(message=r["message"]), seconds=round(r["execute_seconds"], 2))
                    run.do(stage="execute", work=work)
            elif stage == "execute": pass
            elif stage == "verify": run.do(stage, lambda out: verify(run, out))
        return True
    except StageFailed as e:
        return False
    finally:
        import report
        report.write(run.dir)


def new_run(name=""):
    RUNS.mkdir(parents=True, exist_ok=True)
    while (d := RUNS / (time.strftime("%Y%m%d_%H%M%S") + (f"_{name}" if name else ""))).exists():
        time.sleep(0.2)
    d.mkdir()
    tmp = RUNS / f".latest_{os.getpid()}"; tmp.unlink(missing_ok=True); tmp.symlink_to(d.name); tmp.replace(RUNS / "latest")
    print(f"run {d.name}")
    return Run(d)


def clear_table(name="", seed=0):
    """Pick and place until nothing is left or nothing works any more. Returns the runs that were made."""
    runs = []; skip = 0                                          # skip: objects that failed are left for later
    while True:
        run = new_run(name); t = time.time()
        ok = go(run, "capture", "verify", skip, seed=seed + len(runs))
        if ok is None: shutil.rmtree(run.dir); return runs
        runs.append((run, ok))
        if ok: skip = 0; print(f"  picked and placed in {time.time() - t:.1f} s"); continue
        skip += 1
        if "execute" in run.info["stages"] and not ros().recover():
            print("  the arm could not get home by itself: stopping"); return runs
        if skip >= run.info["stages"].get("detect", {}).get("summary", {}).get("to_do", 0): return runs


def main():
    p = argparse.ArgumentParser(prog="./so101")
    sub = p.add_subparsers(dest="command", required=True)
    r = sub.add_parser("run", help="look, pick one object, put it down")
    r.add_argument("--all", action="store_true", help="repeat until the table is clear")
    r.add_argument("--target", type=int, help="object number from 2_detect/boxes.png (default: the easiest)")
    r.add_argument("--until", choices=STAGES, default="verify", help="stop after this stage; 'plan' does not move the robot")
    r.add_argument("--frame", help="use a saved frame instead of the camera"); r.add_argument("--box", help="u0,v0,u1,v1 instead of detection")
    r.add_argument("--name", default=""); r.add_argument("--seed", type=int, default=0)
    s = sub.add_parser("step", help="repeat one stage of a run (later stages are cleared)")
    s.add_argument("stage", choices=STAGES[:6]); s.add_argument("--run", default="latest"); s.add_argument("--target", type=int); s.add_argument("--seed", type=int, default=0)
    t = sub.add_parser("trials", help="simulation only: random object positions, scored by the simulator's true positions")
    t.add_argument("scenes", type=int); t.add_argument("--seed", type=int, default=0)
    sub.add_parser("home", help="after a failure: open the hand (it lets go!) and drive the arm home")
    a = p.parse_args()
    if a.command == "trials":
        import trials
        return trials.main(a.scenes, a.seed)
    if a.command == "home":
        ok = ros().recover(); print("arm is home" if ok else "could not reach home"); return 0 if ok else 1
    if a.command == "step":
        run = Run((RUNS / a.run).resolve()); print("run", run.dir.name)
        target = a.target if a.target is not None else run.info["stages"].get("segment", {}).get("summary", {}).get("target", 0)
        box = run.info["stages"].get("segment", {}).get("summary", {}).get("box") if a.stage == "segment" and a.target is None else None
        return 0 if go(run, a.stage, a.stage, target=target, box=box, seed=a.seed) else 1
    box = [int(x) for x in a.box.split(",")] if a.box else None
    if not a.all:
        run = new_run(a.name); ok = go(run, "capture", a.until, a.target, box, a.frame, a.seed)
        print(f"report: outputs/runs/{run.dir.name}/report.html")
        return 0 if ok or ok is None else 1
    runs = clear_table(a.name, a.seed); good = sum(ok for _, ok in runs)
    print(f"finished: {good} placed, {len(runs) - good} failed attempts")
    return 0 if good == len(runs) else 1


if __name__ == "__main__":
    try:
        code = main()
    finally:
        if "_ros" in globals(): _ros.close()
    sys.stdout.flush(); os._exit(code)                          # skips ROS's own clean-up, which sometimes crashes at exit

"""How often does it really work? Shuffles the objects in Gazebo, clears the table, and scores with Gazebo's true positions.

The pipeline itself never sees the true positions. Results: outputs/trials/<time>_seed<seed>_<container>.json
"""
import json
import os
import re
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np

import __main__ as runner

HALF_HEIGHT = {"juice_box": 0.0475, "can": 0.040, "block": 0.0225}
ZONE = runner.CFG["place_zone"]


def true_pose(name):
    text = subprocess.run(["gz", "model", "-m", name, "-p"], capture_output=True, text=True, timeout=20).stdout
    rows = re.findall(r"\[(-?[\d.e-]+) (-?[\d.e-]+) (-?[\d.e-]+)\]", text)[-2:]
    return np.array(rows, float)                                  # [[x, y, z], [roll, pitch, yaw]]


class Recorder:
    """Follows the true object positions while the robot works, to tell when an object was lost."""
    def __init__(self):
        self.track = {n: [] for n in HALF_HEIGHT}
        self.gz = subprocess.Popen(["gz", "topic", "-e", "--json-output", "-t", "/world/cell/dynamic_pose/info"], stdout=subprocess.PIPE,
                                   stderr=subprocess.DEVNULL, text=True)
        threading.Thread(target=self.read, daemon=True).start()

    def read(self):
        for line in self.gz.stdout:
            try: poses = json.loads(line)["pose"]
            except (ValueError, KeyError): continue
            for p in poses:
                if p["name"] in self.track:
                    q = p["position"]; self.track[p["name"]].append((time.time(), q.get("x", 0), q.get("y", 0), q.get("z", 0)))

    def story(self, start, end):
        """What happened between two times: for each object that moved, its highest point and where it came down."""
        out = []
        for n, t in self.track.items():
            a = np.array([p for p in list(t) if start <= p[0] <= end])
            if len(a) < 5 or np.ptp(a[:, 1:], 0).max() < 0.003: continue
            up = a[:, 3] - a[0, 3]; k = int(up.argmax()); travelled = np.linalg.norm(a[k:, 1:3] - a[0, 1:3], axis=1)
            fall = np.diff(a[:, 3]).min() * 1e3
            out.append(f"{n}: lifted {up.max() * 1e3:.0f} mm, ended {np.linalg.norm(a[-1, 1:3] - a[0, 1:3]) * 1e3:.0f} mm away, biggest drop in one step {-fall:.0f} mm")
        return "; ".join(out) or "nothing moved"


def put(name, x, y, yaw):
    z = runner.CFG["table_top_z"] + HALF_HEIGHT[name] + 0.002
    q = f'name: "{name}", position: {{x: {x}, y: {y}, z: {z}}}, orientation: {{z: {np.sin(yaw / 2)}, w: {np.cos(yaw / 2)}}}'
    subprocess.run(["gz", "service", "-s", "/world/cell/set_pose", "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean",
                    "--timeout", "3000", "--req", q], check=True, capture_output=True)


def shuffle(rng):
    """Random places the arm can reach in principle: 17-29 cm from the first axis, at least 8 cm apart."""
    spots = []
    while len(spots) < len(HALF_HEIGHT):
        r, a = rng.uniform(0.17, 0.29), rng.uniform(-0.25, 1.0)
        p = np.array([0.039 + r * np.cos(a), r * np.sin(a)])
        if p[1] > -0.07 and all(np.linalg.norm(p - s) > 0.08 for s in spots): spots.append(p)
    for i, n in enumerate(HALF_HEIGHT): put(n, 0.5, 0.2 + 0.1 * i, 0)          # out of the way first, so they cannot collide
    for n, p in zip(HALF_HEIGHT, spots): put(n, *p, rng.uniform(0, np.pi))
    time.sleep(1.0)
    return {n: p.round(3).tolist() for n, p in zip(HALF_HEIGHT, spots)}


def main(scenes, seed):
    out = Path("/workspace/outputs/trials"); out.mkdir(parents=True, exist_ok=True)
    out = out / f"{time.strftime('%Y%m%d_%H%M%S')}_seed{seed}_{os.uname().nodename}.json"; rows = []; rec = Recorder()
    for k in range(scenes):
        rng = np.random.default_rng(1000 * seed + k); start = shuffle(rng)
        runs = runner.clear_table(f"trial{seed}-{k}", seed=k)
        for n in HALF_HEIGHT:
            (x, y, z), (roll, pitch, _) = true_pose(n)
            placed = ZONE["x"][0] <= x <= ZONE["x"][1] and ZONE["y"][0] <= y <= ZONE["y"][1]
            rows.append(dict(scene=k, object=n, start=start[n], end=[x, y, z], placed=bool(placed), upright=bool(abs(roll) < 0.2 and abs(pitch) < 0.2)))
            print(f"  TRUE  {n:10s} {'placed' if placed else 'NOT placed'}{'' if rows[-1]['upright'] else ', fell over'}", flush=True)
        for r, ok in runs:
            st = r.info["stages"]; bad = next((s for s, v in st.items() if not v["ok"]), None)
            t0 = time.mktime(time.strptime(r.dir.name[:15], "%Y%m%d_%H%M%S"))
            story = rec.story(t0, t0 + sum(v["seconds"] for v in st.values()) + 1.5)
            if not ok: print(f"  LOST  {r.dir.name}: {bad}: {st[bad]['error']} | {story}", flush=True)
            rows.append(dict(scene=k, run=r.dir.name, ok=ok, failed_stage=bad, story=story, error=st[bad]["error"] if bad else None, seconds={s: v["seconds"] for s, v in st.items()}))
        out.write_text(json.dumps(rows, indent=1))
    rec.gz.kill()
    obj = [r for r in rows if "object" in r]; att = [r for r in rows if "run" in r]
    print(f"TOTAL {sum(o['placed'] for o in obj)} of {len(obj)} objects placed, {sum(o['placed'] and o['upright'] for o in obj)} of them upright; {len(att)} attempts")
    return 0

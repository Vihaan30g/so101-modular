"""GPU server: loads SAM 2.1 and GraspGen-X once, then runs one stage per request.

  POST /stage  {"stage": "segment", "run": "/workspace/outputs/runs/<id>", "folder": "3_segment", "params": {...}}
  GET  /health
Images and clouds are not sent over the network; both containers see the same outputs folder. Only Python's standard
library is used, so the ROS side needs no extra packages.
"""
import json
import logging
import threading
import time
import traceback
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np
import torch
import yaml

import stages

torch.set_grad_enabled(False)
torch.cuda.set_per_process_memory_fraction(0.6)      # leaves room for Gazebo, RViz and the desktop: fail here, not there
torch.set_num_threads(4)


class Models:
    def __init__(self):
        from segment import Segmenter
        self.sam = Segmenter("tiny")
        self.graspgen = stages.sg.load_model()
        logging.getLogger().setLevel(logging.WARNING)
        for n in list(logging.root.manager.loggerDict):
            logging.getLogger(n).setLevel(logging.WARNING)
        self.sam(np.zeros((720, 1280, 3), np.uint8), box=[500, 300, 700, 500])           # the first call is slow: do it now
        stages.sg.generate(np.random.default_rng(0).normal(size=(2000, 3)) * 0.02, self.graspgen)


class Handler(BaseHTTPRequestHandler):
    def reply(self, code, body):
        data = json.dumps(body).encode()
        self.send_response(code); self.send_header("Content-Type", "application/json"); self.send_header("Content-Length", str(len(data)))
        self.end_headers(); self.wfile.write(data)

    def do_GET(self):
        self.reply(200 if self.path == "/health" else 404, dict(ok=self.path == "/health", stages=list(stages.STAGES)))

    def do_POST(self):
        try:
            q = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
            run = Path(q["run"]); out = run / q["folder"]; out.mkdir(exist_ok=True)
            cfg = yaml.safe_load(Path("/workspace/pipeline/config.yaml").read_text())     # edits apply without a restart
            with gpu:                                                                     # one job on the GPU at a time
                torch.cuda.reset_peak_memory_stats(); t = time.time()
                summary = stages.STAGES[q["stage"]](run, out, cfg, models, **q.get("params", {}))
                info = dict(ok=True, seconds=round(time.time() - t, 3), gpu_peak_mib=round(torch.cuda.max_memory_allocated() / 2**20), summary=summary)
            print(f"[{q['stage']}] {info['seconds']} s {summary}", flush=True)
            self.reply(200, info)
        except Exception as e:
            traceback.print_exc()
            self.reply(500, dict(ok=False, error=f"{type(e).__name__}: {e}"))

    def log_message(self, *_):
        pass


if __name__ == "__main__":
    t = time.time(); models = Models(); gpu = threading.Lock()
    print(f"[server] models ready in {time.time() - t:.1f} s, {torch.cuda.memory_reserved() / 2**20:.0f} MiB reserved on the GPU", flush=True)
    ThreadingHTTPServer(("0.0.0.0", 8000), Handler).serve_forever()

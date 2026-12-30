"""One page per run, report.html: what every stage saw, decided and how long it took. Plain HTML, opens without a server."""
import html
import json
from pathlib import Path

PICTURES = {"capture": ["rgb.png", "depth.png"], "detect": ["boxes.png"], "segment": ["mask_overlay.png"],
            "grasps": ["view_front.png", "view_left.png", "view_right.png"], "verify": ["boxes.png"]}
TEXTS = {"plan": "mtc.txt"}
CSS = """body{font:15px/1.5 system-ui,sans-serif;max-width:1100px;margin:2em auto;padding:0 1em;color:#222}
h2{margin:1.6em 0 .3em;border-top:1px solid #ddd;padding-top:.8em}.ok{color:#187a32}.bad{color:#b3261e}img{max-width:49%;border:1px solid #ddd}
td,th{padding:.15em .9em .15em 0;text-align:left;vertical-align:top}pre{background:#f6f6f6;padding:.8em;overflow-x:auto;font-size:13px}"""


def write(run):
    run = Path(run); info = json.loads((run / "run.json").read_text()); e = lambda x: html.escape(str(x))
    rows, parts = "", ""
    for name, s in info["stages"].items():
        state = '<span class="ok">ok</span>' if s["ok"] else f'<span class="bad">failed: {e(s["error"])}</span>'
        rows += f'<tr><td><a href="#{name}">{name}</a></td><td>{s["seconds"]:.2f} s</td><td>{s.get("gpu_peak_mib", "")}</td><td>{state}</td></tr>'
        folder = next(iter(run.glob(f"?_{name}")), None)
        if not folder: continue
        table = "".join(f"<tr><th>{e(k)}</th><td>{e(json.dumps(v) if isinstance(v, (dict, list)) else v)}</td></tr>" for k, v in s.get("summary", {}).items())
        parts += f'<h2 id="{name}">{folder.name.replace("_", " ")} {state}</h2><table>{table}</table>'
        parts += "".join(f'<img src="{folder.name}/{p}"> ' for p in PICTURES.get(name, []) if (folder / p).exists())
        if name in TEXTS and (folder / TEXTS[name]).exists(): parts += f"<pre>{e((folder / TEXTS[name]).read_text())}</pre>"
        parts += "<p>Files: " + ", ".join(f'<a href="{folder.name}/{f.name}">{f.name}</a>' for f in sorted(folder.iterdir())) + "</p>"
    total = sum(s["seconds"] for s in info["stages"].values())
    (run / "report.html").write_text(f"<!doctype html><meta charset=utf-8><title>{e(info['id'])}</title><style>{CSS}</style><h1>Run {e(info['id'])}</h1>"
        f"<table><tr><th>stage</th><th>time</th><th>GPU peak, MiB</th><th>result</th></tr>{rows}<tr><th>total</th><th>{total:.1f} s</th></tr></table>{parts}")

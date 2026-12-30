"""Step through the grasps of one result folder:  python viewer.py /workspace/outputs/<run>   -> http://localhost:8080

Colours: gripper red (low score) to green (high score); grey = rejected. Data is in the camera optical frame.
The first browser that connects also makes the viewer save screenshots into the result folder.
"""
import sys, threading, time
from pathlib import Path

import numpy as np
import open3d as o3d
import trimesh
import viser
import viser.transforms as vtf
from PIL import Image

import so101_grasps as sg

run = Path(sys.argv[1])
c, g = np.load(run / "clouds.npz"), np.load(run / "grasps.npz")
T, score, status, width = g["T_cam_grasp"], g["score"], g["status"], g["width"]
ok = np.flatnonzero(status == sg.OK)
bad = np.flatnonzero(status != sg.OK)
mesh = trimesh.load(sg.ASSETS / "x_grippers/so101/coll_mesh.obj", force="mesh")
small = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(mesh.vertices), o3d.utility.Vector3iVector(mesh.faces))
small = small.simplify_quadric_decimation(8000)          # lighter for the browser; checks use the full mesh
V, F = np.asarray(small.vertices, np.float32), np.asarray(small.triangles, np.uint32)
lo, hi = (score[ok].min(), score[ok].max()) if len(ok) else (0, 1)


def colour(i):
    if status[i] != sg.OK:
        return (150, 150, 150)
    t = float((score[i] - lo) / max(hi - lo, 1e-6))
    return (int(230 * min(1, 2 - 2 * t)), int(200 * min(1, 2 * t)), 40)


srv = viser.ViserServer(host="0.0.0.0", port=8080)
srv.gui.configure_theme(control_width="large")
up = c["table"][:3]
srv.scene.set_up_direction(tuple(up))
centre = c["object"].mean(0)
eye = centre * 0.62 + 0.10 * up                          # near the real camera's line of sight
srv.initial_camera.position, srv.initial_camera.look_at = tuple(eye), tuple(centre)

tint = (0.55 * c["object_rgb"] + 0.45 * np.array([255, 0, 200])).astype(np.uint8)
srv.scene.add_point_cloud("/scene", c["scene"].astype(np.float32), c["scene_rgb"], point_size=0.0015)
h_obj = srv.scene.add_point_cloud("/object", c["object"].astype(np.float32), tint, point_size=0.0018)
h_raw = srv.scene.add_point_cloud("/object_raw", c["object_raw"].astype(np.float32),
                                  np.tile(np.uint8([255, 140, 0]), (len(c["object_raw"]), 1)), point_size=0.0018, visible=False)

with srv.gui.add_folder("Grasps"):
    mode = srv.gui.add_dropdown("Show", ("One at a time", "Top 5", "Top 20 (outlines)"), initial_value="One at a time")
    rank = srv.gui.add_slider("Rank", min=1, max=max(len(ok), 2), step=1, initial_value=1)
    prev, nxt = srv.gui.add_button("Previous"), srv.gui.add_button("Next")
    rejected = srv.gui.add_checkbox("Look at rejected ones instead", False)
    info = srv.gui.add_markdown("")
with srv.gui.add_folder("Clouds"):
    show_raw = srv.gui.add_checkbox("Object before cleaning (orange)", False)
    show_clean = srv.gui.add_checkbox("Object after cleaning (pink)", True)

handles = []


def outline(i, name):
    x0, x1, zb, zt = sg.FIXED_FACE_X, 0.028, 0.10, 0.151
    P = np.array([[x0, 0, zt], [x0, 0, zb], [x0, 0, zb], [x1, 0, zb], [x1, 0, zb], [x1, 0, zt], [0, 0, zb], [0, 0, 0.05]])
    P = (P @ T[i, :3, :3].T + T[i, :3, 3]).reshape(-1, 2, 3).astype(np.float32)
    return srv.scene.add_line_segments(name, P, colors=colour(i), line_width=3)


def draw(_=None):
    while handles:
        handles.pop().remove()
    pool = bad if rejected.value else ok
    if not len(pool):
        info.content = "**No grasps here.**"
        return
    n = min(int(rank.value), len(pool)) - 1
    ids = [pool[n]] if mode.value == "One at a time" else pool[:5] if mode.value == "Top 5" else pool[:20]
    for i in ids:
        if mode.value.startswith("Top 20"):
            handles.append(outline(i, f"/grasps/{i}")); continue
        handles.append(srv.scene.add_mesh_simple(f"/grasps/{i}", V, F, color=colour(i), opacity=0.85,
                                                 wxyz=vtf.SO3.from_matrix(T[i, :3, :3]).wxyz, position=T[i, :3, 3]))
    i = pool[n]
    p, r = T[i, :3, 3] * 1000, np.degrees(vtf.SO3.from_matrix(T[i, :3, :3]).as_rpy_radians())
    w = "unknown" if np.isnan(width[i]) else f"{width[i] * 1000:.0f} mm"
    tilt = np.degrees(np.arccos(np.clip(-T[i, :3, 2] @ up, -1, 1)))
    info.content = (f"**{'Rejected: ' + str(status[i]) if rejected.value else 'Usable'} {n + 1} of {len(pool)}**\n\n"
                    f"- score **{score[i]:.2f}** ({g['source'][i]})\n- object width {w}\n- {tilt:.0f} deg from straight down\n"
                    f"- position mm [{p[0]:.0f}, {p[1]:.0f}, {p[2]:.0f}]\n- roll, pitch, yaw deg [{r[0]:.0f}, {r[1]:.0f}, {r[2]:.0f}]")


def step(d):
    pool = bad if rejected.value else ok
    rank.value = int(np.clip(rank.value + d, 1, min(rank.max, max(len(pool), 1))))
    draw()


prev.on_click(lambda _: step(-1))
nxt.on_click(lambda _: step(1))
for w_ in (mode, rank, rejected):
    w_.on_update(draw)


@show_raw.on_update
def _(_e): h_raw.visible = show_raw.value


@show_clean.on_update
def _(_e): h_obj.visible = show_clean.value


def look(pos):
    z = centre - pos; z /= np.linalg.norm(z)
    x = np.cross(z, up); x /= np.linalg.norm(x)
    return vtf.SO3.from_matrix(np.stack([x, np.cross(z, x), z], 1)).wxyz


saved = threading.Event()


@srv.on_client_connect
def _(client):
    if saved.is_set():
        return
    saved.set()

    def shoot():
        time.sleep(3)
        side = np.cross(up, centre); side /= np.linalg.norm(side)
        back = -centre / np.linalg.norm(centre)
        views = {"front": centre + 0.36 * back + 0.10 * up, "left": centre + 0.32 * side + 0.12 * back + 0.10 * up,
                 "right": centre - 0.32 * side + 0.12 * back + 0.10 * up}
        try:
            for name, pos in views.items():
                im = client.get_render(720, 960, wxyz=look(pos), position=pos, fov=0.9)
                Image.fromarray(im[..., :3]).save(run / f"view_{name}.png")
            print("[viewer] screenshots saved in", run, flush=True)
        except Exception as e:
            saved.clear(); print("[viewer] screenshots failed:", e, flush=True)
    threading.Thread(target=shoot, daemon=True).start()


draw()
print(f"[viewer] {len(ok)} usable, {len(bad)} rejected. Open http://localhost:8080  (Ctrl+C to stop)", flush=True)
while True:
    time.sleep(1)

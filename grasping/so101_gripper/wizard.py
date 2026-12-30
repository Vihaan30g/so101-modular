"""Run the GraspGen-X gripper wizard with the SO101 values already filled in.

The upstream guess assumes two moving fingers, which is wrong here. The sliders stay editable.
Afterwards run finalize.py: the wizard does not write the collision mesh.
"""
import argparse, sys
from pathlib import Path

sys.path.insert(0, "/opt/GraspGenX/scripts")
import gripper_config_wizard as w

HERE = Path(__file__).resolve().parent
SLIDERS = {  # metres, in grasp_frame
    "extent_x": 0.060, "extent_y": 0.015, "extent_z": 0.036, "offset_x": 0.0, "offset_y": 0.0, "offset_z": 0.130,
    "extent2_x": 0.036, "extent2_y": 0.015, "extent2_z": 0.036, "offset2_x": 0.0, "offset2_y": 0.0, "offset2_z": 0.130,
}

p = argparse.ArgumentParser()
p.add_argument("--out", default=str(HERE / "assets/x_grippers"))
p.add_argument("--port", type=int, default=8080)
a = p.parse_args()

vis = w.create_visualizer(port=a.port)
add_slider, add_checkbox, add_dropdown = vis.gui.add_slider, vis.gui.add_checkbox, vis.gui.add_dropdown


def slider(label, *args, **kw):
    kw["initial_value"] = SLIDERS.get(label, kw.get("initial_value"))
    return add_slider(label, *args, **kw)


def checkbox(label, initial_value, **kw):
    return add_checkbox(label, False if label == "Symmetric" else initial_value, **kw)


def dropdown(label, options, initial_value=None, **kw):
    return add_dropdown(label, options, initial_value="revolute_2f" if label == "Gripper Type" else initial_value, **kw)


vis.gui.add_slider, vis.gui.add_checkbox, vis.gui.add_dropdown = slider, checkbox, dropdown
w.ConfigWizard._draw_reference_grippers = lambda self, mode="open": None   # hide the example grippers

urdf = str(HERE / "source/gripper.urdf")
wizard = w.ConfigWizard(vis, w.load_urdf(urdf), urdf, "so101", a.port, output_root=a.out)
print("WIZARD READY", flush=True)
wizard.start()
while True:
    w.time.sleep(1)

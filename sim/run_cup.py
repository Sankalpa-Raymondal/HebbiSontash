"""Run RUA's MuJoCo plant with our cup scene instead of the empty floor."""
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "vendor/rua/examples/mujoco_sim"))

import run  # noqa: E402  (RUA's plant entrypoint)
from settings import MujocoSettings  # noqa: E402


class CupSettings(MujocoSettings):
    environment: Path = HERE / "environment_cup.xml"


run.MujocoSettings = CupSettings

# --view opens MuJoCo's 3D window (macOS: must run under mjpython).
VIEW = "--view" in sys.argv
if VIEW:
    sys.argv.remove("--view")

# Write the cup's position to <socket-dir>/cup.json ~5x/s so scripts can verify the pick.
_serve_plants = run.serve_plants


def _serve_plants_tracking_cup(model, data, arms, socket_directory, after_step=None):
    import json

    body = model.body("cup").id
    viewer = None
    if VIEW:
        import mujoco.viewer

        viewer = mujoco.viewer.launch_passive(model, data)
        viewer.cam.azimuth, viewer.cam.elevation, viewer.cam.distance = 135, -25, 0.8
        viewer.cam.lookat[:] = [0.15, 0.0, 0.05]
    out = Path(socket_directory) / "cup.json"
    steps = 0

    def step():
        nonlocal steps
        steps += 1
        if steps % 40 == 0:
            out.write_text(json.dumps({"cup_xyz": [round(float(v), 4) for v in data.xpos[body]]}))
        if viewer is not None and steps % 7 == 0:  # ~30 fps at 5 ms physics steps
            viewer.sync()
        if after_step:
            after_step()

    return _serve_plants(model, data, arms, socket_directory, after_step=step)


run.serve_plants = _serve_plants_tracking_cup
if __name__ == "__main__":
    run.command_line()

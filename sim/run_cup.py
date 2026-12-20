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
# RECORD_VIDEO=path.mp4 renders the overview camera to a video (~30 fps).
import os  # noqa: E402

RECORD = os.environ.get("RECORD_VIDEO")
if VIEW:
    sys.argv.remove("--view")

# Write the cup's position to <socket-dir>/cup.json ~5x/s so scripts can verify the pick.
_serve_plants = run.serve_plants


def _serve_plants_tracking_cup(model, data, arms, socket_directory, after_step=None):
    import json

    body = model.body("cup").id
    viewer = None
    recorder = None
    if RECORD:
        import subprocess

        import mujoco

        width, height = 960, 720
        renderer = mujoco.Renderer(model, height, width)
        cam = mujoco.MjvCamera()
        cam.azimuth, cam.elevation, cam.distance = 140, -28, 0.75
        cam.lookat[:] = [0.15, 0.0, 0.04]
        # Fragmented MP4 stays playable even if the plant is killed mid-recording.
        ffmpeg = subprocess.Popen(
            ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
             "-s", f"{width}x{height}", "-r", "30", "-i", "-", "-c:v", "libx264",
             "-pix_fmt", "yuv420p", "-movflags", "frag_keyframe+empty_moov", RECORD],
            stdin=subprocess.PIPE,
        )

        def recorder():
            renderer.update_scene(data, camera=cam)
            ffmpeg.stdin.write(renderer.render().tobytes())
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
            state = {"cup_xyz": [round(float(v), 4) for v in data.xpos[body]]}
            # Jaw geometry in world frame, so scripts can center the jaw gap on the cup.
            for g in range(model.ngeom):
                b = model.body(model.geom_bodyid[g]).name
                if "jaw" in b or "gripper" in b:
                    name = model.geom(g).name or f"{b}#{g}"
                    state.setdefault("jaw_geoms", {})[name] = {
                        "body": b,
                        "xyz": [round(float(v), 4) for v in data.geom_xpos[g]],
                        "size": [round(float(v), 4) for v in model.geom_size[g]],
                        "type": int(model.geom_type[g]),
                        "collides": bool(model.geom_contype[g] or model.geom_conaffinity[g]),
                    }
            out.write_text(json.dumps(state))
        if recorder is not None and steps % 7 == 0:
            recorder()
        if viewer is not None and steps % 7 == 0:  # ~30 fps at 5 ms physics steps
            viewer.sync()
        if after_step:
            after_step()

    return _serve_plants(model, data, arms, socket_directory, after_step=step)


run.serve_plants = _serve_plants_tracking_cup
if __name__ == "__main__":
    run.command_line()

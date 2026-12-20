"""Run RUA's MuJoCo plant with our cup scene instead of the empty floor."""
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "vendor/rua/examples/mujoco_sim"))

import run  # noqa: E402  (RUA's plant entrypoint)
from settings import MujocoSettings  # noqa: E402


import os  # noqa: E402

SCENE = os.environ.get("SCENE", "cup")  # cup | throw


class CupSettings(MujocoSettings):
    environment: Path = HERE / f"environment_{SCENE}.xml"


run.MujocoSettings = CupSettings
sys.path.insert(0, str(HERE))
import stock_jaws  # noqa: E402,F401  stock rigid jaws only (no soft gripper)

# --view opens MuJoCo's 3D window (macOS: must run under mjpython).
VIEW = "--view" in sys.argv
# RECORD_VIDEO=path.mp4 renders the overview camera to a video (~30 fps).

RECORD = os.environ.get("RECORD_VIDEO")
if VIEW:
    sys.argv.remove("--view")

# Write the cup's position to <socket-dir>/cup.json ~5x/s so scripts can verify the pick.
_serve_plants = run.serve_plants


def _serve_plants_tracking_cup(model, data, arms, socket_directory, after_step=None):
    import json

    body = model.body("cup").id
    import mujoco as _mj
    for _i in range(model.ngeom):
        _b = _mj.mj_id2name(model, _mj.mjtObj.mjOBJ_BODY, model.geom_bodyid[_i]) or ""
        _n = _mj.mj_id2name(model, _mj.mjtObj.mjOBJ_GEOM, _i) or ""
        if "jaw" in _b or "gripper" in _b or _n in ("cup_wall0", "cup_base", "floor"):
            print("GEOMFLAGS", _i, _n, _b, model.geom_contype[_i], model.geom_conaffinity[_i], model.geom_priority[_i], flush=True)
    viewer = None
    recorder = None
    if RECORD:
        import subprocess

        import mujoco

        width, height = 960, 720
        renderer = mujoco.Renderer(model, height, width)
        cam = mujoco.MjvCamera()
        if SCENE == "throw":  # wider shot: overhead wind-up through to the landing zone
            cam.azimuth, cam.elevation, cam.distance = 120, -18, 1.25
            cam.lookat[:] = [0.17, -0.03, 0.17]
        else:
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
    traj = (Path(socket_directory) / "cup_traj.jsonl").open("w", buffering=1)
    gripper_body = model.body("arm_gripper_link").id
    snap_req = Path(socket_directory) / "snap.req"
    snap_out = Path(socket_directory) / "wrist.jpg"
    snap_renderer = None
    steps = 0

    def step():
        nonlocal steps, snap_renderer
        steps += 1
        if steps % 20 == 0 and snap_req.exists():
            import io

            import mujoco
            from PIL import Image

            if snap_renderer is None:
                snap_renderer = mujoco.Renderer(model, 480, 640)
            which = snap_req.read_text().strip() or "wrist"
            if which == "side":  # close-up of the cup and fingers from the robot's right
                side = mujoco.MjvCamera()
                side.azimuth, side.elevation, side.distance = -90, -15, 0.32
                side.lookat[:] = [0.20, 0.03, 0.06]
                snap_renderer.update_scene(data, camera=side)
            else:
                snap_renderer.update_scene(data, camera="arm_wrist")
            buf = io.BytesIO()
            Image.fromarray(snap_renderer.render()).save(buf, format="JPEG", quality=90)
            tmp = snap_out.with_suffix(".tmp")
            tmp.write_bytes(buf.getvalue())
            tmp.replace(snap_out)
            snap_req.unlink(missing_ok=True)
        if steps % 4 == 0:
            traj.write(json.dumps({
                "t": round(float(data.time), 3),
                "cup": [round(float(v), 4) for v in data.xipos[body]],
                "grip_pos": [round(float(v), 5) for v in data.xpos[gripper_body]],
                "grip_mat": [round(float(v), 5) for v in data.xmat[gripper_body]],
                "cup_contacts": [[model.body(model.geom_bodyid[c.geom1]).name, model.body(model.geom_bodyid[c.geom2]).name,
                                  round(float(c.dist), 4)] for c in data.contact[:data.ncon]
                                 if body in (model.geom_bodyid[c.geom1], model.geom_bodyid[c.geom2])
                                 and 0 not in (model.geom_bodyid[c.geom1], model.geom_bodyid[c.geom2])],
            }) + "\n")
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
                    if model.geom_type[g] == 7:  # mesh: world-frame vertex extents + lowest 10 verts (fingertip)
                        import numpy as _np
                        mid = model.geom_dataid[g]; a = model.mesh_vertadr[mid]; n = model.mesh_vertnum[mid]
                        v = model.mesh_vert[a:a + n] @ data.geom_xmat[g].reshape(3, 3).T + data.geom_xpos[g]
                        tip = v[_np.argsort(v[:, 2])[:10]]
                        state["jaw_geoms"][name].update(min=v.min(0).round(4).tolist(), max=v.max(0).round(4).tolist(),
                                                        tip=tip.mean(0).round(4).tolist())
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

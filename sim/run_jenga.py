"""RUA's MuJoCo plant with two arms and the Jenga tower (sim/environment_jenga.xml).

Writes <socket-dir>/blocks.json ~10x/s: every block's position + yaw, so scripts can check
which block moved and whether the tower is still standing. --view opens the 3D window,
RECORD_VIDEO=path.mp4 records a fixed camera.
"""
import json
import math
import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "vendor/rua/examples/mujoco_sim"))

import run  # noqa: E402
from settings import MujocoSettings  # noqa: E402


class JengaSettings(MujocoSettings):
    environment: Path = HERE / "environment_jenga.xml"


run.MujocoSettings = JengaSettings
VIEW = "--view" in sys.argv
if VIEW:
    sys.argv.remove("--view")
RECORD = os.environ.get("RECORD_VIDEO")
_serve_plants = run.serve_plants


def _serve(model, data, arms, socket_directory, after_step=None):
    import mujoco

    # The arm model brings iterations=10. Enough for a perfect tower, but a tower with realistic
    # +-0.3 mm thickness variation (levels rest on their thickest block) collapses at spawn.
    # sim/tower_test.py: 10 -> collapse, 30/50 -> stands (~5 mm settle). See JOURNAL #12.
    model.opt.iterations = 50
    model.opt.noslip_iterations = 10  # stops slow contact creep (tower_test: 0.27 -> 0.13 mm / 5 s)
    blocks = {model.body(b).name: b for b in range(model.nbody) if model.body(b).name.startswith("jb_")}
    out = Path(socket_directory) / "blocks.json"
    viewer = recorder = None
    if RECORD:
        import subprocess
        w, h = 960, 720
        renderer = mujoco.Renderer(model, h, w)
        cam = mujoco.MjvCamera()
        cam.azimuth, cam.elevation, cam.distance = -70, -15, 0.8
        cam.lookat[:] = [0.0, 0.0, 0.07]
        ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
                               "-s", f"{w}x{h}", "-r", "30", "-i", "-", "-c:v", "libx264", "-pix_fmt",
                               "yuv420p", "-movflags", "frag_keyframe+empty_moov", RECORD], stdin=subprocess.PIPE)

        def recorder():
            renderer.update_scene(data, camera=cam)
            ff.stdin.write(renderer.render().tobytes())
    if VIEW:
        import mujoco.viewer
        viewer = mujoco.viewer.launch_passive(model, data)
        viewer.cam.azimuth, viewer.cam.elevation, viewer.cam.distance = 60, -22, 0.85
        viewer.cam.lookat[:] = [0.0, 0.0, 0.07]
    # Fingertip points (body frame) for every arm: mean of the mesh vertices within 1 cm of the tip.
    tips = {}
    import numpy as np
    for g in range(model.ngeom):
        b = model.geom_bodyid[g]; bn = model.body(b).name
        if model.geom_type[g] != 7 or not model.geom_contype[g] or not ("gripper_link" in bn or "moving_jaw" in bn):
            continue
        mid = model.geom_dataid[g]; a = model.mesh_vertadr[mid]; n = model.mesh_vertnum[mid]
        R = np.zeros(9); mujoco.mju_quat2Mat(R, model.geom_quat[g])
        v = model.mesh_vert[a:a + n] @ R.reshape(3, 3).T + model.geom_pos[g]
        if v[:, 2].min() > -0.07:
            continue  # not a finger
        key = bn.split("_")[0] + ("_fixed" if "gripper_link" in bn else "_moving")
        tips[key] = (b, v[v[:, 2] < v[:, 2].min() + 0.01].mean(0))
    print("finger tips:", {k: v[1].round(4).tolist() for k, v in tips.items()}, flush=True)
    steps = 0
    snap_req = Path(socket_directory) / "snap.req"
    # reset.req: put every block back on the tower (no server restart). Optional content "mu=0.3"
    # also changes the wood friction live, so friction sweeps need no regeneration either.
    reset_req = Path(socket_directory) / "reset.req"
    block_geoms = [g for g in range(model.ngeom) if model.body(model.geom_bodyid[g]).name.startswith("jb_")]
    block_qadr = [(model.jnt_qposadr[model.body_jntadr[b]], model.jnt_dofadr[model.body_jntadr[b]]) for b in blocks.values()]
    snap_renderer = None

    def step():
        nonlocal steps, snap_renderer
        steps += 1
        if steps % 20 == 0 and reset_req.exists():
            txt = reset_req.read_text()
            for q, v in block_qadr:
                data.qpos[q:q + 7] = model.qpos0[q:q + 7]
                data.qvel[v:v + 6] = 0
            if "mu=" in txt:
                mu = float(txt.split("mu=")[1].split()[0])
                for g in block_geoms:
                    model.geom_friction[g, 0] = mu
            print("tower reset", txt.strip(), flush=True)
            reset_req.unlink(missing_ok=True)
        if steps % 20 == 0 and snap_req.exists():  # "az el dist lx ly lz out.jpg"
            from PIL import Image
            parts = snap_req.read_text().split()
            if snap_renderer is None:
                snap_renderer = mujoco.Renderer(model, 600, 800)
            c = mujoco.MjvCamera()
            c.azimuth, c.elevation, c.distance = map(float, parts[:3])
            c.lookat[:] = list(map(float, parts[3:6]))
            snap_renderer.update_scene(data, camera=c)
            Image.fromarray(snap_renderer.render()).save(parts[6], quality=88)
            snap_req.unlink(missing_ok=True)
        if steps % 20 == 0:
            state = {"t": round(float(data.time), 3), "blocks": {}}
            for name, b in blocks.items():
                q = data.xquat[b]
                yaw = math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
                state["blocks"][name] = [*(round(float(v), 4) for v in data.xpos[b]), round(yaw, 3)]
            state["tips"] = {k: (data.xpos[b] + data.xmat[b].reshape(3, 3) @ p).round(4).tolist()
                             for k, (b, p) in tips.items()}
            tmp = out.with_suffix(".tmp")
            tmp.write_text(json.dumps(state))
            tmp.replace(out)
        if recorder is not None and steps % 7 == 0:
            recorder()
        if viewer is not None and steps % 7 == 0:
            viewer.sync()
        if after_step:
            after_step()

    return _serve_plants(model, data, arms, socket_directory, after_step=step)


run.serve_plants = _serve
if __name__ == "__main__":
    run.command_line()

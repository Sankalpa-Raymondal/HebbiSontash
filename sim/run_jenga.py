"""RUA's MuJoCo plant with two arms and the Jenga tower (sim/environment_jenga.xml).

Writes <socket-dir>/blocks.json ~10x/s: every block's position + yaw + long-axis slope, so scripts can check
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

import stock_jaws  # noqa: E402,F401  stock rigid jaws only; soft-gripper geoms deleted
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
        if not (model.geom(g).name or "").endswith(("stock_fixed_jaw", "stock_moving_jaw")):
            continue
        mid = model.geom_dataid[g]; a = model.mesh_vertadr[mid]; n = model.mesh_vertnum[mid]
        R = np.zeros(9); mujoco.mju_quat2Mat(R, model.geom_quat[g])
        v = model.mesh_vert[a:a + n] @ R.reshape(3, 3).T + model.geom_pos[g]
        if v[:, 2].min() > -0.07:
            continue  # not a finger
        key = bn.split("_")[0] + ("_fixed" if "gripper_link" in bn else "_moving")
        tips[key] = (b, v[v[:, 2] < v[:, 2].min() + 0.01].mean(0))
    print("finger tips:", {k: v[1].round(4).tolist() for k, v in tips.items()}, flush=True)

    # PINCH POINT: where the moving jaw actually meets the fixed finger. (Legacy from the soft-gripper
    # era, JOURNAL #18/#20; unused now: grips use the jaw inner faces below.) Per arm: fixed-finger geom + moving-finger
    # geom (the moving-jaw mesh reaching furthest from its body origin). Whenever the jaws touch (gripper
    # closed in air) we store the contact point in the fixed finger's body frame; it's then published every
    # frame as tips["<arm>_pinch"].
    fingers = {}
    for g in range(model.ngeom):
        b = model.geom_bodyid[g]; bn = model.body(b).name
        if model.geom_type[g] != 7 or not model.geom_contype[g]:
            continue
        arm = bn.split("_")[0]
        mid = model.geom_dataid[g]; a = model.mesh_vertadr[mid]; n = model.mesh_vertnum[mid]
        R = np.zeros(9); mujoco.mju_quat2Mat(R, model.geom_quat[g])
        reach = np.linalg.norm(model.mesh_vert[a:a + n] @ R.reshape(3, 3).T + model.geom_pos[g], axis=1).max()
        if "moving_jaw" in bn and reach > fingers.get((arm, "moving"), (None, 0))[1]:
            fingers[(arm, "moving")] = (g, reach)
        if "gripper_link" in bn and (arm + "_fixed") in tips and tips[arm + "_fixed"][0] == b and reach > fingers.get((arm, "fixed"), (None, 0))[1]:
            fingers[(arm, "fixed")] = (g, reach)
    # JAW INNER SURFACES (stock jaws): per arm, the fixed jaw's inner face at its tip (constant in the
    # gripper frame) and the moving jaw's inner face at its tip (computed every frame). Jaws close along
    # the gripper's local x; the moving jaw hinges on +x, so fixed inner = max x, moving inner = min x,
    # both over the last 2 cm of the jaw. Published as tips[<arm>_fixed_inner / _moving_inner] and
    # state["jaw_gap_tip"][arm] (mm-accurate gap between the jaw tips).
    jaw_inner = {}
    for g in range(model.ngeom):
        nm = model.geom(g).name or ""
        if not nm.endswith(("stock_fixed_jaw", "stock_moving_jaw")):
            continue
        b = model.geom_bodyid[g]; arm = model.body(b).name.split("_")[0]
        mid = model.geom_dataid[g]; a = model.mesh_vertadr[mid]; n = model.mesh_vertnum[mid]
        R = np.zeros(9); mujoco.mju_quat2Mat(R, model.geom_quat[g])
        v = model.mesh_vert[a:a + n] @ R.reshape(3, 3).T + model.geom_pos[g]  # in its body frame
        jaw_inner[(arm, "fixed" if nm.endswith("fixed_jaw") else "moving")] = (b, v)
    fixed_inner_local = {}
    for (arm, kind), (b, v) in jaw_inner.items():
        if kind == "fixed":
            t = v[v[:, 2] < v[:, 2].min() + 0.02]
            fixed_inner_local[arm] = (b, np.array([t[:, 0].max(), t[:, 1].mean(), t[:, 2].mean()]))
            tips[arm + "_fixed_inner"] = fixed_inner_local[arm]
    print("jaw inner faces (gripper frame):", {k: v[1].round(4).tolist() for k, v in fixed_inner_local.items()}, flush=True)
    pinch_local, best_gap = {}, {}
    fromto = np.zeros(6)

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
        if steps % 20 == 0 and snap_req.exists():  # "az el dist lx ly lz out.jpg" or "cam <name> out.jpg"
            from PIL import Image
            parts = snap_req.read_text().split()
            if snap_renderer is None:
                snap_renderer = mujoco.Renderer(model, 600, 800)
            if parts[0] == "cam":
                snap_renderer.update_scene(data, camera=parts[1])
                out_path = parts[2]
            else:
                c = mujoco.MjvCamera()
                c.azimuth, c.elevation, c.distance = map(float, parts[:3])
                c.lookat[:] = list(map(float, parts[3:6]))
                snap_renderer.update_scene(data, camera=c)
                out_path = parts[6]
            Image.fromarray(snap_renderer.render()).save(out_path, quality=88)
            snap_req.unlink(missing_ok=True)
        if steps % 20 == 0:
            state = {"t": round(float(data.time), 3), "blocks": {}}
            for name, b in blocks.items():
                q = data.xquat[b]
                yaw = math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
                ax = data.xmat[b].reshape(3, 3)[:, 0]  # block long axis (even levels: along world x)
                if ax[0] < 0:
                    ax = -ax
                # [x, y, z, yaw, long-axis z-slope]: slope > 0 = the +x (outer, puller-side) end is higher
                state["blocks"][name] = [*(round(float(v), 4) for v in data.xpos[b]), round(yaw, 3), round(float(ax[2]), 5)]
            state["tips"] = {k: (data.xpos[b] + data.xmat[b].reshape(3, 3) @ p).round(4).tolist()
                             for k, (b, p) in tips.items()}
            state["jaw_gap_tip"] = {}
            for arm, (bg, fl) in fixed_inner_local.items():
                if (arm, "moving") not in jaw_inner:
                    continue
                bm, vm = jaw_inner[(arm, "moving")]
                Rg, pg = data.xmat[bg].reshape(3, 3), data.xpos[bg]
                w = vm @ data.xmat[bm].reshape(3, 3).T + data.xpos[bm]  # moving jaw verts, world
                vg = (w - pg) @ Rg  # ... in the gripper frame
                t = vg[vg[:, 2] < vg[:, 2].min() + 0.02]
                mi = np.array([t[:, 0].min(), t[:, 1].mean(), t[:, 2].mean()])
                state["tips"][arm + "_moving_inner"] = (pg + Rg @ mi).round(4).tolist()
                state["jaw_gap_tip"][arm] = round(float(mi[0] - fl[0]), 4)
            state["jaw_gap"] = {}
            for arm in {k[0] for k in fingers}:
                if (arm, "fixed") not in fingers or (arm, "moving") not in fingers:
                    continue
                gf, gm = fingers[(arm, "fixed")][0], fingers[(arm, "moving")][0]
                dist = mujoco.mj_geomDistance(model, data, gf, gm, 0.2, fromto)
                state["jaw_gap"][arm] = round(float(dist), 4)
                bf = model.geom_bodyid[gf]
                if dist < best_gap.get(arm, 0.004):  # jaws (nearly) closed: calibrate on the closest approach
                    best_gap[arm] = dist + 0.0002
                    pinch_local[arm] = data.xmat[bf].reshape(3, 3).T @ (fromto[:3] - data.xpos[bf])
                if arm in pinch_local:
                    state["tips"][arm + "_pinch"] = (data.xpos[bf] + data.xmat[bf].reshape(3, 3) @ pinch_local[arm]).round(4).tolist()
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

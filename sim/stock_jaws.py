"""Stock SO-101 rigid jaws for every sim scene (user: "we never planned to use soft grippers").

RUA's MuJoCo fixture ships the arm with a soft-gripper (curved TPU fingers). We DELETE those geoms
(body, fixed_finger, moving_carrier, moving_finger) and mount the official stock meshes from the same
model folder at their exact robot.urdf origins:
  fixed jaw  = wrist_roll_follower_so101_v1.stl on gripper_link, xyz (0,-0.000218,0.00095) rpy (-pi,0,0)
  moving jaw = moving_jaw_so101_v1.stl on moving_jaw_so101_v1_link, xyz (0,0,0.0189)

COLLISION (JOURNAL #23): MuJoCo collides a mesh as its CONVEX HULL. wrist_roll_follower is the gripper
body + fixed jaw in one L-shaped part, so its hull fills the space between the jaws: a block could never
sit between them (it was shoved aside and the jaw stalled on invisible hull faces). So the stock meshes are
VISUAL ONLY, and collision uses a convex decomposition of the SAME stock finger geometry: 4 mm slices
along each finger, each slice a box = bounding box of the stock mesh vertices in that slice. No new parts.
Import this module after `run` and before the plant starts.
"""
from pathlib import Path

import mujoco
import numpy as np
import scene

MODEL = Path(scene.__file__).resolve().parents[2] / "robots/so101"
SLICE = 0.004


def _stl(name):
    b = (MODEL / name).read_bytes(); n = int(np.frombuffer(b[80:84], np.uint32)[0])
    d = np.frombuffer(b[84:84 + 50 * n], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    return d["v"].reshape(-1, 3).astype(float)


def _slices(v, axis, lo, hi):
    """Boxes (center, half-size) covering the vertices of v sliced along `axis` between lo and hi."""
    out = []
    for a in np.arange(lo, hi, SLICE):
        s = v[(v[:, axis] >= a) & (v[:, axis] < a + SLICE)]
        if len(s) < 3:
            continue
        mn, mx = s.min(0), s.max(0)
        mn[axis], mx[axis] = a, a + SLICE
        out.append(((mn + mx) / 2, np.maximum((mx - mn) / 2, 0.0005)))
    return out


# Fixed finger: URDF origin xyz (0,-0.000218,0.00095) rpy (-pi,0,0) -> (x,-y,-z); finger is z < -42 mm.
FIXED_BOXES = _slices(_stl("wrist_roll_follower_so101_v1.stl") * [1, -1, -1] + [0, -0.000218, 0.00095], 2, -0.1075, -0.042)
# Moving finger: URDF origin xyz (0,0,0.0189); finger is y < -24 mm (the hinge boss is above).
MOVING_BOXES = _slices(_stl("moving_jaw_so101_v1.stl") + [0, 0, 0.0189], 1, -0.0875, -0.024)

SOFT = ("body", "fixed_finger", "moving_carrier", "moving_finger")
_stops = scene.apply_joint_stops


def _stock_jaws(arm_spec, *a, **k):
    _stops(arm_spec, *a, **k)
    for body in ("gripper_link", "moving_jaw_so101_v1_link"):
        for g in list(arm_spec.body(body).geoms):
            if g.meshname in SOFT:
                arm_spec.delete(g)
    for m in list(arm_spec.meshes):
        if m.name in SOFT:
            arm_spec.delete(m)
    arm_spec.add_mesh(name="stock_fixed_jaw", file="wrist_roll_follower_so101_v1.stl")
    arm_spec.add_mesh(name="stock_moving_jaw", file="moving_jaw_so101_v1.stl")
    arm_spec.body("gripper_link").add_geom(name="stock_fixed_jaw", type=mujoco.mjtGeom.mjGEOM_MESH,
                                           meshname="stock_fixed_jaw", pos=[0, -0.000218, 0.00095],
                                           quat=[0, 1, 0, 0], rgba=[0.95, 0.95, 0.92, 1], mass=0.0,
                                           contype=0, conaffinity=0)
    arm_spec.body("moving_jaw_so101_v1_link").add_geom(name="stock_moving_jaw", type=mujoco.mjtGeom.mjGEOM_MESH,
                                                       meshname="stock_moving_jaw", pos=[0, 0, 0.0189],
                                                       rgba=[0.95, 0.95, 0.92, 1], mass=0.0,
                                                       contype=0, conaffinity=0)
    for body, boxes, tag in (("gripper_link", FIXED_BOXES, "fixed"), ("moving_jaw_so101_v1_link", MOVING_BOXES, "moving")):
        for i, (c, h) in enumerate(boxes):
            arm_spec.body(body).add_geom(name=f"jawcol_{tag}_{i}", type=mujoco.mjtGeom.mjGEOM_BOX, pos=c.tolist(),
                                         size=h.tolist(), rgba=[0, 0, 0, 0], group=3, mass=0.0)


scene.apply_joint_stops = _stock_jaws

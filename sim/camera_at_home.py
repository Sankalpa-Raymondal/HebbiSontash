"""Write sim/home_camera.json: wrist camera pose + intrinsics at the HOME joints (MuJoCo FK).
Run: cd vendor/rua && uv run --locked python ../../sim/camera_at_home.py  (sim server must be up)"""
import json, math, sys
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
sys.argv = sys.argv[:1]
sys.path.insert(0, str(HERE))
import throw_analysis as T  # reuses the model builder

HOME_DEG = [0.0, -60.0, 30.0, 85.0, -84.0]
model, data, qadr, dadr, lo, hi, body = T.build(Path("/tmp/hebbian-server"))
data.qpos[qadr] = np.radians(HOME_DEG)
T.mujoco.mj_kinematics(model, data)
T.mujoco.mj_camlight(model, data)  # camera poses need this
cam = model.camera("arm_wrist").id
out = {"home_deg": HOME_DEG, "pos": data.cam_xpos[cam].round(5).tolist(),
       "xmat": data.cam_xmat[cam].round(6).tolist(), "fovy_deg": float(model.cam_fovy[cam])}
(HERE / "home_camera.json").write_text(json.dumps(out, indent=1))
print(json.dumps(out))

"""Fast tower-only stability test (no arms, no server): does the generated tower stand on its own?
Usage: uv run python sim/tower_test.py [seconds]   -> max block drift in mm."""
import math
import sys
from pathlib import Path

import mujoco

import os
m = mujoco.MjModel.from_xml_path(os.environ.get("JENGA_XML", str(Path(__file__).with_name("environment_jenga.xml"))))
import os
m.opt.timestep = float(os.environ.get("DT", 0.005))  # 0.005 = same as the RUA plant
# same solver options the arm model brings into the scene
m.opt.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
m.opt.impratio, m.opt.iterations, m.opt.ls_iterations = 10, int(os.environ.get("ITER", 50)), 20
m.opt.noslip_iterations = int(os.environ.get("NOSLIP", 0))
m.opt.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)
bodies = [b for b in range(m.nbody) if m.body(b).name.startswith("jb_")]
p0 = {b: d.xpos[b].copy() for b in bodies}
T = float(sys.argv[1]) if len(sys.argv) > 1 else 5
p1 = None
for k in range(int(T / m.opt.timestep)):
    mujoco.mj_step(m, d)
    if p1 is None and d.time >= 1.0:
        p1 = {b: d.xpos[b].copy() for b in bodies}  # after the 1 s settle
settle = max(math.dist(p1[b], p0[b]) for b in bodies) * 1000
side = max(math.dist(p1[b][:2], p0[b][:2]) for b in bodies) * 1000
sink = max(abs(p1[b][2] - p0[b][2]) for b in bodies) * 1000
creep = max(math.dist(d.xpos[b][:2], p1[b][:2]) for b in bodies) * 1000  # sideways only
worst = max(bodies, key=lambda b: math.dist(d.xpos[b], p0[b]))
print(f"settle {settle:.2f} mm (sideways {side:.2f}, sink {sink:.2f}) | creep(1-{T:.0f}s) {creep:.3f} mm | worst {m.body(worst).name}"
      f" | {'STANDS' if settle < 3 and creep < 0.5 else 'MOVES' if settle < 20 else 'COLLAPSED'}")

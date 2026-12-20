"""Compare an actual sim throw (cup_traj.jsonl) with sim/throw_plan.json: release + touchdown."""
import json, math, sys
from pathlib import Path
import numpy as np

traj = [json.loads(l) for l in Path(sys.argv[1] if len(sys.argv) > 1 else "/tmp/hebbian-server/cup_traj.jsonl").read_text().splitlines() if l.strip()]
plan = json.loads((Path(__file__).parent / "throw_plan.json").read_text())
OFF = np.array([0.01303, 0.0022, -0.11576])
t = np.array([r["t"] for r in traj]); cup = np.array([r["cup"] for r in traj])
held = np.array([np.array(r["grip_pos"]) + np.array(r["grip_mat"]).reshape(3, 3) @ OFF for r in traj])
sep = np.linalg.norm(cup - held, axis=1)
fast = np.where(np.linalg.norm(np.gradient(cup, t, axis=0), axis=1) > 0.6)[0]
if not len(fast):
    sys.exit("no throw found")
i0 = fast[0]
rel = next(i for i in range(i0, len(t)) if sep[i] > 0.01)  # cup leaves the hand
v = (cup[rel + 2] - cup[rel]) / (t[rel + 2] - t[rel])
air = [i for i in range(rel, len(t)) if cup[i][2] < plan["release_pos"][2] and cup[i][2] < 0.035]
td = air[0] if air else len(t) - 1
print(f"release  actual pos {cup[rel].round(3)} vel {v.round(2)} |v|={np.linalg.norm(v):.2f} angle={math.degrees(math.atan2(v[2], np.linalg.norm(v[:2]))):.1f}")
print(f"release  plan   pos {np.round(plan['release_pos'],3)} vel {np.round(plan['release_vel'],2)} |v|={plan['release_speed']} angle={plan['launch_angle_deg']}")
print(f"touchdown actual {cup[td][:2].round(3)} at t+{t[td]-t[rel]:.2f}s ; plan {plan['predicted_landing']} at t+{plan['flight_time']}s")
print(f"final rest {cup[-1][:2].round(3)}")

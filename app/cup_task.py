"""Cup task, in stages:  1) home (upright, camera on the table)  2) detect cup  3) pick + place.

Sim:   RUA_LOCAL=1 uv run python app/cup_task.py --stage look
Real:  uv run python app/cup_task.py --stage look        (RUA Cloud, records the session)
"""
import os
import asyncio
import math
from pathlib import Path
from typing import Annotated, Literal

from cyclopts import App, Parameter

import cloud
import vision
from uuid import uuid4

from hebbian_rua.client.contract.server_api import (
    ApproachDirection,
    ArmMode,
    GraspOrientation,
    JobGripper,
    JobJointsGoal,
    JobMove,
    JobPoseGoal,
    JobRunCompleted,
    JobWaypoint,
    PosePreviewCandidate,
    PreviewPose,
    PreviewRefused,
    ProjectedPoseOutcome,
)

ROOT = Path(__file__).resolve().parent.parent
RUNS = ROOT / "runs"
# Home: arm upright, fingers tilted ~53 deg down, wrist camera looking at the table ahead.
# Found by FK search on the RUA MuJoCo model (gripper body at x=0.135, z=0.22).
HOME_DEG = [0.0, -60.0, 30.0, 85.0, -84.0]
# Paper cup (Ya Kun 8 oz): rim radius 4 cm, 9 cm tall, ~3 mm wall in sim.
RIM_R, RIM_Z, WALL = 0.040, 0.090, 0.005
BASE_R = 0.0275
OPEN = 0.4  # small opening: just enough to straddle the wall (user: don't open so much)
FIXED_INNER = 0.0066  # fixed finger's inner face, +Y of the tool point (measured in sim)
# RIM PINCH: jaws close along world Y (yaw 90). The SO-101's FIXED finger sits on the +Y side of the
# tool point and only the moving finger swings, so the tool point = fixed finger's inner face.
# Put it just inside the cup's right-hand (-Y) wall: fixed finger inside, moving finger outside,
# then squeeze the paper wall between them. Tilted approach: top-down can't reach above a 9 cm rim.
TILT_DEG = 70.0
PAN_AXIS_X = 0.0388  # shoulder_pan axis; a 5-DOF arm only tilts within the plane through it


def grasp_at(x: float, y: float) -> GraspOrientation:
    """Tilted approach ALONG the bearing from the pan axis (off-plane tilts are unreachable)."""
    phi = math.atan2(y, x - PAN_AXIS_X)
    t = math.radians(TILT_DEG)
    a = [math.cos(t) * math.cos(phi), math.cos(t) * math.sin(phi), -math.sin(t)]
    return GraspOrientation(approach=ApproachDirection([round(v, 5) for v in a]),
                            jaw_yaw_radians=(math.pi / 2 + phi) % (2 * math.pi))
PINCH_DEPTH = 0.02  # fingertips this far below the rim
ABOVE = 0.03  # clearance above the rim when travelling
STEP = 0.01  # waypoint spacing along every straight leg of a move
SHIFT = 0.05  # place 5 cm right (-Y) if reachable, else 5 cm left (+Y)
app = App(help="Home -> detect cup -> pick -> place 5 cm right (else left).", version_flags=())


async def go_home(arm, speed=0.6):
    r = await arm.run_job([JobMove(goal=JobJointsGoal(joints=[math.radians(v) for v in HOME_DEG]),
                                   max_joint_speed=speed)], purpose="home: upright, camera on table")
    if not isinstance(r.phase, JobRunCompleted):
        raise SystemExit(f"home did not complete: {r.phase}")


@app.default
async def main(*, stage: Literal["home", "look", "all"] = "all",
               record: Annotated[bool, Parameter(help="Sim may skip; RUA Cloud requires it.")] = True):
    run_dir = RUNS / ("sim" if vision.is_sim() else "real")
    async with cloud.client() as server, server.session(record=record or not vision.is_sim()):
        arm = server.arm(await server.resolve_arm_name(None))
        if (await arm.state()).mode != ArmMode.holding:
            if not (await arm.enable()).completed:
                raise SystemExit("could not enable")
        await go_home(arm)
        print("home reached; tool at", [round(v, 3) for v in (await arm.state()).tool.position])
        if stage == "home":
            return
        img = vision.snapshot(run_dir / "home.jpg")
        det = vision.detect_cup(img)
        vision.annotate(img, det, run_dir / "home_detect.jpg")
        print("detection:", det)
        if det is None:
            raise SystemExit("No cup seen from home. Put the red cup in front of the arm.")
        cx, cy, _ = vision.pixel_to_world(*det["center"], img.width, img.height, RIM_Z)
        print(f"cup (rim centre) estimated at x={cx:.3f} y={cy:.3f}")
        if stage == "look":
            return

        z_pinch, z_above = RIM_Z - PINCH_DEPTH, RIM_Z + ABOVE
        r_wall = BASE_R + (RIM_R - BASE_R) * z_pinch / RIM_Z  # tapered cup: wall radius at pinch height
        # fixed finger's inner face 1.5 mm inside the wall's inner surface; moving jaw closes from outside
        tool_y = (cy - r_wall + WALL / 2 + 0.0015) - FIXED_INNER

        def poses(dy):
            return {"above": [cx, tool_y + dy, z_above], "pinch": [cx, tool_y + dy, z_pinch]}

        async def reachable(points):
            b = await arm.preview_poses([PosePreviewCandidate(
                id=str(uuid4()), label=k, pose=PreviewPose(position=p, orientation=grasp_at(p[0], p[1])))
                for k, p in points.items()])
            bad = [r.label for r in b.results if isinstance(r.answer, PreviewRefused)
                   or not (isinstance(r.answer.projection.outcome, ProjectedPoseOutcome)
                           and r.answer.projection.outcome.within_tolerance)]
            return not bad, bad

        ok, bad = await reachable(poses(0.0))
        if not ok:
            raise SystemExit(f"Cup is outside the workspace for a rim pinch ({bad}). Move it closer.")
        ok_r, _ = await reachable(poses(-SHIFT))
        place_dy = -SHIFT if ok_r else +SHIFT
        print("place:", "5 cm RIGHT" if ok_r else "right not reachable -> 5 cm LEFT")

        # COLLISION RULE (every arm move): RUA plans in joint space and knows nothing about the cup, so
        # a plain pose-to-pose move arcs and can sweep the fingers (or the carried cup) through it.
        # So every move is up -> across -> down: rise straight up to a safe height above the rim,
        # travel level at that height, then drop straight down. Each leg is pinned with a waypoint
        # every STEP metres so the hand cannot bow off the line, and the arm stops at each corner.
        safe_z = z_above

        def leg(a, b):
            n = max(1, math.ceil(math.dist(a, b) / STEP))
            pts = [[a[k] + (b[k] - a[k]) * i / n for k in range(3)] for i in range(1, n + 1)]
            pose = lambda q: JobPoseGoal(position=q, orientation=grasp_at(q[0], q[1]))
            return [JobWaypoint(at=pose(q)) for q in pts[:-1]], pose(pts[-1])

        def cup_xyz():  # sim only: ground truth used to catch collisions
            import json
            return json.load(open("/tmp/hebbian-server/cup.json"))["cup_xyz"] if vision.is_sim() else None

        async def move(p, s=0.3, why="", holding=False):
            cur = list((await arm.state()).tool.position)
            h = max(safe_z, p[2])  # level travel height (tilted reach tops out near 12 cm)
            corners = [cur, [cur[0], cur[1], h], [p[0], p[1], h], list(p)]
            jobs = []
            for a, b in zip(corners, corners[1:]):
                if math.dist(a, b) > 1e-3:
                    wps, goal = leg(a, b)
                    jobs.append(JobMove(waypoints=wps, goal=goal, max_joint_speed=s))
            before = cup_xyz()
            r = await arm.run_job(jobs, purpose=why)
            if not isinstance(r.phase, JobRunCompleted):
                raise SystemExit(f"{why} did not complete: {r.phase}")
            if before and not holding:  # the cup must not move unless we are carrying it
                d = math.dist(before, cup_xyz())
                print(f"   [{why}] cup moved {d * 1000:.1f} mm" + ("  <-- COLLISION" if d > 0.005 else ""))
                if d > 0.005:
                    raise SystemExit(f"collision during '{why}': cup pushed {d * 1000:.0f} mm")

        pick, place = poses(0.0), poses(place_dy)
        await move(pick["above"], why="above the rim")
        await arm.run_job([JobGripper(gripper_opening=OPEN)], purpose="open")
        await move(pick["pinch"], 0.2, "fixed finger into the cup, moving finger outside")
        if vision.is_sim():
            vision.snapshot(run_dir / "pinch_open_side.jpg", "side")
        if os.environ.get("STOP_AT_PINCH"): return
        g = await arm.run_job([JobGripper(gripper_opening=0.0)], purpose="pinch the rim")
        if vision.is_sim():
            vision.snapshot(run_dir / "pinch_closed_side.jpg", "side")
        print("pinched; gripper opening", round((await arm.state()).gripper_opening, 2), type(g.phase).__name__)
        await move(place["above"], 0.2, "lift and carry 5 cm", holding=True)
        await move([place["pinch"][0], place["pinch"][1], z_pinch + 0.003], 0.15, "set down", holding=True)
        await arm.run_job([JobGripper(gripper_opening=OPEN)], purpose="release")
        await move(place["above"], 0.2, "clear the rim")
        await go_home(arm)
        img2 = vision.snapshot(run_dir / "after.jpg")
        det2 = vision.detect_cup(img2)
        vision.annotate(img2, det2, run_dir / "after_detect.jpg")
        if det2:
            ax, ay, _ = vision.pixel_to_world(*det2["center"], img2.width, img2.height, RIM_Z)
            print(f"cup now at x={ax:.3f} y={ay:.3f}  (moved {(ay - cy) * 100:+.1f} cm in y; wanted {place_dy * 100:+.0f})")


if __name__ == "__main__":
    app()

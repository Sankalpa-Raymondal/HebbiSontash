"""Two-arm Jenga in sim: remove the middle block from 3 levels of a 9-level tower.

How Jenga works (and the strategy here):
- 54 blocks (7.5 x 2.5 x 1.5 cm) stacked 3 per level, each level rotated 90 deg. Here: 9 levels = 27.
- A turn: take ONE block from any level below the top level, using one hand, then stack it on top.
  The tower must not fall. Middle blocks are the classic safe moves: the two side blocks still
  hold up the level above.
- Two arms face each other across the tower (x = -0.27 / +0.27). Even levels point along X, i.e.
  straight at both arms, so a block can be pushed out one end and pulled from the other:
    1. PUSHER: gripper fully open, so only the thin fixed finger (~1.2 cm tip) pokes into the
       block's end face and slides it ~3 cm toward the puller.
    2. PULLER: pinches the protruding 3 cm stub and draws the block straight out along X.
    3. PULLER lifts it clear and drops it beside the tower.
"""
import asyncio
import json
import math
import os
import time
from pathlib import Path
from typing import Literal

from cyclopts import App

import cloud
from uuid import uuid4
from hebbian_rua.client.contract.server_api import (
    ApproachDirection, ArmMode, GraspOrientation, JobGripper, JobJointsGoal, JobMove, JobPoseGoal, JobRunCompleted,
    PosePreviewCandidate, PreviewPose, PreviewRefused, ProjectedPoseOutcome,
)

L, W, H = 0.075, 0.025, 0.015
# The tool point sits ~0.57 mm to the side of each arm's swing plane, so a target exactly on
# y=0 is unreachable by that much. Aim at the plane instead (pusher yaw 0 -> +y; puller yaw pi -> -y).
PLANE_Y = {"pusher": 0.00057, "puller": -0.00057}
BLOCKS = Path("/tmp/hebbian-server/blocks.json")
app = App(help="Two-arm Jenga: remove 3 middle blocks.", version_flags=())


def level_z(lvl):
    return H / 2 + lvl * H


def blocks():
    return json.loads(BLOCKS.read_text())


def orient(direction, yaw):
    return GraspOrientation(approach=ApproachDirection(list(direction)), jaw_yaw_radians=yaw)


async def preview(arm, items):
    """items: {label: (position, orientation)} -> {label: ok}"""
    b = await arm.preview_poses([PosePreviewCandidate(id=str(uuid4()), label=k, pose=PreviewPose(position=list(p), orientation=o))
                                 for k, (p, o) in items.items()])
    # The SO-101 tool sits ~0.6 mm off the arm's swing plane, so poses exactly on the centreline come
    # back "not exact" at 0.5 mm. Accept anything within 2 mm / 2 deg.
    def ok(a):
        if isinstance(a, PreviewRefused) or not isinstance(a.projection.outcome, ProjectedPoseOutcome):
            return False
        o = a.projection.outcome
        return o.within_tolerance or (o.pose.position_error_meters < 0.002 and o.pose.orientation_error_radians < 0.035)
    return {r.label: ok(r.answer) for r in b.results}


STEP = {"now": "start"}


async def move(arm, p, o, speed=0.3, why="", tol=0.0025):
    STEP["now"] = why
    r = await arm.run_job([JobMove(goal=JobPoseGoal(position=list(p), orientation=o), max_joint_speed=speed)], purpose=why)
    if not isinstance(r.phase, JobRunCompleted):
        # 5-DOF: the tool is ~0.6 mm off its swing plane, so "limited" ends a hair short. Accept <2.5 mm.
        t = (await arm.state()).tool.position
        e = math.dist(t, p)
        if e > tol:
            raise SystemExit(f"{why} did not complete ({e*1000:.1f} mm short): {r.phase}")


READY_DEG = [0.0, -60.0, 30.0, 85.0, -84.0]  # upright, fingers well off the table (same as cup_task home)


async def ready(arm, why="ready: upright"):
    r = await arm.run_job([JobMove(goal=JobJointsGoal(joints=[math.radians(v) for v in READY_DEG]),
                                   max_joint_speed=0.6)], purpose=why)
    if not isinstance(r.phase, JobRunCompleted):
        raise SystemExit(f"{why} did not complete: {r.phase}")


async def enable(arm):
    if (await arm.state()).mode != ArmMode.holding:
        if not (await arm.enable()).completed:
            raise SystemExit("enable failed")


def snap(out, az=60, el=-20, dist=0.6, look=(0.0, 0.0, 0.07)):
    req = BLOCKS.with_name("snap.req")
    req.write_text(f"{az} {el} {dist} {look[0]} {look[1]} {look[2]} {Path(out).resolve()}")
    for _ in range(100):
        time.sleep(0.05)
        if not req.exists():
            return
    print("snapshot timed out")


def tip(name):
    time.sleep(0.25)
    return blocks()["tips"][name]


PAN = {"pusher": (-0.36 + 0.0388, 0.0), "puller": (0.40 - 0.0388, 0.0)}  # shoulder_pan axes (sim layout)
FACE = L / 2  # tower faces at x = -/+ 3.75 cm
# Pusher travel past first contact. The fingertip tapers to ~1 cm but is 1.5 cm thick (= block height)
# 2 cm back, so poking deeper than ~1.5 cm wedges it between the levels and drags the tower.
# With finger friction 1.0 (MuJoCo default) 24 mm knocked the tower; with wood friction on the finger
# contact (block priority) 30 mm -> block 22 mm out, tower fine. 36 mm is past the reach limit.
PUSH_STEPS = tuple(float(v) for v in os.environ.get("PUSH_STEPS", "0.012,0.018,0.024,0.030").split(","))
# Exactly horizontal makes jaw yaw ill-defined (its reference, world X, is parallel to the approach).
PUSH_TILT, PULL_TILT = 89.0, 80.0
PULL_YAW = math.pi  # puller: yaw 180 is exactly reachable (yaw 0 ends 1.4 mm off its swing plane)


def heading(arm, p, tilt_deg):
    """5-DOF arm: the approach must lie in the vertical plane through the pan axis and the target."""
    px, py = PAN[arm]
    bx, by = p[0] - px, p[1] - py
    n = math.hypot(bx, by)
    # the tool sits 0.57 mm to the arm's left of its swing plane: aim the plane just right of target
    bx, by = bx + 0.00057 * by / n, by - 0.00057 * bx / n
    n = math.hypot(bx, by)
    t = math.radians(tilt_deg)
    return (math.sin(t) * bx / n, math.sin(t) * by / n, -math.cos(t))


async def tool(arm):
    return list((await arm.state()).tool.position)


CORR = {}  # per (arm, yaw): learned tool-minus-tip correction, reused for the next move


async def place_tip(arm, name, want_tip, tilt, yaw, speed=0.3, why="", tries=3, tol=0.0025):
    """Move so the FIXED fingertip (as measured in sim) lands on want_tip. Closed loop: corrects
    the tip offset and gravity sag from the measured error."""
    key = (name, yaw)
    corr = CORR.get(key, [0.0, 0.0, 0.0])
    for _ in range(tries):
        target = [w + c for w, c in zip(want_tip, corr)]
        await move(arm, target, orient(heading(name, target, tilt), yaw), speed, why, tol=tol)
        err = [w - f for w, f in zip(want_tip, tip(f"{name}_fixed"))]
        corr = [c + e for c, e in zip(corr, err)]
        if max(abs(e) for e in err) < 0.0015:
            break
    CORR[key] = corr
    print(f"  {why}: tip error mm", [round(e * 1000, 1) for e in err])
    return target


LOOSE_DRAG = float(os.environ.get("LOOSE_DRAG", 0.002))  # poke verdict: others may move at most this


def others_moved(start, exempt):
    """Largest movement of any OTHER block (mm-level), and which one."""
    now = blocks()["blocks"]
    k = max((k for k in now if k not in exempt), key=lambda k: math.dist(now[k][:3], start[k][:3]))
    return math.dist(now[k][:3], start[k][:3]), k


async def soft_move(*a, **k):
    try:
        await move(*a, **k)
        return True
    except SystemExit as e:
        print("   (move stopped:", str(e)[:90], ")")
        return False


async def poke(pusher, name):
    """POKE TEST, like a human player: nudge the block ~4 mm. Loose block -> it slides with the finger and
    nothing else moves. Loaded block -> it resists (finger stalls) or drags the tower -> back off."""
    start = blocks()["blocks"]
    bx, yb, zc = start[name][:3]
    face = bx - L / 2  # the block's own pusher-side end (thickness variation shifts heights, not this)
    await pusher.run_job([JobGripper(gripper_opening=1.0)], purpose="open: moving jaw out of the way")
    await place_tip(pusher, "pusher", (face - 0.035, yb, zc), PUSH_TILT, 0.0, 0.3, "pusher staging", tries=1, tol=0.01)
    pre = await place_tip(pusher, "pusher", (face - 0.012, yb, zc), PUSH_TILT, 0.0, 0.15, "pusher lines up")
    o = orient(heading("pusher", pre, PUSH_TILT), 0.0)
    ok = await soft_move(pusher, (pre[0] + 0.011, pre[1], pre[2]), o, 0.04, "poke 4 mm")
    time.sleep(0.4)
    moved = blocks()["blocks"][name][0] - bx
    drag, who = others_moved(start, {name})
    loose = ok and moved > 0.002 and drag < LOOSE_DRAG
    print(f"  POKE {name}: block moved {moved*1000:.1f} mm, rest of tower moved {drag*1000:.1f} mm ({who})"
          f"{'' if ok else ', finger stalled'} -> {'LOOSE' if loose else 'TIGHT, skip'}")
    if not loose:
        await soft_move(pusher, (pre[0] - 0.02, pre[1], pre[2]), o, 0.1, "back off", tol=0.01)
    return loose, pre, o, start


async def extract(pusher, puller, name, pre, o, start, out_y, shots):
    """Block is loose: finish the push (stub >= 21 mm), then the puller pinches it and draws it out."""
    bx0, yb, zc = start[name][:3]
    for dx in (0.017, 0.023, 0.029, 0.033):
        if blocks()["blocks"][name][0] - bx0 >= 0.021:
            break
        await move(pusher, (pre[0] + dx, pre[1], pre[2]), o, 0.05, f"push to {dx*1000:.0f} mm")
        time.sleep(0.3)
    moved = blocks()["blocks"][name][0] - bx0
    print(f"  pushed out {moved*1000:.1f} mm")
    snap(shots / f"jenga_{name}_1_pushed.jpg", az=-90, el=-12, dist=0.5)
    await move(pusher, (pre[0] - 0.015, pre[1], pre[2]), o, 0.2, "pusher backs out", tol=0.01)
    # PULLER: jaws close sideways across the stub's 2.5 cm width, tilted 10 deg down.
    await puller.run_job([JobGripper(gripper_opening=0.7)], purpose="open for the stub")
    far_end = bx0 + moved + L / 2  # the stub's tip
    grab_x = far_end - moved + 0.008  # fixed-tip centre ~3 mm off the tower face
    side_y = yb - (W / 2 + 0.0045)  # yaw 180: fixed fingertip beside the stub's -y face
    await place_tip(puller, "puller", (grab_x + 0.03, side_y, zc), PULL_TILT, PULL_YAW, 0.3, "puller lines up (outside)")
    snap(shots / f"jenga_{name}_2a_puller_outside_top.jpg", az=180, el=-85, dist=0.25, look=(FACE + 0.03, yb, zc))
    snap(shots / f"jenga_{name}_2a_puller_outside_side.jpg", az=-90, el=-5, dist=0.25, look=(FACE + 0.03, yb, zc))
    g = await place_tip(puller, "puller", (grab_x, side_y, zc), PULL_TILT, PULL_YAW, 0.1, "puller slides over stub")
    snap(shots / f"jenga_{name}_2b_puller_in_top.jpg", az=180, el=-85, dist=0.25, look=(FACE + 0.03, yb, zc))
    snap(shots / f"jenga_{name}_2b_puller_in_side.jpg", az=-90, el=-5, dist=0.25, look=(FACE + 0.03, yb, zc))
    if os.environ.get("STOP_AFTER_PINCH"):
        await puller.run_job([JobGripper(gripper_opening=0.0)], purpose="pinch the stub")
        print("  puller grip opening", round((await puller.state()).gripper_opening, 3))
        raise SystemExit("STOP_AFTER_PINCH")
    await puller.run_job([JobGripper(gripper_opening=0.0)], purpose="pinch the stub")
    print("  puller grip opening", round((await puller.state()).gripper_opening, 3), "(0.2 = holding the 2.5 cm block)")
    snap(shots / f"jenga_{name}_2_pinched.jpg", az=-90, el=-12, dist=0.5)
    out = (g[0] + L - moved + 0.012, g[1], g[2] + 0.002)
    await move(puller, out, orient(heading("puller", out, PULL_TILT), PULL_YAW), 0.05, "pull straight out", tol=0.006)
    snap(shots / f"jenga_{name}_3_out.jpg", az=-90, el=-12, dist=0.5)
    up = (out[0], out[1], out[2] + 0.05)
    await move(puller, up, orient(heading("puller", up, PULL_TILT), PULL_YAW), 0.2, "lift clear", tol=0.01)
    drop = (0.14, out_y, 0.05)
    await move(puller, drop, orient(heading("puller", drop, 60), PULL_YAW), 0.3, "carry aside", tol=0.01)
    await puller.run_job([JobGripper(gripper_opening=0.7)], purpose="drop")
    clear = (0.18, out_y, 0.10)
    await move(puller, clear, orient(heading("puller", clear, 45), PULL_YAW), 0.3, "clear", tol=0.015)


class Collapsed(Exception):
    pass


def collapse_reason(start, exempt, xy_tol=0.015, z_tol=0.006):
    """Tower collapsed if any non-exempt block left its start spot (xy) or dropped/lifted (z)."""
    now = blocks()["blocks"]
    for k, v in now.items():
        if k in exempt:
            continue
        s0 = start[k]
        if math.dist(v[:2], s0[:2]) > xy_tol or abs(v[2] - s0[2]) > z_tol:
            return f"{k} moved {math.dist(v[:3], s0[:3]) * 1000:.0f} mm"
    return None


async def watchdog(arms, start, exempt):
    """EARLY TERMINATION: poll the tower ~10x/s; on collapse stop both arms at once."""
    while True:
        await asyncio.sleep(0.1)
        if why := collapse_reason(start, exempt):
            await asyncio.gather(*(a.stop() for a in arms), return_exceptions=True)
            raise Collapsed(f"TOWER COLLAPSED during '{STEP['now']}': {why}")


async def guarded(coro, arms, start, exempt):
    """Run one block removal; whichever finishes first wins: the job, or the collapse watchdog."""
    job, dog = asyncio.ensure_future(coro), asyncio.ensure_future(watchdog(arms, start, exempt))
    done, _ = await asyncio.wait({job, dog}, return_when=asyncio.FIRST_COMPLETED)
    for t in (job, dog):
        if t not in done:
            t.cancel()
    return next(iter(done)).result()


def reset_tower(mu=None):
    req = BLOCKS.with_name("reset.req")
    req.write_text(f"mu={mu}" if mu else "reset")
    while req.exists():
        time.sleep(0.05)
    time.sleep(1.5)  # settle


def check(when, removed=()):
    if bad := tower_ok(list(removed)):
        snap(f"runs/sim/jenga_fail.jpg", az=-90, el=-12, dist=0.6)
        raise SystemExit(f"tower disturbed {when}: {bad[:3]}")
    print("  tower OK", when)


def tower_ok(removed):
    bl = blocks()["blocks"]
    bad = []
    for k, v in bl.items():
        if k in removed:
            continue
        lvl = int(k.split("_")[1])
        if abs(v[2] - level_z(lvl)) > 0.004 or math.hypot(v[0], v[1]) > 0.045:
            bad.append((k, v[:3]))
    return bad


@app.default
async def main(*, stage: Literal["probe", "aim", "all"] = "all", reset: bool = False, mu: float | None = None):
    """--reset puts the tower back without restarting the sim; --mu 0.3 also sets wood friction live."""
    async with cloud.client() as server, server.session(record=False):
        pusher, puller = server.arm("pusher"), server.arm("puller")
        for a in (pusher, puller):
            await enable(a)
        if stage == "probe":
            for yaw in (0.0, math.pi / 2, math.pi, -math.pi / 2):
                items = {f"L{l}": ((-L / 2 - 0.01, 0.0, level_z(l)), orient((1, 0, 0), yaw)) for l in (2, 4, 6)}
                print("pusher yaw", round(math.degrees(yaw)), await preview(pusher, items))
                items = {f"L{l}": ((L / 2 + 0.02, 0.0, level_z(l)), orient((-1, 0, 0), yaw)) for l in (2, 4, 6)}
                print("puller yaw", round(math.degrees(yaw)), await preview(puller, items))
            return
        if stage == "aim":  # which jaw yaw closes sideways / vertically at our tilts?
            for name, a_, tilt, x in (("pusher", pusher, PUSH_TILT, -FACE - 0.03), ("puller", puller, PULL_TILT, FACE + 0.04)):
                for yaw in (0.0, math.pi / 2):
                    p = (x, 0.0, level_z(8) + 0.04)
                    await move(a_, p, orient(heading(name, p, tilt), yaw), 0.4, "aim", tol=0.01)
                    t, f = await tool(a_), tip(f"{name}_fixed")
                    print(name, "tilt", tilt, "yaw", round(math.degrees(yaw)), "fixed tip - tool (mm):",
                          [round((fv - tv) * 1000, 1) for fv, tv in zip(f, t)])
            return
        shots = Path("runs/sim"); shots.mkdir(parents=True, exist_ok=True)
        snap(shots / "jenga_0_start.jpg", az=-90, el=-12, dist=0.75)
        await asyncio.gather(ready(pusher), ready(puller))
        if reset or mu:
            reset_tower(mu)
        blocks0 = blocks()["blocks"]
        removed, tight = [], []
        # Candidates: even levels (point at both arms), never the top level; middle block first.
        candidates = [f"jb_{lvl}_{i}" for lvl in (6, 4, 2) for i in (1, 0, 2)]
        for name in candidates:
            if len(removed) == 3:
                break
            lvl = int(name.split("_")[1])
            if any(int(r.split("_")[1]) == lvl for r in removed):
                continue  # one block per level keeps the tower stable
            print(f"--- {name} (level {lvl}, {'middle' if name.endswith('_1') else 'side'})")
            start = blocks()["blocks"]
            try:
                loose, pre, o, st = await guarded(poke(pusher, name), (pusher, puller), start, set(removed) | {name})
                if not loose:
                    tight.append(name)
                    await ready(pusher)
                    continue
                await guarded(extract(pusher, puller, name, pre, o, st, (-0.10, -0.13, -0.16)[len(removed)], shots),
                              (pusher, puller), start, set(removed) | {name})
            except Collapsed as e:
                snap(shots / "jenga_collapsed.jpg", az=-90, el=-12, dist=0.6)
                raise SystemExit(f"STOPPED EARLY. {e}. removed so far {removed}. Snapshot: runs/sim/jenga_collapsed.jpg")
            await asyncio.gather(ready(pusher), ready(puller))
            removed.append(name)
            print(f"  REMOVED {name}  ({len(removed)}/3)")
        snap(shots / "jenga_9_end.jpg", az=-90, el=-12, dist=0.75)
        print("removed:", removed, "| poked and skipped as tight:", tight,
              "| tower:", "STANDING" if not collapse_reason(blocks0, set(removed)) else "moved")


if __name__ == "__main__":
    asyncio.run(app())

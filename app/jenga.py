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
BLOCKS = Path(os.environ.get("JENGA_WORK", "/tmp/hebbian-jenga")) / "blocks.json"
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


def snap_cam(out, camera="aux"):
    """Render a named scene camera (e.g. the secondary 'aux' camera) to out."""
    req = BLOCKS.with_name("snap.req")
    req.write_text(f"cam {camera} {Path(out).resolve()}")
    for _ in range(100):
        time.sleep(0.05)
        if not req.exists():
            return Path(out)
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


async def place_tip(arm, name, want_tip, tilt, yaw, speed=0.3, why="", tries=3, tol=0.0025, point="fixed"):
    """Move so the FIXED fingertip (as measured in sim) lands on want_tip. Closed loop: corrects
    the tip offset and gravity sag from the measured error."""
    key = (name, yaw, point)
    corr = CORR.get(key, [0.0, 0.0, 0.0])
    for _ in range(tries):
        target = [w + c for w, c in zip(want_tip, corr)]
        await move(arm, target, orient(heading(name, target, tilt), yaw), speed, why, tol=tol)
        meas = list((await arm.state()).tool.position) if point == "tool" else tip(f"{name}_{point}")
        err = [w - f for w, f in zip(want_tip, meas)]
        corr = [c + e for c, e in zip(corr, err)]
        if max(abs(e) for e in err) < 0.0015:
            break
    CORR[key] = corr
    print(f"  {why}: tip error mm", [round(e * 1000, 1) for e in err])
    return target


POKE = 0.004  # poke = advance in 3 mm steps until the block has moved this much (contact-based, any jaw)
POKE_DX = {}  # block -> pusher travel reached by the poke (extract continues from there)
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
    dx, ok, moved = 0.006, True, 0.0
    while dx <= 0.027:
        ok = await soft_move(pusher, (pre[0] + dx, pre[1], pre[2]), o, 0.04, f"poke: finger at {dx*1000:.0f} mm")
        time.sleep(0.3)
        moved = blocks()["blocks"][name][0] - bx
        if not ok or moved >= POKE:
            break
        dx += 0.003
    POKE_DX[name] = dx
    drag, who = others_moved(start, {name})
    loose = ok and moved > 0.002 and drag < LOOSE_DRAG
    print(f"  POKE {name}: block moved {moved*1000:.1f} mm, rest of tower moved {drag*1000:.1f} mm ({who})"
          f"{'' if ok else ', finger stalled'} -> {'LOOSE' if loose else 'TIGHT, skip'}")
    if not loose:
        await soft_move(pusher, (pre[0] - 0.02, pre[1], pre[2]), o, 0.1, "back off", tol=0.01)
    return loose, pre, o, start


async def grip_block(pusher, puller, name, pre, o, start, shots):
    """Block is loose: finish the push (stub >= 21 mm), then the puller pinches the stub. Returns the
    measured grip opening and the secondary-camera image so a human or GPT-6.3-astra can check the grip."""
    bx0, yb, zc = start[name][:3]
    dx = POKE_DX.get(name, 0.012)
    while blocks()["blocks"][name][0] - bx0 < 0.021 and dx < 0.045:  # contact-based: stub of >= 21 mm
        dx += 0.005
        if not await soft_move(pusher, (pre[0] + dx, pre[1], pre[2]), o, 0.05, f"push: finger at {dx*1000:.0f} mm"):
            break  # reach limit / stall: take what we have
        time.sleep(0.3)
    moved = blocks()["blocks"][name][0] - bx0
    print(f"  pushed out {moved*1000:.1f} mm")
    snap(shots / f"jenga_{name}_1_pushed.jpg", az=-90, el=-12, dist=0.5)
    await move(pusher, (pre[0] - 0.015, pre[1], pre[2]), o, 0.2, "pusher backs out", tol=0.01)
    # PULLER (user: "keep around 10 mm of clearance between the gripper and the block"):
    #  1. open until the measured jaw-tip gap = block width + 2 x 10 mm
    #  2. place the jaws around the stub: fixed jaw's inner face 10 mm from the stub, jaw ends 4 mm off the face
    #  3. the fixed jaw doesn't move when closing, so slide sideways until it touches the stub (0.5 mm)
    #  4. close: the moving jaw squeezes the block against the fixed jaw.
    CLEAR = 0.010
    JAW_OFF = float(os.environ.get("JAW_OFF", "0.012"))
    want_gap = W + 2 * CLEAR
    op = 0.6
    for _ in range(4):
        await puller.run_job([JobGripper(gripper_opening=op)], purpose="open: 10 mm clearance each side")
        time.sleep(0.4)
        gap = blocks()["jaw_gap_tip"]["puller"]
        if abs(gap - want_gap) < 0.003:
            break
        op = min(1.0, max(0.2, op * want_gap / max(gap, 0.005)))
    print(f"  jaw gap {gap*1000:.0f} mm at opening {op:.2f} (want {want_gap*1000:.0f})")
    t = blocks()["tips"]
    side = 1.0 if t["puller_moving_inner"][1] > t["puller_fixed_inner"][1] else -1.0  # moving jaw toward +y?
    stub_face_fixed = yb - side * W / 2  # stub face on the fixed-jaw side
    end_back = (t["puller_fixed"][0] - 0.005) - t["puller_fixed_inner"][0]  # jaw end vs inner-face point (x)
    jaw_x = FACE + JAW_OFF - end_back  # inner-face point x: jaw END JAW_OFF off the face (tips grip, not the tapered root)
    out = (FACE + moved + 0.04, stub_face_fixed - side * CLEAR, zc)
    await place_tip(puller, "puller", out, PULL_TILT, PULL_YAW, 0.3, "puller lines up (outside, 10 mm clear)",
                    point="fixed_inner", tol=0.006)
    g = await place_tip(puller, "puller", (jaw_x, stub_face_fixed - side * CLEAR, zc), PULL_TILT, PULL_YAW, 0.08,
                        "jaws slide around the stub (10 mm clear)", point="fixed_inner", tol=0.004)
    t = blocks()["tips"]
    clear_f = side * (stub_face_fixed - t["puller_fixed_inner"][1])
    clear_m = side * (t["puller_moving_inner"][1] - (yb + side * W / 2))
    print(f"  clearance fixed jaw {clear_f*1000:.1f} mm, moving jaw {clear_m*1000:.1f} mm; "
          f"jaw end {(t['puller_fixed'][0] - 0.005 - FACE)*1000:.1f} mm off the face")
    snap(shots / f"jenga_{name}_2a_jaws_around_top.jpg", az=180, el=-85, dist=0.25, look=(FACE + 0.03, yb, zc))
    g = await place_tip(puller, "puller", (jaw_x, stub_face_fixed - side * 0.0015, zc), PULL_TILT, PULL_YAW, 0.05,
                        "fixed jaw to 1.5 mm off the stub (touching shoves the loose block)", point="fixed_inner", tol=0.004)
    st = blocks(); t = st["tips"]; bb = st["blocks"][name]
    print(f"  after slide: fixed jaw {side*(yb - side*W/2 - t['puller_fixed_inner'][1])*1000:+.1f} mm from stub face "
          f"(z {(t['puller_fixed_inner'][2]-zc)*1000:+.1f} mm), block shifted y {(bb[1]-yb)*1000:+.1f} mm, yaw {math.degrees(bb[3]):.1f}")
    z_rest = bb[2]  # block resting in its slot, before the jaws close
    snap(shots / f"jenga_{name}_2b_slid_top.jpg", az=180, el=-85, dist=0.25, look=(FACE + 0.03, yb, zc))
    await puller.run_job([JobGripper(gripper_opening=0.0)], purpose="pinch the stub")
    opening = round((await puller.state()).gripper_opening, 3)
    st = blocks(); t = st["tips"]; bb = st["blocks"][name]
    print(f"  after close: jaw gap {st['jaw_gap_tip']['puller']*1000:.1f} mm, moving jaw z "
          f"{(t['puller_moving_inner'][2]-zc)*1000:+.1f} mm, block at y {(bb[1]-yb)*1000:+.1f} mm, yaw {math.degrees(bb[3]):.1f}")
    snap(shots / f"jenga_{name}_2c_closed_top.jpg", az=180, el=-85, dist=0.25, look=(FACE + 0.03, yb, zc))
    print("  puller grip opening", opening, "(~0.2 = holding the 2.5 cm block; ~0 = missed)")
    snap(shots / f"jenga_{name}_2_pinched.jpg", az=-90, el=-12, dist=0.5)
    aux = snap_cam(shots / f"jenga_{name}_2_pinched_aux.jpg")
    GRIP[name] = (g, moved, z_rest)
    return opening, aux


GRIP = {}  # block -> (puller pinch pose, stub length) between grip_block and pull_block


PULL = {}  # block -> {"pose": current puller target, "start": tower at grip time, "level": n}


def slope(b):
    return b[4] if len(b) > 4 else 0.0


def pull_report(name):
    """How the extraction is going, relative to the block's own level (what 'parallel' means)."""
    P = PULL[name]; now = blocks()["blocks"]; st = P["start"]; b = now[name]
    yaw = math.degrees(math.atan2(math.sin(b[3]), math.cos(b[3])))  # even levels point along x: ideal yaw 0
    if abs(yaw) > 90:
        yaw -= math.copysign(180, yaw)
    worst, wk = 0.0, None
    for k, v in now.items():
        if k == name or k in P["exempt"]:
            continue
        d = math.dist(v[:3], st[k][:3])
        if d > worst:
            worst, wk = d, k
    return {"block_out_mm": round(b[0] * 1000, 1), "fully_out": b[0] - L / 2 > FACE + 0.003,
            "block_yaw_deg": round(yaw, 2), "block_side_drift_mm": round((b[1] - st[name][1]) * 1000, 2),
            "block_height_vs_level_mm": round((b[2] - level_z(P["level"])) * 1000, 2),
            # the INNER end (still inside the tower) must not rise: it would lift and drag the level above
            "inner_end_vs_rest_mm": round((b[2] - L / 2 * slope(b) - P["z_rest"]) * 1000, 2),
            "outer_end_vs_rest_mm": round((b[2] + L / 2 * slope(b) - P["z_rest"]) * 1000, 2),
            "pitch_deg": round(math.degrees(math.asin(max(-1, min(1, slope(b))))), 2),
            "jaw_minus_block_mm": round((P["pose"][0] - P["pose0"][0] - (b[0] - P["b0"])) * 1000, 1),
            "worst_other_block": wk, "worst_other_moved_mm": round(worst * 1000, 2)}


def pull_begin(name, exempt=()):
    g, moved, z_rest = GRIP.pop(name)
    b = blocks()["blocks"]
    PULL[name] = {"pose": list(g), "pose0": list(g), "start": b, "b0": b[name][0], "level": int(name.split("_")[1]),
                  "exempt": set(exempt), "z_rest": z_rest}


async def pull_step(puller, name, dx_mm=10.0, dy_mm=0.0, dz_mm=0.0, speed=0.04):
    """Move the gripped block by (dx, dy, dz) mm: +dx = straight out of the tower along its own axis.
    Small dy/dz (<= 1 mm) re-centre it in its slot; the jaw orientation is never changed (stays parallel)."""
    P = PULL[name]
    dx, dy, dz = (max(-0.005, min(0.02, dx_mm / 1000)), max(-0.001, min(0.001, dy_mm / 1000)),
                  max(-0.001, min(0.001, dz_mm / 1000)))
    p = [P["pose"][0] + dx, P["pose"][1] + dy, P["pose"][2] + dz]
    speed = max(0.01, min(0.08, speed))
    await move(puller, p, orient(heading("puller", p, PULL_TILT), PULL_YAW), speed,
               f"pull {name} {dx*1000:+.0f}/{dy*1000:+.1f}/{dz*1000:+.1f} mm", tol=0.006)
    P["pose"] = p
    return pull_report(name)


async def set_aside(puller, name, out_y, shots):
    """The block is clear of the tower: lift, carry to the discard zone, drop."""
    p = PULL.pop(name)["pose"]
    snap(shots / f"jenga_{name}_3_out.jpg", az=-90, el=-12, dist=0.5)
    snap_cam(shots / f"jenga_{name}_3_out_aux.jpg")
    up = (p[0] + 0.01, p[1], p[2] + 0.05)
    await move(puller, up, orient(heading("puller", up, PULL_TILT), PULL_YAW), 0.2, "lift clear", tol=0.01)
    drop = (0.14, out_y, 0.05)
    await move(puller, drop, orient(heading("puller", drop, 60), PULL_YAW), 0.3, "carry aside", tol=0.01)
    await puller.run_job([JobGripper(gripper_opening=0.7)], purpose="drop")
    clear = (0.18, out_y, 0.10)
    await move(puller, clear, orient(heading("puller", clear, 45), PULL_YAW), 0.3, "clear", tol=0.015)


PRESS = float(os.environ.get("PULL_PRESS_MM", "0.5"))  # keep the inner end this far BELOW its rest height
GIVE_UP = 0.004  # a neighbour dragged this far -> stop pulling this block, release, try another


async def pull_block(puller, name, out_y, shots, exempt=()):
    """Scripted extraction (user: "make it push down a bit while moving out"): 6 mm steps straight out, each
    step lowering the jaws so the block's inner end stays PRESS mm below where it rested; never lift it."""
    pull_begin(name, exempt)
    r = pull_report(name)
    for _ in range(16):
        dz = max(-1.0, min(0.3, -(r["inner_end_vs_rest_mm"] + PRESS)))
        r = await pull_step(puller, name, 6.0, 0.0, dz, 0.02)
        print(f"  pull: out {r['block_out_mm']} mm, dz {dz:+.1f}, inner end {r['inner_end_vs_rest_mm']:+.2f} mm, "
              f"pitch {r['pitch_deg']:+.2f}, {r['worst_other_block']} moved {r['worst_other_moved_mm']} mm, slip {r['jaw_minus_block_mm']}")
        if r["jaw_minus_block_mm"] > 6:
            raise PullAbandoned(f"grip slipped on {name}")
        if r["worst_other_moved_mm"] > GIVE_UP * 1000:
            raise PullAbandoned(f"{r['worst_other_block']} dragged {r['worst_other_moved_mm']} mm")
        if r["fully_out"]:
            break
    await set_aside(puller, name, out_y, shots)


class PullAbandoned(Exception):
    pass


class MotionError(Exception):
    pass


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


async def _no_exit(coro):
    try:
        return await coro
    except SystemExit as e:  # SystemExit inside an asyncio task kills the whole event loop (JOURNAL #27)
        raise MotionError(str(e)) from None


async def guarded(coro, arms, start, exempt):
    """Run one block removal; whichever finishes first wins: the job, or the collapse watchdog."""
    job, dog = asyncio.ensure_future(_no_exit(coro)), asyncio.ensure_future(watchdog(arms, start, exempt))
    done, _ = await asyncio.wait({job, dog}, return_when=asyncio.FIRST_COMPLETED)
    for t in (job, dog):
        if t not in done:
            t.cancel()
    if dog in done:  # the watchdog's verdict wins (it stopped the arms, so the job also fails)
        if job in done and not job.cancelled():
            job.exception()  # retrieved; the collapse is the reason
        return dog.result()
    return job.result()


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
async def main(*, stage: Literal["probe", "aim", "jaws", "all"] = "all", reset: bool = False, mu: float | None = None):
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
        if stage == "jaws":  # calibrate: measured jaw-tip gap vs commanded opening, in free air
            await ready(puller)
            for op in (0.0, 0.05, 0.1, 0.15, 0.2, 0.3):
                await puller.run_job([JobGripper(gripper_opening=op)], purpose="jaw calibration")
                time.sleep(0.6)
                st = (await puller.state()).gripper_opening
                print(f"cmd {op:.2f}  state {st:.3f}  tip gap {blocks()['jaw_gap_tip']['puller']*1000:.1f} mm", flush=True)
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
                opening, _ = await guarded(grip_block(pusher, puller, name, pre, o, st, shots),
                                           (pusher, puller), start, set(removed) | {name})
                if opening < 0.01:  # stock jaws: 25 mm block ~0.09; fully closed = 0 (the pull verifies the hold)
                    raise SystemExit(f"grip missed {name} (opening {opening}); see runs/sim/jenga_{name}_2_pinched_aux.jpg")
                try:
                    await guarded(pull_block(puller, name, (-0.10, -0.13, -0.16)[len(removed)], shots, removed),
                                  (pusher, puller), start, set(removed) | {name})
                except PullAbandoned as e:
                    print(f"  ABANDONED {name}: {e}; releasing and trying another block")
                    PULL.pop(name, None)
                    await puller.run_job([JobGripper(gripper_opening=0.6)], purpose="release")
                    await asyncio.gather(ready(pusher), ready(puller))
                    tight.append(name)
                    continue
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

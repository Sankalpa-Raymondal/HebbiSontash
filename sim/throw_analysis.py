"""Kinematic analysis for tossing the cup onto a target with an SO-101.

Model: the throw is a straight line in joint space, A -> R -> G, run by RUA's planner with a
joint-speed cap s (rad/s, leading joint) and acceleration cap a (5 rad/s^2). R sits in the
cruise segment, so at R the joint velocity is q_dot = s * u, where u = (G - A) / max|G - A|.
The gripper starts opening at R. Cup release velocity is v = J(q_R) q_dot, with J the
translational Jacobian of the cup's centre (held in the jaws) from MuJoCo. After release the cup
is a projectile: p(t) = p_R + v t - g t^2 / 2 z_hat. We search pan, R, u and s so it lands on the
target, the swing stays within joint limits and above the floor, and the cup goes UP first.

Run (needs the RUA repo env for mujoco; the sim server must have written arm.json once):
    cd vendor/rua && uv run --locked python ../../sim/throw_analysis.py --target 0.40 -0.10
Writes sim/throw_plan.json.
"""

import argparse
import itertools
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "vendor/rua/examples/mujoco_sim"))
from arm_config import load_server_arms  # noqa: E402
from mujoco_runtime import mujoco  # noqa: E402
from scene import compile_scene, scene_name  # noqa: E402
from settings import MujocoSettings  # noqa: E402

G = 9.81
DEBUG = __import__('os').environ.get('DEBUG')
ACCEL = 5.0  # rad/s^2, profile acceleration_limit
CUP_IN_GRIPPER = np.array([0.01303, 0.0022, -0.11576])  # measured while held (gripper frame)
CUP_REST_Z = 0.0275  # cup COM height when standing on the floor
CRUISE_MARGIN = 0.12  # rad of cruise before R and after R (gripper opens during the latter)


def build(socket_dir: Path):
    configs = load_server_arms(socket_dir)
    settings = MujocoSettings(environment=HERE / "environment_cup.xml")
    model = compile_scene(configs, settings)
    data = mujoco.MjData(model)
    cfg = configs["arm"]
    names = cfg.server.joint_names  # 5 arm joints
    qadr = [model.joint(scene_name("arm", n)).qposadr[0] for n in names]
    dadr = [model.joint(scene_name("arm", n)).dofadr[0] for n in names]
    lo, hi = np.array(cfg.lower_limits), np.array(cfg.upper_limits)
    body = model.body("arm_gripper_link").id
    return model, data, qadr, dadr, lo, hi, body


def cup_point(model, data, qadr, body, q):
    data.qpos[qadr] = q
    mujoco.mj_kinematics(model, data)
    mujoco.mj_comPos(model, data)  # mj_jac needs this
    R = data.xmat[body].reshape(3, 3)
    return data.xpos[body] + R @ CUP_IN_GRIPPER, data.xpos[body].copy()


def landing(p, v):
    # Solve p_z + v_z t - g t^2/2 = CUP_REST_Z for the positive root.
    a, b, c = -G / 2, v[2], p[2] - CUP_REST_Z
    disc = b * b - 4 * a * c
    if disc < 0:
        return None, None
    t = (-b - math.sqrt(disc)) / (2 * a)
    return p[:2] + v[:2] * t, t


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--target", type=float, nargs=2, default=[0.40, -0.10])
    ap.add_argument("--socket-directory", type=Path, default=Path("/tmp/hebbian-server"))
    ap.add_argument("--roll", type=float, default=-2.1665, help="wrist roll held through the throw")
    ap.add_argument("--min-throw", type=float, default=0.15, help="min horizontal flight distance (m)")
    ap.add_argument("--max-speed", type=float, default=1.69,
                    help="keep the swing at cruise by the time the jaws clear the cup (< sqrt(2*a*travel))")
    ap.add_argument("--min-speed", type=float, default=0.5)
    ap.add_argument("--speed-factor", type=float, default=0.95,
                    help="measured: actual hand speed / model for a waypoint-free swing (sim probe)")
    ap.add_argument("--release-travel", type=float, default=0.285,
                    help="leading-joint travel before the jaws clear the cup (rad); the gripper "
                         "opens from move start on the same speed/accel profile. Calibrate in sim.")
    args = ap.parse_args()
    target = np.array(args.target)
    model, data, qadr, dadr, lo, hi, body = build(args.socket_directory)

    pan0 = -math.atan2(target[1], target[0])  # shoulder_pan is positive toward -Y (measured)
    tdist = float(np.linalg.norm(target))
    grid = lambda i, n: np.linspace(lo[i] + 0.05, hi[i] - 0.05, n)  # noqa: E731
    dirs = [d for d in itertools.product((-1, -0.5, 0, 0.5, 1), repeat=3) if max(map(abs, d)) == 1]

    def evaluate(qR, u, s):
        p, _ = cup_point(model, data, qadr, body, qR)
        jacp = np.zeros((3, model.nv))
        mujoco.mj_jac(model, data, jacp, None, p, body)
        v = jacp[:, dadr] @ (args.speed_factor * s * u)
        land, t = landing(p, v)
        return p, v, land, t

    best = []
    from collections import Counter
    why = Counter()
    for q2, q3, q4 in itertools.product(grid(1, 17), grid(2, 17), grid(3, 17)):
        qR = np.array([pan0, q2, q3, q4, args.roll])
        p, _ = cup_point(model, data, qadr, body, qR)
        if not (0.07 <= p[2] <= 0.22) or p[0] < 0.10:  # UNDERARM: release low, in front
            continue
        for d in dirs:
            u = np.array([0.0, *d, 0.0])
            # Range along the target bearing must bracket the target distance over s.
            rng = lambda s: None if (r := evaluate(qR, u, s))[2] is None or r[1][2] <= 0 else float(r[2] @ (target / tdist))  # noqa: E731
            r_lo, r_hi = rng(args.min_speed), rng(args.max_speed)
            if r_lo is None or r_hi is None or not (r_lo <= tdist <= r_hi):
                why['no_bracket'] += 1
                continue
            PIVOT = np.array([0.0388, 0.0])  # shoulder_pan axis in the world XY plane
            qR2 = qR.copy()
            s_ = None
            for _ in range(5):  # alternate: exact speed for range, then pan for bearing
                rng = lambda s, q=qR2: None if (r := evaluate(q, u, s))[2] is None or r[1][2] <= 0 else float(np.linalg.norm(r[2] - PIVOT))  # noqa: E731
                want = float(np.linalg.norm(target - PIVOT))
                a_, b_ = rng(args.min_speed), rng(args.max_speed)
                if a_ is None or b_ is None or not (a_ <= want <= b_):
                    s_ = None
                    break
                s_lo, s_hi = args.min_speed, args.max_speed
                for _ in range(25):
                    mid = (s_lo + s_hi) / 2
                    rm = rng(mid)
                    if rm is None or rm < want:
                        s_lo = mid
                    else:
                        s_hi = mid
                s_ = (s_lo + s_hi) / 2
                _, _, land, _ = evaluate(qR2, u, s_)
                if DEBUG and why['dbg'] < 12: why['dbg'] += 1; print('pan', round(qR2[0],3), 'q', qR2[1:4].round(2), 'u', d, 's', round(s_,3), 'land', land.round(3))
                rel_t, rel_l = target - PIVOT, land - PIVOT
                qR2[0] -= math.atan2(rel_t[1], rel_t[0]) - math.atan2(rel_l[1], rel_l[0])
            if s_ is None:
                why['lost_bracket'] += 1
                continue
            pR, v, land, t = evaluate(qR2, u, s_)
            err = float(np.linalg.norm(land - target))
            if err > 0.015:
                why['miss_after_pan'] += 1
                continue
            if v[2] < 0.15:  # must still go UP
                why['not_upward'] += 1
                continue
            angle = math.degrees(math.atan2(v[2], np.linalg.norm(v[:2])))
            if np.linalg.norm(land - pR[:2]) < args.min_throw:
                why['too_short'] += 1
                continue
            if not (15 <= angle <= 80):
                why[f'angle_{int(angle // 10) * 10}s'] += 1
                continue
            # Wind-up is only the release travel (no swinging back); follow-through stops the arm.
            qA = qR2 - u * args.release_travel
            qG = qR2 + u * (s_ * s_ / (2 * ACCEL) + CRUISE_MARGIN)
            if np.any(qA < lo) or np.any(qA > hi) or np.any(qG < lo) or np.any(qG > hi):
                why['joint_limits'] += 1
                continue
            ok = True  # swing clearance: cup and gripper above the floor along A -> G
            for k in np.linspace(0, 1, 11):
                cp, gp = cup_point(model, data, qadr, body, qA + (qG - qA) * k)
                if cp[2] < 0.04 or gp[2] < 0.06 or (k <= 0.35 and cp[0] < 0.05):
                    ok = False
                    break
            if not ok:
                why['floor_clearance'] += 1
                continue
            _, _, land2, _ = evaluate(qR2, u, s_ + 0.1)
            sens = float(np.linalg.norm(land2 - land))  # landing shift per +0.1 rad/s
            best.append((sens + 0.2 * s_, dict(
                qA=qA.tolist(), qR=qR2.tolist(), qG=qG.tolist(), direction=u.tolist(), speed=round(s_, 3),
                release_pos=pR.round(4).tolist(), release_vel=v.round(3).tolist(),
                release_speed=round(float(np.linalg.norm(v)), 3),
                launch_angle_deg=round(math.degrees(math.atan2(v[2], np.linalg.norm(v[:2]))), 1),
                flight_time=round(t, 3), predicted_landing=land.round(4).tolist(),
                landing_error=round(err, 4), sensitivity_per_0p1=round(sens, 4),
            )))
    if not best:
        print(dict(why))
        raise SystemExit("No feasible throw for this target. Move it closer or allow more speed.")
    best.sort(key=lambda x: x[0])
    plan = best[0][1] | {"target": target.tolist(), "candidates": len(best)}
    (HERE / "throw_plan.json").write_text(json.dumps(plan, indent=2))
    print(json.dumps(plan, indent=2))


if __name__ == "__main__":
    main()

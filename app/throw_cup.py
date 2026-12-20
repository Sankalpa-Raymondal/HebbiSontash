"""Pick the cup, then toss it onto the landing zone using the plan from sim/throw_analysis.py.

UNDERARM throw = one joint-space move A -> G, hand low and in front, swinging forward and up.
The gripper opens from move start; the jaws clear the cup at R, so it leaves with v = J(q_R) q_dot.
No LLM calls.

    uv run python app/throw_cup.py --no-record                 # uses sim/throw_plan.json
    uv run python app/throw_cup.py --no-record --speed 1.75    # calibration override

SIM FIRST. On a real arm this is a fast swing: clear the area and keep a hand on the power cutoff.
"""

import asyncio
import json
import math
from pathlib import Path
from typing import Annotated

from cyclopts import App, Parameter

from hebbian_rua import RuaClient
from hebbian_rua.client.contract.server_api import (
    ArmMode,
    GraspOrientation,
    JobGripper,
    JobJointsGoal,
    JobMove,
    JobPoseGoal,
    JobRunCompleted,
    NamedApproach,
)
from hebbian_rua.client.environment import load_environment

ROOT = Path(__file__).resolve().parent.parent
app = App(help="Pick the cup and throw it onto the landing zone.", version_flags=())

JAW_YAW = math.pi / 2
TOP_DOWN = GraspOrientation(approach=NamedApproach.down, jaw_yaw_radians=JAW_YAW)
JAW_OFFSET = 0.021  # grab from OUTSIDE: centre the cup in the open jaw gap (see pick_cup.py)


async def ok(arm, job, purpose):
    print(f"-> {purpose}")
    result = await arm.run_job(job, purpose=purpose)
    if not isinstance(result.phase, JobRunCompleted):
        raise SystemExit(f"'{purpose}' did not complete: {result.phase}")


@app.default
async def main(
    *,
    plan_file: Annotated[Path, Parameter(name="--plan")] = ROOT / "sim/throw_plan.json",
    pick: Annotated[tuple[float, float], Parameter(help="Cup x y (m).")] = (0.20, 0.10),
    speed: Annotated[float | None, Parameter(help="Override throw speed (rad/s).")] = None,
    arm_name: Annotated[str | None, Parameter(name="--arm")] = None,
    record: bool = True,
) -> None:
    load_environment()
    plan = json.loads(plan_file.read_text())
    throw_speed = speed or plan["speed"]
    print(
        f"plan: release {plan['release_speed']} m/s at {plan['launch_angle_deg']} deg, "
        f"flight {plan['flight_time']} s -> {plan['predicted_landing']}; speed {throw_speed} rad/s"
    )
    gx, gy = pick[0] + math.cos(JAW_YAW) * JAW_OFFSET, pick[1] + math.sin(JAW_YAW) * JAW_OFFSET

    async with RuaClient() as server, server.session(record=record):
        arm = server.arm(await server.resolve_arm_name(arm_name))
        if (await arm.state()).mode != ArmMode.holding:
            enabled = await arm.enable()
            if not enabled.completed:
                raise SystemExit(f"Could not enable the arm: {enabled}")

        def pose(z, s=0.4):
            return [JobMove(goal=JobPoseGoal(position=[gx, gy, z], orientation=TOP_DOWN), max_joint_speed=s)]

        # 1. Pick from outside.
        await ok(arm, pose(0.075), "above cup")
        await ok(arm, [JobGripper(gripper_opening=1.0)], "open")
        if (await arm.state()).gripper_opening < 0.8:
            raise SystemExit("Gripper did not open; not descending.")
        await ok(arm, pose(0.03, 0.2), "descend around the cup")
        grip = await arm.run_job([JobGripper(gripper_opening=0.0)], purpose="grip")
        print(f"-> grip ({type(grip.phase).__name__}, opening {(await arm.state()).gripper_opening:.2f})")
        await ok(arm, pose(0.075, 0.2), "lift")

        # 2. Wind up (slow), 3. throw: A -> R (release) -> G in one move.
        await ok(arm, [JobMove(goal=JobJointsGoal(joints=plan["qA"]), max_joint_speed=0.8)], "wind up")
        await ok(
            arm,
            [
                # Underarm toss, no waypoint (a waypoint makes the planner slow down to check
                # tracking). The step-level gripper opening starts WITH the move on the same
                # speed/accel profile, so the jaws clear the cup after the planned release travel.
                JobMove(
                    goal=JobJointsGoal(joints=plan["qG"]),
                    gripper_opening=1.0,
                    max_joint_speed=throw_speed,
                )
            ],
            "THROW",
        )

    # Sim only: report where the cup came to rest.
    cup_file = Path("/tmp/hebbian-server/cup.json")
    if cup_file.exists():
        await asyncio.sleep(1.5)
        x, y, _ = json.loads(cup_file.read_text())["cup_xyz"]
        tx, ty = plan["target"]
        miss = math.hypot(x - tx, y - ty)
        print(f"cup rests at ({x:.3f}, {y:.3f}); miss {miss * 100:.1f} cm -> {'IN THE GREEN' if miss <= 0.06 else 'outside'}")


if __name__ == "__main__":
    app()

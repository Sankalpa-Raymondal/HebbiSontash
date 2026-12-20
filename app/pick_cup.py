"""Scripted pick-and-place of a cup with an SO-101 over RUA. No LLM calls.

Same code for sim and hardware; only the RUA server differs.
World frame: +X forward, +Y left, +Z up, metres, origin at the arm base.

    uv run python app/pick_cup.py --no-record                       # sim defaults
    uv run python app/pick_cup.py --pick 0.20 0.10 --place 0.20 -0.10 --grasp-z 0.05
"""

import math
from typing import Annotated
from uuid import uuid4

from cyclopts import App, Parameter

from hebbian_rua import RuaClient
from hebbian_rua.client.contract.server_api import (
    ArmMode,
    GraspOrientation,
    JobGripper,
    JobMove,
    JobPoseGoal,
    JobRunCompleted,
    NamedApproach,
    PosePreviewCandidate,
    PreviewPose,
    PreviewRefused,
    ProjectedPoseOutcome,
    UnavailableProjection,
)
from hebbian_rua.client.environment import load_environment
from hebbian_rua.client.rua_client import JointSpeedRadiansPerSecond

app = App(help="Pick a cup and place it somewhere else.", version_flags=())

# Yaw 90 deg: jaws close across the reach direction. Probed in sim: yaws aligned with the
# reach hit the wrist-roll limit; top-down tool height tops out near 7 cm at ~22 cm reach.
JAW_YAW = math.pi / 2
TOP_DOWN = GraspOrientation(approach=NamedApproach.down, jaw_yaw_radians=JAW_YAW)
OPEN, CLOSED = 1.0, 0.0
# GRAB FROM OUTSIDE. The SO-101 has a FIXED jaw and a MOVING jaw. The fixed jaw sits ~1.9 cm
# from the tool point; opening swings only the moving jaw out (~6.2 cm the other way). So the
# open gap's centre is ~2.1 cm off the tool point. Centring the tool on the cup drives the
# fixed jaw straight into the cup wall. Instead, shift the tool along the jaw closing axis so
# the cup sits in the middle of the open gap: both jaws come down OUTSIDE the wall, then close.
# Closing axis in world = (cos yaw, sin yaw) for jaw yaw measured from world X; fixed jaw on +.
# Measured in MuJoCo (sim/run_cup.py logs jaw geoms); re-measure on the real arm.
JAW_AXIS = (math.cos(JAW_YAW), math.sin(JAW_YAW))


@app.default
async def main(
    *,
    pick: Annotated[tuple[float, float], Parameter(help="Cup x y (m).")] = (0.20, 0.10),
    place: Annotated[tuple[float, float], Parameter(help="Target x y (m).")] = (0.20, -0.10),
    grasp_z: Annotated[float, Parameter(help="Jaw-tip height when grasping (m).")] = 0.03,
    hover_z: Annotated[float, Parameter(help="Travel height; jaw tips must clear the rim (m).")] = 0.075,
    jaw_offset: Annotated[
        float, Parameter(help="Shift along the jaw axis so the cup is centred in the open gap (m).")
    ] = 0.021,
    speed: Annotated[float, Parameter(help="Max joint speed (rad/s).")] = 0.4,
    arm_name: Annotated[str | None, Parameter(name="--arm")] = None,
    record: Annotated[bool, Parameter(help="Record the RUA session.")] = True,
    dry_run: Annotated[bool, Parameter(help="Preview all poses, never move.")] = False,
) -> int | None:
    load_environment()
    # Tool positions that put the cup (and later the target) in the middle of the jaw gap.
    px, py = pick[0] + JAW_AXIS[0] * jaw_offset, pick[1] + JAW_AXIS[1] * jaw_offset
    tx, ty = place[0] + JAW_AXIS[0] * jaw_offset, place[1] + JAW_AXIS[1] * jaw_offset
    waypoints = {
        "above cup": [px, py, hover_z],  # jaws open, straddling the cup from above
        "grasp": [px, py, grasp_z],  # straight down, jaws outside the wall on both sides
        "above target": [tx, ty, hover_z],
        "release": [tx, ty, grasp_z + 0.005],
    }
    async with RuaClient() as server, server.session(record=record):
        arm = server.arm(await server.resolve_arm_name(arm_name))

        # 1. Check every pose is reachable top-down before anything moves.
        batch = await arm.preview_poses(
            [
                PosePreviewCandidate(
                    id=str(uuid4()), label=label, pose=PreviewPose(position=xyz, orientation=TOP_DOWN)
                )
                for label, xyz in waypoints.items()
            ]
        )
        for result in batch.results:
            answer = result.answer
            if isinstance(answer, PreviewRefused):
                raise SystemExit(f"[{result.label}] refused: {answer.reason}: {answer.detail}")
            match answer.projection.outcome:
                case ProjectedPoseOutcome(within_tolerance=True):
                    print(f"preview ok: {result.label}")
                case ProjectedPoseOutcome(reason=reason) | UnavailableProjection(reason=reason):
                    raise SystemExit(f"[{result.label}] not reachable top-down: {reason}")
        if dry_run:
            return None

        # 2. Enable (holds current pose).
        if (await arm.state()).mode != ArmMode.holding:
            enabled = await arm.enable()
            if not enabled.completed:
                raise SystemExit(f"Could not enable the arm: {enabled}")

        max_speed = JointSpeedRadiansPerSecond(speed)
        slow = JointSpeedRadiansPerSecond(speed / 2)

        def move(label: str, joint_speed=max_speed) -> JobMove:
            return JobMove(
                goal=JobPoseGoal(position=waypoints[label], orientation=TOP_DOWN),
                max_joint_speed=joint_speed,
            )

        # Open only once clear of the rest pose: at rest the jaws can be blocked, and a
        # blocked gripper job still reports "completed". So we check the measured opening.
        steps: list[tuple[str, list | None]] = [
            ("go above cup", [move("above cup")]),
            ("open gripper", [JobGripper(gripper_opening=OPEN)]),
            ("check open", None),
            ("descend", [move("grasp", slow)]),
            ("grip", [JobGripper(gripper_opening=CLOSED)]),
            ("lift", [move("above cup", slow)]),
            ("carry", [move("above target")]),
            ("lower", [move("release", slow)]),
            ("release", [JobGripper(gripper_opening=OPEN)]),
            ("retreat", [move("above target", slow)]),
        ]
        for purpose, job in steps:
            print(f"-> {purpose}")
            if job is None:  # verify step
                opening = (await arm.state()).gripper_opening
                if opening < 0.8:
                    raise SystemExit(f"Gripper did not open (opening={opening:.2f}); not descending.")
                continue
            result = await arm.run_job(job, purpose=purpose)
            if not isinstance(result.phase, JobRunCompleted):
                # A grip that stalls on the cup is expected; anything else stops the run.
                if purpose == "grip":
                    print(f"   grip ended as {result.phase} (normal when jaws meet the cup)")
                    continue
                raise SystemExit(f"'{purpose}' did not complete: {result.phase}")
        print("done. tool at:", (await arm.state()).tool)
    return None


if __name__ == "__main__":
    app()

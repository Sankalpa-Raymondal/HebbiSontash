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
TOP_DOWN = GraspOrientation(approach=NamedApproach.down, jaw_yaw_radians=math.pi / 2)
OPEN, CLOSED = 1.0, 0.0


@app.default
async def main(
    *,
    pick: Annotated[tuple[float, float], Parameter(help="Cup x y (m).")] = (0.20, 0.10),
    place: Annotated[tuple[float, float], Parameter(help="Target x y (m).")] = (0.20, -0.10),
    grasp_z: Annotated[float, Parameter(help="Tool height when grasping (m).")] = 0.03,
    hover_z: Annotated[float, Parameter(help="Travel height (m).")] = 0.07,
    speed: Annotated[float, Parameter(help="Max joint speed (rad/s).")] = 0.4,
    arm_name: Annotated[str | None, Parameter(name="--arm")] = None,
    record: Annotated[bool, Parameter(help="Record the RUA session.")] = True,
    dry_run: Annotated[bool, Parameter(help="Preview all poses, never move.")] = False,
) -> int | None:
    load_environment()
    waypoints = {
        "above cup": [pick[0], pick[1], hover_z],
        "grasp": [pick[0], pick[1], grasp_z],
        "above target": [place[0], place[1], hover_z],
        "release": [place[0], place[1], grasp_z + 0.005],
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

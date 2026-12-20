"""First real-arm test: open the gripper halfway, then close it. Nothing else moves.

    uv run python app/gripper_test.py
"""
import asyncio

import cloud
from hebbian_rua.client.contract.server_api import ArmMode, JobGripper, JobRunCompleted


async def main() -> None:
    async with cloud.client() as server, server.session(record=True):  # RUA Cloud requires recording
        arm = server.arm(await server.resolve_arm_name(None))
        state = await arm.state()
        print(f"arm {arm.name}: mode={state.mode}, gripper={state.gripper_opening:.2f}")
        if state.mode != ArmMode.holding:
            raise SystemExit("Arm is not enabled. Run: uv run rua enable <ARM>")
        for opening in (0.5, 0.0):
            result = await arm.run_job(
                [JobGripper(gripper_opening=opening, max_joint_speed=0.8)], purpose="gripper test"
            )
            now = (await arm.state()).gripper_opening
            ok = isinstance(result.phase, JobRunCompleted)
            print(f"gripper -> {opening}: {'completed' if ok else result.phase}; measured {now:.2f}")


asyncio.run(main())

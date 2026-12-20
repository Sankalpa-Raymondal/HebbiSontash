"""Point our scripts at the RUA Cloud robot chosen with `rua select`, using the CLI sign-in.

Import before creating RuaClient:  `import cloud; cloud.use_cloud()`
Does nothing when RUA_LOCAL=1 (local MuJoCo sim) or when RUA_API_TOKEN is already set.
"""
import json
import os
import subprocess

CLOUD_API = "https://api.hebbianrobotics.com"
ROBOT = "3d149667-fbae-4efb-bb98-32cd58b5730f"  # host4-robot1 (our team's arm)


def use_cloud() -> None:
    if os.environ.get("RUA_LOCAL") == "1" or os.environ.get("RUA_API_TOKEN"):
        return
    os.environ.setdefault("RUA_API_URL", CLOUD_API)
    os.environ.setdefault("RUA_ROBOT", ROBOT)
    out = subprocess.run(
        ["rua", "auth", "token", "--api-url", os.environ["RUA_API_URL"]],
        capture_output=True, text=True, check=True,
    ).stdout
    os.environ["RUA_API_TOKEN"] = json.loads(out)["access_token"]


def client():
    """RuaClient for the cloud robot (or the local sim with RUA_LOCAL=1). The SDK does not read
    RUA_API_TOKEN by itself; it must be passed as bearer_token."""
    from hebbian_rua import RuaClient

    use_cloud()
    return RuaClient(bearer_token=os.environ.get("RUA_API_TOKEN"))

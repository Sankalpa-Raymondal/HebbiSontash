"""Jenga with an OpenAI model in the control loop. GPT-6.3-astra DECIDES, Hebbian RUA MOVES.

- The model (OPENAI_CONTROL_MODEL, default "gpt-6.3-astra") gets the rules, the tower state and four
  tools: tower_state, poke_block, extract_block, finish. It chooses which block to test and take.
- Every tool runs through app/jenga.py, where ALL motion is Hebbian RUA jobs (JobMove pose/joint
  goals, JobGripper, preview_poses) on the two SO-101s; the collapse watchdog stops both arms.
- The SECONDARY CAMERA ("aux", like the team's clamp-mounted webcam) is shown to the model after each
  grip and on request (`look`), low detail, so it can check the grip before pulling.
- Credit budget (CLAUDE.md): small JSON state, low-detail images only when needed, MAX_TURNS cap.
Run: RUA_LOCAL=1 uv run python app/jenga_agent.py [--reset]
"""
import asyncio
import base64
import json
import math
import os
from pathlib import Path

from cyclopts import App
import uuid

from dotenv import load_dotenv
from openai import AsyncOpenAI
from hebbian_rua.client.llm.robot_tools import RobotTools
from hebbian_rua.client.llm.types import RobotToolCall

import cloud
import jenga

load_dotenv(Path(__file__).resolve().parent.parent / ".env")
MODEL = os.environ.get("OPENAI_CONTROL_MODEL", "gpt-6.3-astra")
MAX_TURNS = int(os.environ.get("JENGA_MAX_TURNS", 45))  # ~10 small pull steps per block
LOG = Path("runs/sim/jenga_agent_log.jsonl")
app = App(help="Jenga: GPT-6.3-astra decides, Hebbian RUA moves.", version_flags=())

RULES = """You control two SO-101 robot arms (via Hebbian RUA) playing Jenga in simulation.
Tower: 9 levels x 3 blocks (7.5 x 2.5 x 1.5 cm), levels criss-cross. Blocks are named jb_<level>_<i>,
level 0 = bottom, i = 0/1/2 (1 = middle). Blocks vary in thickness by a fraction of a mm, so in each level
the thickest block carries the load and thinner ones are LOOSE.
Goal: remove 3 blocks without the tower falling.
Rules: only even levels 2, 4, 6 are reachable (they point at both arms). Never the top level (8).
At most one block per level. Prefer middle blocks (both sides keep supporting the level above).
Sequence per block: poke_block -> if LOOSE: grip_block (pusher pushes it ~2 cm out, puller pinches the
stub) -> you receive the grip opening AND an image from the secondary camera. Check it: the block should
sit between the two jaws. Stock rigid jaws: opening ~0.05-0.1 = holding the 2.5 cm block, ~0 = missed.
If the grip looks bad, release_block and try another block. TIGHT -> pick another block.
EXTRACTION (you steer it): call pull_step repeatedly to draw the block SMOOTHLY and PARALLEL to the other
blocks, straight out along its own axis, without touching its neighbours. Each step returns how far the block
is out, its yaw vs its level (ideal 0 deg), side drift and height vs its level (ideal 0 mm), how far the
jaw ran ahead of the block (slip) and the largest movement of any OTHER block. Use 5-10 mm steps and low speed;
PRESS DOWN while moving out: the block is held at its outer end, so it tilts; if its INNER end rises
(inner_end_vs_rest_mm > 0) it lifts and drags the level above. Keep inner_end_vs_rest_mm at about -0.5 mm
using negative dz_mm (max 1 mm per step); never raise it above 0. Correct side drift with dy_mm (max 1 mm).
If another block moved > 2 mm, slow down and press down more. If another block moved > 4 mm, this block is
carrying load: stop pulling, release_block and try a different block. If slip grows > 5 mm, the grip is
lost: release_block. When fully_out is true, call set_aside.
If the tower collapses or nothing is left to try, call finish. Be brief; call one tool at a time.
You ALSO have Hebbian RUA's own robot tools for the PULLER arm (observe_robot, preview_pose, run_job, stop).
Use observe_robot to inspect the grip up close (state + camera) when the grip result is unclear. Use run_job
only for small corrections (e.g. gripper_opening, or moving the puller <= 1 cm); never move toward the tower
by more than 1 cm."""

TOOLS = [
    {"type": "function", "name": "tower_state", "description": "Current tower: removed blocks, poke results, standing or not.",
     "parameters": {"type": "object", "properties": {}, "additionalProperties": False}},
    {"type": "function", "name": "poke_block", "description": "Pusher nudges a block ~4 mm and measures if it is LOOSE (slides, tower still) or TIGHT.",
     "parameters": {"type": "object", "properties": {"block": {"type": "string"}}, "required": ["block"], "additionalProperties": False}},
    {"type": "function", "name": "grip_block", "description": "Pusher pushes a LOOSE block ~2 cm out; puller pinches the stub. Returns grip opening + a secondary-camera image.",
     "parameters": {"type": "object", "properties": {"block": {"type": "string"}}, "required": ["block"], "additionalProperties": False}},
    {"type": "function", "name": "pull_step", "description": "Move the gripped block a small step: dx_mm out of the tower along its own axis (-5..20), dy_mm/dz_mm sideways/up correction (-1..1), speed 0.01-0.08 (joint speed fraction). Jaw orientation never changes. Returns extraction feedback.",
     "parameters": {"type": "object", "properties": {"block": {"type": "string"}, "dx_mm": {"type": "number"}, "dy_mm": {"type": "number"},
                                                    "dz_mm": {"type": "number"}, "speed": {"type": "number"}},
                    "required": ["block", "dx_mm", "dy_mm", "dz_mm", "speed"], "additionalProperties": False}},
    {"type": "function", "name": "set_aside", "description": "Block is fully out: lift it, carry it to the discard zone, drop it.",
     "parameters": {"type": "object", "properties": {"block": {"type": "string"}}, "required": ["block"], "additionalProperties": False}},
    {"type": "function", "name": "release_block", "description": "Open the puller and back away (grip looked wrong).",
     "parameters": {"type": "object", "properties": {"block": {"type": "string"}}, "required": ["block"], "additionalProperties": False}},
    {"type": "function", "name": "look", "description": "Get an image from the secondary camera now.",
     "parameters": {"type": "object", "properties": {}, "additionalProperties": False}},
    {"type": "function", "name": "finish", "description": "End the game with a short reason.",
     "parameters": {"type": "object", "properties": {"reason": {"type": "string"}}, "required": ["reason"], "additionalProperties": False}},
]


class Game:
    def __init__(self, pusher, puller):
        self.pusher, self.puller = pusher, puller
        self.removed, self.pokes, self.loose = [], {}, {}
        self.collapsed = None
        self.shots = Path("runs/sim")

    def allowed(self, b):
        try:
            _, lvl, i = b.split("_")
            lvl, i = int(lvl), int(i)
        except ValueError:
            return "bad block name"
        if lvl not in (2, 4, 6) or i not in (0, 1, 2):
            return "only levels 2, 4, 6 and i in 0..2 are reachable"
        if any(int(r.split("_")[1]) == lvl for r in self.removed):
            return "already removed a block from that level"
        if b in self.removed:
            return "already removed"
        return None

    async def tower_state(self):
        return {"removed": self.removed, "pokes": self.pokes, "standing": self.collapsed is None,
                "collapse": self.collapsed}

    async def poke_block(self, block):
        if err := self.allowed(block):
            return {"error": err}
        start = jenga.blocks()["blocks"]
        try:
            loose, pre, o, st = await jenga.guarded(jenga.poke(self.pusher, block), (self.pusher, self.puller),
                                                    start, set(self.removed) | {block})
        except jenga.Collapsed as e:
            self.collapsed = str(e)
            return {"error": str(e)}
        self.pokes[block] = "LOOSE" if loose else "TIGHT"
        if loose:
            self.loose[block] = (pre, o, st)
        else:
            await jenga.ready(self.pusher)
        return {"block": block, "result": self.pokes[block]}

    async def grip_block(self, block):
        if block not in self.loose:
            return {"error": "poke it first; only LOOSE blocks can be gripped"}
        pre, o, st = self.loose.pop(block)
        start = jenga.blocks()["blocks"]
        try:
            opening, img = await jenga.guarded(jenga.grip_block(self.pusher, self.puller, block, pre, o, st, self.shots),
                                               (self.pusher, self.puller), start, set(self.removed) | {block})
        except jenga.Collapsed as e:
            self.collapsed = str(e)
            return {"error": str(e)}
        except (SystemExit, jenga.MotionError) as e:
            return {"error": f"grip failed: {e}"}
        self.image = img
        self.gripped = block
        return {"block": block, "grip_opening": opening, "image": "secondary camera image attached"}

    async def pull_step(self, block, dx_mm, dy_mm, dz_mm, speed):
        if getattr(self, "gripped", None) != block:
            return {"error": "grip_block it first"}
        if block not in jenga.PULL:
            jenga.pull_begin(block, self.removed)
        start = jenga.PULL[block]["start"]
        try:
            return await jenga.guarded(jenga.pull_step(self.puller, block, dx_mm, dy_mm, dz_mm, speed),
                                       (self.pusher, self.puller), start, set(self.removed) | {block})
        except jenga.Collapsed as e:
            self.collapsed = str(e)
            return {"error": str(e)}
        except (SystemExit, jenga.MotionError) as e:
            return {"error": f"step failed: {e}", **jenga.pull_report(block)}

    async def set_aside(self, block):
        if block not in jenga.PULL or not jenga.pull_report(block)["fully_out"]:
            return {"error": "not fully out yet; keep calling pull_step"}
        try:
            await jenga.set_aside(self.puller, block, (-0.10, -0.13, -0.16)[len(self.removed)], self.shots)
        except (SystemExit, jenga.MotionError) as e:
            return {"error": f"set aside failed: {e}"}
        self.gripped = None
        await asyncio.gather(jenga.ready(self.pusher), jenga.ready(self.puller))
        b = jenga.blocks()["blocks"][block]
        ok = math.hypot(b[0], b[1]) > 0.08
        if ok:
            self.removed.append(block)
        self.image = jenga.snap_cam(self.shots / f"jenga_{block}_4_after_aux.jpg")
        return {"block": block, "removed": ok, "now_at": b[:3], "image": "secondary camera image attached"}

    async def release_block(self, block):
        await self.puller.run_job([jenga.JobGripper(gripper_opening=0.7)], purpose="release")
        jenga.GRIP.pop(block, None)
        jenga.PULL.pop(block, None)
        self.gripped = None
        await asyncio.gather(jenga.ready(self.pusher), jenga.ready(self.puller))
        return {"block": block, "released": True}

    async def look(self):
        self.image = jenga.snap_cam(self.shots / "jenga_look_aux.jpg")
        return {"image": "secondary camera image attached"}


def image_message(path, note):
    data = base64.b64encode(Path(path).read_bytes()).decode()
    return {"role": "user", "content": [{"type": "input_text", "text": note},
                                        {"type": "input_image", "image_url": f"data:image/jpeg;base64,{data}", "detail": "low"}]}


def log(entry):
    LOG.parent.mkdir(parents=True, exist_ok=True)
    with LOG.open("a") as f:
        f.write(json.dumps(entry) + "\n")
    print(entry)


async def ask(client, cache_key, tools, **kw):
    """One model turn, set up as RUA's agent_quickstart does for OpenAI Responses: stored responses chained
    with previous_response_id, server-side compaction, a per-run prompt cache key (cheaper repeat prefixes)."""
    r = await client.responses.create(model=MODEL, instructions=RULES, tools=tools, store=True,
                                      context_management=[{"type": "compaction"}], prompt_cache_key=cache_key, **kw)
    if r.status in ("failed", "incomplete", "cancelled"):
        raise RuntimeError(f"OpenAI response {r.status}: {r.incomplete_details or r.error}")
    log({"event": "model_turn", "id": r.id, "model": r.model, "usage": r.usage and r.usage.model_dump()})
    return r


@app.default
async def main(*, reset: bool = False):
    client = AsyncOpenAI()  # async, as in RUA's agent_quickstart: a model call must not block the robot session
    cache_key = f"hebbisontash-jenga-{uuid.uuid4()}"
    async with cloud.client() as server, server.session(record=not jenga_is_sim()):
        pusher, puller = server.arm("pusher"), server.arm("puller")
        for a in (pusher, puller):
            await jenga.enable(a)
        await asyncio.gather(jenga.ready(pusher), jenga.ready(puller))
        if reset:
            jenga.reset_tower()
        game = Game(pusher, puller)
        game.image = None
        # Hebbian RUA's native agent tools for the puller arm, driven by the same GPT-6.3-astra model.
        cams = [c for c in os.environ.get("JENGA_RUA_CAMERAS", "").split(",") if c]
        rua = RobotTools(server, "puller", optional_cameras=cams)
        rua_specs = [{"type": "function", "name": t.name, "description": "[Hebbian RUA, puller arm] " + t.description,
                      "parameters": dict(t.parameters_schema), "strict": False} for t in rua.tools]
        rua_names = {t.name for t in rua.tools}
        tools = TOOLS + rua_specs
        log({"event": "rua_tools", "names": sorted(rua_names), "cameras": cams})
        log({"event": "start", "model": MODEL})
        resp = await ask(client, cache_key, tools, input="The tower is set up. Remove 3 blocks.")
        for turn in range(MAX_TURNS):
            calls = [o for o in resp.output if o.type == "function_call"]
            if not calls:
                log({"turn": turn, "model_says": resp.output_text})
                break
            outputs, done = [], False
            game.image = None
            for c in calls:
                args = json.loads(c.arguments or "{}")
                if c.name == "finish":
                    result, done = {"ok": True}, True
                elif c.name in rua_names:  # route to Hebbian RUA's own tool executor
                    r = await rua.execute_one(RobotToolCall(call_id=c.call_id, name=c.name, arguments=args))
                    result = {"rua": c.name, "text": r.text[:1500], "is_error": r.is_error}
                    for cam, jpg in list(r.cameras.items())[:1]:
                        p_img = game.shots / f"rua_{cam}.jpg"
                        p_img.write_bytes(jpg)
                        game.image = p_img
                    if r.halt:
                        game.collapsed = "RUA hard fault: " + r.text[:200]
                else:
                    try:
                        result = await getattr(game, c.name)(**args)
                    except (Exception, SystemExit) as e:  # a failed motion is information for the model
                        result = {"error": f"{type(e).__name__}: {str(e)[:200]}"}
                log({"turn": turn, "tool": c.name, "args": args, "result": result})
                outputs.append({"type": "function_call_output", "call_id": c.call_id, "output": json.dumps(result)})
            if done or len(game.removed) == 3 or game.collapsed:
                break
            if game.image:
                outputs.append(image_message(game.image, "Secondary camera (aux) view."))
            resp = await ask(client, cache_key, tools, previous_response_id=resp.id, input=outputs)
        log({"event": "end", "removed": game.removed, "pokes": game.pokes, "collapsed": game.collapsed,
             "tokens": getattr(resp, "usage", None) and resp.usage.total_tokens})


def jenga_is_sim():
    return os.environ.get("RUA_LOCAL") == "1"


if __name__ == "__main__":
    app()

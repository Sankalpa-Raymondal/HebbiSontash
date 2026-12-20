"""Jenga with an OpenAI model in the control loop. GPT-6.3-astra DECIDES, Hebbian RUA MOVES.

- The model (OPENAI_CONTROL_MODEL, default "gpt-6.3-astra") gets the rules, the tower state and four
  tools: tower_state, poke_block, extract_block, finish. It chooses which block to test and take.
- Every tool runs through app/jenga.py, where ALL motion is Hebbian RUA jobs (JobMove pose/joint
  goals, JobGripper, preview_poses) on the two SO-101s; the collapse watchdog stops both arms.
- Credit budget (CLAUDE.md): text only (no images), small JSON state, MAX_TURNS cap.
Run: RUA_LOCAL=1 uv run python app/jenga_agent.py [--reset]
"""
import asyncio
import json
import math
import os
from pathlib import Path

from cyclopts import App
from dotenv import load_dotenv
from openai import OpenAI

import cloud
import jenga

load_dotenv(Path(__file__).resolve().parent.parent / ".env")
MODEL = os.environ.get("OPENAI_CONTROL_MODEL", "gpt-6.3-astra")
MAX_TURNS = int(os.environ.get("JENGA_MAX_TURNS", 14))
LOG = Path("runs/sim/jenga_agent_log.jsonl")
app = App(help="Jenga: GPT-6.3-astra decides, Hebbian RUA moves.", version_flags=())

RULES = """You control two SO-101 robot arms (via Hebbian RUA) playing Jenga in simulation.
Tower: 9 levels x 3 blocks (7.5 x 2.5 x 1.5 cm), levels criss-cross. Blocks are named jb_<level>_<i>,
level 0 = bottom, i = 0/1/2 (1 = middle). Blocks vary in thickness by a fraction of a mm, so in each level
the thickest block carries the load and thinner ones are LOOSE.
Goal: remove 3 blocks without the tower falling.
Rules: only even levels 2, 4, 6 are reachable (they point at both arms). Never the top level (8).
At most one block per level. Prefer middle blocks (both sides keep supporting the level above).
Always poke_block a block first: LOOSE -> extract_block it; TIGHT -> pick another block.
If extract fails or the tower collapses, call finish. Be brief; call one tool at a time."""

TOOLS = [
    {"type": "function", "name": "tower_state", "description": "Current tower: removed blocks, poke results, standing or not.",
     "parameters": {"type": "object", "properties": {}, "additionalProperties": False}},
    {"type": "function", "name": "poke_block", "description": "Pusher nudges a block ~4 mm and measures if it is LOOSE (slides, tower still) or TIGHT.",
     "parameters": {"type": "object", "properties": {"block": {"type": "string"}}, "required": ["block"], "additionalProperties": False}},
    {"type": "function", "name": "extract_block", "description": "Push the (poked, loose) block out and have the puller arm pull it free and set it aside.",
     "parameters": {"type": "object", "properties": {"block": {"type": "string"}}, "required": ["block"], "additionalProperties": False}},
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

    async def extract_block(self, block):
        if block not in self.loose:
            return {"error": "poke it first; only LOOSE blocks can be extracted"}
        pre, o, st = self.loose.pop(block)
        start = jenga.blocks()["blocks"]
        try:
            await jenga.guarded(jenga.extract(self.pusher, self.puller, block, pre, o, st,
                                              (-0.10, -0.13, -0.16)[len(self.removed)], self.shots),
                                (self.pusher, self.puller), start, set(self.removed) | {block})
        except jenga.Collapsed as e:
            self.collapsed = str(e)
            return {"error": str(e)}
        except SystemExit as e:
            return {"error": f"extract failed: {e}"}
        await asyncio.gather(jenga.ready(self.pusher), jenga.ready(self.puller))
        b = jenga.blocks()["blocks"][block]
        ok = math.hypot(b[0], b[1]) > 0.08
        if ok:
            self.removed.append(block)
        return {"block": block, "removed": ok, "now_at": b[:3]}


def log(entry):
    LOG.parent.mkdir(parents=True, exist_ok=True)
    with LOG.open("a") as f:
        f.write(json.dumps(entry) + "\n")
    print(entry)


@app.default
async def main(*, reset: bool = False):
    client = OpenAI()
    async with cloud.client() as server, server.session(record=not jenga_is_sim()):
        pusher, puller = server.arm("pusher"), server.arm("puller")
        for a in (pusher, puller):
            await jenga.enable(a)
        await asyncio.gather(jenga.ready(pusher), jenga.ready(puller))
        if reset:
            jenga.reset_tower()
        game = Game(pusher, puller)
        log({"event": "start", "model": MODEL})
        resp = client.responses.create(model=MODEL, instructions=RULES, tools=TOOLS,
                                       input="The tower is set up. Remove 3 blocks.")
        for turn in range(MAX_TURNS):
            calls = [o for o in resp.output if o.type == "function_call"]
            if not calls:
                log({"turn": turn, "model_says": resp.output_text})
                break
            outputs, done = [], False
            for c in calls:
                args = json.loads(c.arguments or "{}")
                if c.name == "finish":
                    result, done = {"ok": True}, True
                else:
                    result = await getattr(game, c.name)(**args)
                log({"turn": turn, "tool": c.name, "args": args, "result": result})
                outputs.append({"type": "function_call_output", "call_id": c.call_id, "output": json.dumps(result)})
            if done or len(game.removed) == 3 or game.collapsed:
                break
            resp = client.responses.create(model=MODEL, instructions=RULES, tools=TOOLS,
                                           previous_response_id=resp.id, input=outputs)
        log({"event": "end", "removed": game.removed, "pokes": game.pokes, "collapsed": game.collapsed,
             "tokens": getattr(resp, "usage", None) and resp.usage.total_tokens})


def jenga_is_sim():
    return os.environ.get("RUA_LOCAL") == "1"


if __name__ == "__main__":
    app()

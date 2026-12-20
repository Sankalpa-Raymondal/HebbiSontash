"""Reinforcement-learning experiment: learn to play Jenga (block choice + extraction) in MuJoCo.

RULES (official Hasbro instruction sheet): one block per turn; take it only from a level BELOW the highest
completed level (never the top level); place it on top at a right angle to the blocks below; complete a
level of three before starting a new one; the player who makes the tower fall loses. Robot limits on top
(our two SO-101s face each other along x): only blocks whose long axis points along x can be pushed/pulled,
and never the bottom two levels (the pusher would drag on the table).

ENVIRONMENT: the same tower physics as the robot sim (7.5x2.5x1.5 cm, 13 g, mu 0.45, thickness +-0.3 mm
random per game, solver iterations 50, noslip 10). The arms are replaced by two kinematic tools so the sim
runs much faster than real time: a pusher finger (capsule, r 4 mm) and a gripper (weld to the block once
the pusher has pushed it 20 mm out). Placement on top is done kinematically (the block is set on the top
slot), then the tower must stand for 1 s.

POLICY (39 numbers): block choice = argmax of w . [is_middle, height, blocks left in level] over legal
blocks; extraction = linear tanh policy on [1, progress, neighbour drag, drag rate, side drift, height,
push drag]: out-step dx (1..8 mm), dz, dy (+-1 mm), abort (push it back, try another block).
ALGORITHM: OpenAI-style Evolution Strategies (antithetic sampling, rank-normalised returns, Adam),
common random towers per generation. Reward per game: +1 per block removed and stacked, -0.1 per
abandoned block, -3 if the tower falls. A game is up to MAX_TURNS turns.

Run:  uv run --project vendor/rua/examples/mujoco_sim python sim/rl_jenga.py train --minutes 30
      ... rl_jenga.py eval       (trained vs baselines on 30 unseen towers)
      ... rl_jenga.py video      (render the trained policy to media/jenga_rl.mp4)
"""
import json
import math
import multiprocessing as mp
import os
import random
import subprocess
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / "runs/rl"
L, W, H, GAP, MU, TOL = 0.075, 0.025, 0.015, 0.0005, 0.45, 0.0003
LEVELS, MAX_TURNS, DT = 9, 6, 0.002
OFFS = (-(W + GAP), 0.0, W + GAP)
N_FEAT, N_ACT, N_CHOICE = 7, 4, 3
N_PARAM = N_FEAT * N_ACT + N_CHOICE
STEP_S = 0.1  # one policy step = 0.1 s of sim


def build_xml(seed):
    rng = random.Random(seed)
    bodies, eqs, base, thick = [], [], 0.0, {}
    for lvl in range(LEVELS):
        hs = [H + rng.uniform(-TOL, TOL) for _ in range(3)]
        for i, off in enumerate(OFFS):
            n, h = f"b{lvl}_{i}", hs[i]
            thick[n] = h
            ax = lvl % 2 == 0
            x, y = (0.0, off) if ax else (off, 0.0)
            size = f"{L/2} {W/2} {h/2:.6f}" if ax else f"{W/2} {L/2} {h/2:.6f}"
            col = ("0.62 0.42 0.24 1" if ax else "0.93 0.82 0.62 1")
            bodies.append(f'<body name="{n}" pos="{x:.4f} {y:.4f} {base + h/2 + 5e-5:.5f}"><freejoint/>'
                          f'<geom type="box" size="{size}" mass="0.013" rgba="{col}" friction="{MU} 0.005 0.0001" '
                          f'condim="3" priority="1"/></body>')
            eqs.append(f'<weld name="w_{n}" body1="grip" body2="{n}" active="false"/>')
        base += max(hs) + 0.0001
    xml = f"""<mujoco model="jenga_rl">
  <option timestep="{DT}" iterations="50" noslip_iterations="10"/>
  <visual><global offwidth="960" offheight="720"/></visual>
  <worldbody>
    <light pos="0 0 1.2" dir="0 0 -1" diffuse="0.8 0.8 0.8"/>
    <geom name="floor" size="0 0 0.05" type="plane" rgba="0.92 0.92 0.92 1" friction="0.6 0.01 0.001"/>
    <body name="pusher" mocap="true" pos="-0.3 0 0.3">
      <geom type="capsule" size="0.004" fromto="-0.04 0 0 -0.004 0 0" rgba="0.95 0.95 0.92 1" friction="0.45 0.005 0.0001"/>
    </body>
    <body name="grip" mocap="true" pos="0.3 0 0.3">
      <geom type="box" size="0.006 0.016 0.008" rgba="0.95 0.95 0.92 0.35" contype="0" conaffinity="0"/>
    </body>
    {''.join(bodies)}
  </worldbody>
  <equality>{''.join(eqs)}</equality>
</mujoco>"""
    return xml, thick


def quat_yaw(q):
    return math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))


class Game:
    """One Jenga game on a random tower. Levels hold block names; a block keeps its native geometry
    (even-level blocks are long along x in their own frame, odd along y)."""

    def __init__(self, seed, frames=None):
        xml, self.thick = build_xml(seed)
        self.m = mujoco.MjModel.from_xml_string(xml)
        self.d = mujoco.MjData(self.m)
        self.levels = {l: [f"b{l}_{i}" for i in range(3)] for l in range(LEVELS)}
        self.native_x = {n: int(n[1:].split("_")[0]) % 2 == 0 for l in self.levels.values() for n in l}
        self.along_x = dict(self.native_x)  # current world orientation of each block's long axis
        self.slot = {n: int(n.split("_")[1]) for n in self.native_x}
        self.bid = {n: self.m.body(n).id for n in self.native_x}
        self.qadr = {n: self.m.jnt_qposadr[self.m.body_jntadr[self.bid[n]]] for n in self.native_x}
        self.dadr = {n: self.m.jnt_dofadr[self.m.body_jntadr[self.bid[n]]] for n in self.native_x}
        self.eq = {n: self.m.equality(f"w_{n}").id for n in self.native_x}
        self.pm, self.gm = self.m.body("pusher").mocapid[0], self.m.body("grip").mocapid[0]
        self.frames, self.renderer = frames, None
        if frames is not None:
            self.renderer = mujoco.Renderer(self.m, 720, 960)
            self.cam = mujoco.MjvCamera(); self.cam.azimuth, self.cam.elevation, self.cam.distance = -60, -18, 0.55
            self.cam.lookat[:] = [0, 0, 0.08]
        self.sim(1.0)
        self.base = self.pos_all()

    # ---------- physics helpers
    def sim(self, seconds):
        n = int(seconds / DT)
        for k in range(n):
            mujoco.mj_step(self.m, self.d)
            if self.renderer is not None and k % int(1 / 30 / DT) == 0:
                self.renderer.update_scene(self.d, self.cam); self.frames.append(self.renderer.render().copy())

    def pos(self, n):
        return self.d.xpos[self.bid[n]].copy()

    def pos_all(self):
        return {n: self.pos(n) for n in self.native_x}

    def drag(self, ref, exempt):
        worst = 0.0
        for n, p in ref.items():
            if n in exempt:
                continue
            worst = max(worst, float(np.linalg.norm(self.pos(n) - p)))
        return worst

    def collapsed(self, ref, exempt):
        for n, p in ref.items():
            if n in exempt:
                continue
            q = self.pos(n)
            if math.hypot(*(q[:2] - p[:2])) > 0.015 or abs(q[2] - p[2]) > 0.006:
                return True
        return False

    def move_mocap(self, mid, target, seconds):
        start = self.d.mocap_pos[mid].copy(); target = np.asarray(target, float)
        n = max(1, int(seconds / 0.01))
        for k in range(1, n + 1):
            self.d.mocap_pos[mid] = start + (target - start) * k / n
            self.sim(0.01)

    # ---------- rules
    def top(self):
        return max(l for l, b in self.levels.items() if b)

    def legal(self):
        t = self.top()
        highest_complete = t if len(self.levels[t]) == 3 else t - 1
        out = []
        for l in range(2, highest_complete):  # strictly below the highest completed level; robot: not levels 0-1
            for n in self.levels[l]:
                if self.along_x[n]:
                    out.append((l, n))
        return out

    def features_choice(self, l, n):
        return np.array([1.0 if self.slot[n] == 1 else 0.0, l / max(1, self.top()), len(self.levels[l]) / 3.0])

    # ---------- one attempt at one block: push -> grip -> policy pull -> place
    def attempt(self, n, W_pull, ref):
        p0 = self.pos(n)
        yb, zc = p0[1], p0[2]
        # PUSH (scripted, like the robot's pusher): line up behind the block, push the stub 20 mm out
        self.d.mocap_pos[self.pm] = [p0[0] - L / 2 - 0.012, yb, zc]
        self.sim(0.05)
        push_drag, prev = 0.0, 0.0
        for k in range(1, 9):
            self.move_mocap(self.pm, [p0[0] - L / 2 + 0.0025 * k, yb, zc], 0.06)
            if self.collapsed(ref, {n}):
                return "collapse", push_drag
            push_drag = self.drag(ref, {n})
            b = self.pos(n)
            f = np.array([1.0, (b[0] - p0[0]) / L, push_drag / 0.004, (push_drag - prev) / 0.001,
                          (b[1] - yb) / 0.001, (b[2] - zc) / 0.001, push_drag / 0.004])
            prev = push_drag
            if np.tanh(W_pull[3] @ f) > 0.5:  # same abort head as the pull: this block is carrying load
                self.move_mocap(self.pm, [p0[0] - L / 2 - 0.03, yb, zc], 0.1)
                self.d.mocap_pos[self.pm] = [-0.3, 0, 0.3]
                self.sim(0.2)
                return ("collapse" if self.collapsed(ref, {n}) else "abort"), push_drag
        self.move_mocap(self.pm, [p0[0] - L / 2 - 0.03, yb, zc], 0.1)
        self.d.mocap_pos[self.pm] = [-0.3, 0, 0.3]
        # GRIP: weld the kinematic gripper to the block where it is now
        pb = self.pos(n)
        self.d.mocap_pos[self.gm] = pb; self.d.mocap_quat[self.gm] = self.d.xquat[self.bid[n]]
        e = self.eq[n]
        self.m.eq_data[e][:] = 0; self.m.eq_data[e][6] = 1.0; self.m.eq_data[e][10] = 1.0
        self.d.eq_active[e] = 1
        g0 = pb.copy(); prev = self.drag(ref, {n})
        result = "timeout"
        for step in range(40):
            b = self.pos(n)
            out = b[0] - p0[0]
            dr = self.drag(ref, {n})
            f = np.array([1.0, out / L, dr / 0.004, (dr - prev) / 0.001, (b[1] - yb) / 0.001,
                          (b[2] - zc) / 0.001, push_drag / 0.004])
            prev = dr
            a = np.tanh(W_pull @ f)
            if a[3] > 0.5 and out < L:  # ABANDON: slide it back in, release, mark tried
                tgt = self.d.mocap_pos[self.gm].copy(); tgt[0] = g0[0] - 0.012
                self.move_mocap(self.gm, tgt, 0.4)
                self.d.eq_active[e] = 0
                self.d.mocap_pos[self.gm] = [0.3, 0, 0.3]
                self.sim(0.3)
                return ("collapse" if self.collapsed(ref, {n}) else "abort"), push_drag
            dx = 0.001 + 0.0035 * (a[0] + 1)  # 1..8 mm
            dz, dy = 0.001 * a[1], 0.001 * a[2]
            tgt = self.d.mocap_pos[self.gm] + [dx, dy, dz]
            self.move_mocap(self.gm, tgt, STEP_S)
            if self.collapsed(ref, {n}):
                return "collapse", push_drag
            if self.pos(n)[0] - p0[0] > L + 0.006:
                result = "out"
                break
        if result != "out":
            self.d.eq_active[e] = 0; self.d.mocap_pos[self.gm] = [0.3, 0, 0.3]
            return "abort", push_drag
        # PLACE ON TOP (rules: right angle to the level below; complete a level before starting a new one)
        self.d.eq_active[e] = 0; self.d.mocap_pos[self.gm] = [0.3, 0, 0.3]
        lvl0 = int(n[1:].split("_")[0]) if n in self.levels.get(int(n[1:].split("_")[0]), []) else None
        for l, bl in self.levels.items():
            if n in bl:
                bl.remove(n)
        t = self.top()
        if len(self.levels[t]) == 3:
            t += 1; self.levels[t] = []
            want_x = not self.along_x[self.levels[t - 1][0]]
        else:
            want_x = self.along_x[self.levels[t][0]]
        used = {self.slot[b] for b in self.levels[t]}
        s = next(i for i in (1, 0, 2) if i not in used)
        below = self.levels[t - 1]
        top_z = max(self.pos(b)[2] + self.thick[b] / 2 for b in below)
        h = self.thick[n]
        x, y = (0.0, OFFS[s]) if want_x else (OFFS[s], 0.0)
        yaw = 0.0 if want_x == self.native_x[n] else math.pi / 2
        qa, da = self.qadr[n], self.dadr[n]
        self.d.qpos[qa:qa + 3] = [x, y, top_z + h / 2 + 0.0008]
        self.d.qpos[qa + 3:qa + 7] = [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
        self.d.qvel[da:da + 6] = 0
        self.levels[t].append(n); self.slot[n] = s; self.along_x[n] = want_x
        placed = self.pos(n) if False else np.array([x, y, top_z + h / 2])
        self.sim(1.0)  # rules: the tower must stand
        if self.collapsed(ref, {n}) or abs(self.pos(n)[2] - placed[2]) > 0.006:
            return "collapse", push_drag
        return "removed", push_drag

    def play(self, theta, policy="learned"):
        W_pull = theta[:N_FEAT * N_ACT].reshape(N_ACT, N_FEAT)
        w_choice = theta[N_FEAT * N_ACT:]
        removed = aborts = 0
        rng = random.Random(0)
        for turn in range(MAX_TURNS):
            ref = self.pos_all()
            tried = set()
            while True:
                cands = [(l, n) for l, n in self.legal() if n not in tried]
                if not cands:
                    return removed - 0.1 * aborts, dict(removed=removed, aborts=aborts, fell=False, stuck=True)
                if policy == "random":
                    l, n = rng.choice(cands)
                else:
                    l, n = max(cands, key=lambda c: (w_choice @ self.features_choice(*c), c[0]))
                res, _ = self.attempt(n, W_pull, ref)
                if res == "removed":
                    removed += 1
                    break
                if res == "collapse":
                    return removed - 0.1 * aborts - 3.0, dict(removed=removed, aborts=aborts, fell=True, stuck=False)
                aborts += 1; tried.add(n)
                ref = self.pos_all()
        return removed - 0.1 * aborts, dict(removed=removed, aborts=aborts, fell=False, stuck=False)


def scripted_theta():
    """Our hand-written robot strategy as a policy: middle blocks first, 6 mm steps, straight, give up if a
    neighbour is dragged 4 mm (feature 2 = drag/4mm >= 1 -> abort)."""
    th = np.zeros(N_PARAM)
    Wp = th[:N_FEAT * N_ACT].reshape(N_ACT, N_FEAT)
    Wp[0, 0] = math.atanh((0.006 - 0.001) / 0.0035 - 1)   # dx = 6 mm
    Wp[3, 0], Wp[3, 2] = -3.0, 3.6                        # abort when drag >= ~4 mm
    th[N_FEAT * N_ACT:] = [1.0, 0.0, 0.0]                 # prefer middle blocks
    return th


def run_game(args):
    theta, seed, policy = args
    try:
        r, info = Game(seed).play(np.asarray(theta), policy)
    except Exception as e:  # unstable physics counts as a fall
        r, info = -3.0, dict(removed=0, aborts=0, fell=True, stuck=False, error=str(e)[:80])
    return r, info


def train(minutes=30.0, pop=16, sigma=0.3, lr=0.08, towers=2, workers=None):
    OUT.mkdir(parents=True, exist_ok=True)
    workers = workers or max(1, os.cpu_count() - 1)
    rng = np.random.default_rng(0)
    theta = scripted_theta() * 0.5  # start halfway between "do nothing special" and our hand-written strategy
    m, v = np.zeros(N_PARAM), np.zeros(N_PARAM)
    log = (OUT / "train_log.jsonl").open("w")
    t0, gen, best = time.time(), 0, (-1e9, theta.copy())
    with mp.Pool(workers) as pool:
        while time.time() - t0 < minutes * 60:
            eps = rng.standard_normal((pop // 2, N_PARAM)); eps = np.concatenate([eps, -eps])
            seeds = [int(s) for s in rng.integers(1000, 10**6, towers)]
            jobs = [(theta + sigma * e, s, "learned") for e in eps for s in seeds]
            jobs += [(theta, s, "learned") for s in seeds]  # the current policy itself, same towers
            res = pool.map(run_game, jobs)
            R = np.array([r for r, _ in res[:pop * towers]]).reshape(pop, towers).mean(1)
            cur = [r for r, _ in res[pop * towers:]]
            ranks = np.empty(pop); ranks[np.argsort(R)] = np.arange(pop); ranks = ranks / (pop - 1) - 0.5
            g = (ranks @ eps) / (pop * sigma)
            gen += 1
            m = 0.9 * m + 0.1 * g; v = 0.999 * v + 0.001 * g * g
            theta = theta + lr * (m / (1 - 0.9 ** gen)) / (np.sqrt(v / (1 - 0.999 ** gen)) + 1e-8)
            infos = [i for _, i in res]
            rec = dict(gen=gen, t_min=round((time.time() - t0) / 60, 2), pop_mean=round(float(R.mean()), 3),
                       pop_best=round(float(R.max()), 3), current=round(float(np.mean(cur)), 3),
                       removed_mean=round(float(np.mean([i["removed"] for i in infos])), 3),
                       fell_rate=round(float(np.mean([i["fell"] for i in infos])), 3),
                       games=len(jobs))
            log.write(json.dumps(rec) + "\n"); log.flush()
            print(rec, flush=True)
            if R.mean() > best[0]:
                best = (float(R.mean()), theta.copy())
            np.save(OUT / "theta_last.npy", theta)
            np.save(OUT / "theta_best.npy", best[1])
    return theta


def evaluate(n=30, workers=None):
    workers = workers or max(1, os.cpu_count() - 1)
    seeds = list(range(9000, 9000 + n))  # towers never seen in training
    learned, best = np.load(OUT / "theta_last.npy"), np.load(OUT / "theta_best.npy")
    out = {}
    with mp.Pool(workers) as pool:
        for name, th, pol in (("random", np.zeros(N_PARAM), "random"), ("scripted (our robot strategy)", scripted_theta(), "learned"),
                              ("RL (last generation)", learned, "learned"), ("RL (best generation)", best, "learned")):
            res = pool.map(run_game, [(th, s, pol) for s in seeds])
            out[name] = dict(mean_reward=round(float(np.mean([r for r, _ in res])), 3),
                             blocks_per_game=round(float(np.mean([i["removed"] for _, i in res])), 2),
                             tower_fell=f"{100 * np.mean([i['fell'] for _, i in res]):.0f}%",
                             aborts_per_game=round(float(np.mean([i["aborts"] for _, i in res])), 2),
                             three_or_more=f"{100 * np.mean([i['removed'] >= 3 for _, i in res]):.0f}%")
            print(name, out[name], flush=True)
    (OUT / "eval.json").write_text(json.dumps(out, indent=1))
    return out


def find_seed():
    th = np.load(OUT / "theta_last.npy")
    with mp.Pool(max(1, os.cpu_count() - 1)) as pool:
        res = pool.map(run_game, [(th, s, "learned") for s in range(9000, 9030)])
    return max(range(30), key=lambda k: (res[k][1]["removed"], -res[k][1]["aborts"])) + 9000


def video(seed=9001, path=ROOT / "media/jenga_rl.mp4"):
    frames = []
    g = Game(seed, frames=frames)
    r, info = g.play(np.load(OUT / "theta_last.npy"))
    print("video game:", r, info)
    h, w = frames[0].shape[:2]
    ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{w}x{h}",
                           "-r", "30", "-i", "-", "-pix_fmt", "yuv420p", str(path)], stdin=subprocess.PIPE)
    for f in frames:
        ff.stdin.write(f.tobytes())
    ff.stdin.close(); ff.wait()
    print("wrote", path)


if __name__ == "__main__":
    cmd = sys.argv[1] if len(sys.argv) > 1 else "train"
    if cmd == "train":
        train(float(sys.argv[sys.argv.index("--minutes") + 1]) if "--minutes" in sys.argv else 30.0)
    elif cmd == "eval":
        evaluate()
    elif cmd == "video":
        video(int(sys.argv[2]) if len(sys.argv) > 2 else 9001)
    elif cmd == "bestseed":
        print(find_seed())
    elif cmd == "speed":
        t = time.time(); r, i = run_game((scripted_theta(), 123, "learned")); print("scripted game", r, i, f"{time.time()-t:.1f}s")

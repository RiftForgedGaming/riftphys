# SPDX-License-Identifier: Apache-2.0
"""The OpenArm in RiftPhys against MuJoCo (docs/ROBOT_ARM.md).

  python openarm_mujoco.py make DIR     # arm.json, heavy.json, cases.json
  riftphys-openarm DIR/arm.json DIR/cases.json DIR/rift.json [--iters 96,6]
  python openarm_mujoco.py run DIR      # mj_rk4.json (the reference), mj_euler.json, mj_heavy.json
  python openarm_mujoco.py score DIR
"""
import json
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np

import openarm_arm as oa

HZ, SUB, N, G = 240, 8, oa.N, oa.G
MOTOR = ["DM8009", "DM8009", "DM4340", "DM4340", "DM4310", "DM4310", "DM4310"]
KP, KD = [60, 60, 40, 40, 10, 10, 10], [3, 3, 2, 2, 0.3, 0.3, 0.3]
AT = (HZ // 2, HZ)  # A2's two times


def motors():
    root = ET.parse(os.path.join(oa.DATA, "model", "v1", "components", "common.xml")).getroot()
    get = lambda m: next(d for d in root.iter("default") if d.get("class") == "motor_" + m)
    j = [get(m).find("joint") for m in MOTOR]
    col = lambda k: [float(x.get(k)) for x in j]
    return col("armature"), col("damping"), col("frictionloss"), [float(get(m).find("position").get("forcerange").split()[1]) for m in MOTOR]


def export(arm):
    """The arm at its zero pose in world axes: each joint's point and axis, and each link about its joint's point."""
    R, p, out = arm["base"], np.zeros(3), {"point": [], "axis": [], "links": []}
    for j in arm["joints"]:
        p = p + R @ j["p"]
        R = R @ j["R"]
        m = sum(b[0] for b in j["bodies"])
        c = sum(b[0] * b[1] for b in j["bodies"]) / m
        i = sum(b[2] + b[0] * ((b[1] - c) @ (b[1] - c) * np.eye(3) - np.outer(b[1] - c, b[1] - c)) for b in j["bodies"])
        out["point"].append(p.tolist())
        out["axis"].append((R @ j["axis"]).tolist())
        out["links"].append({"m": m, "c": (R @ c).tolist(), "i": (R @ i @ R.T).tolist()})
    out["ia"], out["fv"], out["fc"], out["limit"] = motors()
    return out | {"kp": KP, "kd": KD}


def step(q0, q1, s):
    """Minimum-jerk step over one second at times s: position, speed, acceleration."""
    s, d = s[:, None], (q1 - q0)
    return q0 + d * (10 * s**3 - 15 * s**4 + 6 * s**5), d * (30 * s**2 - 60 * s**3 + 30 * s**4), d * (60 * s - 180 * s**2 + 120 * s**3)


def make(out, seed=20261214):
    arm = oa.load()
    a = export(arm)
    json.dump(a, open(f"{out}/arm.json", "w"))
    heavy = json.loads(json.dumps(a))
    for l in heavy["links"]:
        l["m"] *= 1.05
        l["i"] = (1.05 * np.array(l["i"])).tolist()
    json.dump(heavy, open(f"{out}/heavy.json", "w"))
    lim = {j.get("name"): j.find("limit") for j in ET.parse(os.path.join(oa.DATA, "model", "v1.urdf")).getroot().findall("joint")}
    lo, hi = (np.array([float(lim[f"openarm_left_joint{k}"].get(e)) for k in range(1, N + 1)]) for e in ("lower", "upper"))
    mid, half = (lo + hi) / 2, 0.8 * (hi - lo) / 2
    rng = np.random.default_rng(int(seed))
    pick = lambda: rng.uniform(mid - half, mid + half)
    near = lambda q: np.clip(q + rng.uniform(-1, 1, N), mid - half, mid + half)  # up to 1 rad
    g, fv, fc, ia, top = [0, 0, -G], np.array(a["fv"]), np.array(a["fc"]), np.array(a["ia"]), np.array(a["limit"])
    z = np.zeros((1, N))
    accel, blind, loop = [], [], []
    for _ in range(100):
        q, t = pick(), rng.uniform(-1, 1, N) * top / 2
        M = np.stack([oa.torque(arm, q[None], z, e[None], [0, 0, 0])[0] for e in np.eye(N)], 1) + np.diag(ia)
        accel.append({"q": q.tolist(), "torque": t.tolist(), "exact": np.linalg.solve(M, t - oa.torque(arm, q[None], z, z, g)[0]).tolist()})
    peak = np.zeros(N)
    for _ in range(200):
        q0 = pick()
        q, qd, qdd = step(q0, near(q0), (np.arange(HZ) + 0.5) / HZ)
        t = oa.torque(arm, q, qd, qdd, g) + ia * qdd + fv * qd + fc * np.sign(qd)
        peak = np.maximum(peak, np.abs(t).max(0))
        blind.append({"q": q0.tolist(), "torque": t.tolist()})
    for _ in range(20):
        q0, qs, qds = pick(), [], []
        start = q0
        for _ in range(10):
            q1 = near(q0)
            q, qd, _ = step(q0, q1, np.arange(HZ) / HZ)
            qs, qds, q0 = qs + q.tolist(), qds + qd.tolist(), q1
        loop.append({"q": start.tolist(), "ref": qs, "refd": qds})
    json.dump({"accel": accel, "blind": blind, "loop": loop}, open(f"{out}/cases.json", "w"))
    print("largest blind torque, N m:", peak.round(1), "motor limits", top)


def mjcf(a, hz, integrator):
    v = lambda x: " ".join(f"{e:.12g}" for e in x)
    body, p0 = "", np.zeros(3)
    for k, l in enumerate(a["links"]):
        i = np.array(l["i"])
        body += (f'<body name="b{k}" pos="{v(np.array(a["point"][k]) - p0)}"><joint type="hinge" axis="{v(a["axis"][k])}" armature="{a["ia"][k]}" '
                 f'damping="{a["fv"][k]}" frictionloss="{a["fc"][k]}" solreffriction="0.00833 1" solimpfriction="0.99 0.99 0.001 0.5 2"/>'
                 f'<inertial pos="{v(l["c"])}" mass="{l["m"]:.12g}" fullinertia="{v([i[0, 0], i[1, 1], i[2, 2], i[0, 1], i[0, 2], i[1, 2]])}"/>')
        p0 = np.array(a["point"][k])
    return (f'<mujoco><compiler angle="radian"/><option timestep="{1 / hz:.12g}" gravity="0 0 {-G}" integrator="{integrator}"/>'
            f'<worldbody>{body}{"</body>" * N}</worldbody></mujoco>')


def mujoco_run(a, cases, sub, integrator, out, loops=True):
    import mujoco
    model = mujoco.MjModel.from_xml_string(mjcf(a, HZ * sub, integrator))
    d, arm, top = mujoco.MjData(model), oa.load(), np.array(a["limit"])
    z = np.zeros((1, N))

    def begin(q):
        mujoco.mj_resetData(model, d)
        d.qpos[:] = q

    def step_(t):
        d.qfrc_applied[:] = t
        for _ in range(sub):
            mujoco.mj_step(model, d)
        if not np.isfinite(d.qpos).all() or any(w.number for w in d.warning):
            raise SystemExit("MuJoCo blew up")

    res = {"blind": [], "loop": []}
    for w in cases["blind"]:
        begin(w["q"])
        p = []
        for n, t in enumerate(w["torque"]):
            step_(t)
            if n + 1 in AT:
                p.append(d.qpos.tolist())
        res["blind"].append(p)
    for w in cases["loop"] if loops else []:
        begin(w["q"])
        p = []
        for r, rd in zip(w["ref"], w["refd"]):
            g = oa.torque(arm, d.qpos[None].copy(), z, z, [0, 0, -G])[0]
            step_(np.clip(np.array(KP) * (r - d.qpos) + np.array(KD) * (rd - d.qvel) + g, -top, top))
            mujoco.mj_kinematics(model, d)
            mujoco.mj_comPos(model, d)
            p.append(d.xipos[N].tolist())
        res["loop"].append(p)
    json.dump(res, open(out, "w"))
    print("wrote", out, flush=True)


def run(out):
    load = lambda f: json.load(open(f"{out}/{f}"))
    c = load("cases.json")
    mujoco_run(load("arm.json"), c, SUB, "RK4", f"{out}/mj_rk4.json")
    mujoco_run(load("arm.json"), c, 1, "Euler", f"{out}/mj_euler.json")
    mujoco_run(load("heavy.json"), c, SUB, "RK4", f"{out}/mj_heavy.json", loops=False)


def score(out):
    load = lambda f: json.load(open(f"{out}/{f}"))
    c, ref = load("cases.json"), load("mj_rk4.json")
    rb, rl, q0 = np.array(ref["blind"]), np.array(ref["loop"]), np.array([w["q"] for w in c["blind"]])[:, None]
    exact = np.array([w["exact"] for w in c["accel"]])
    moved = np.sqrt(((rb - q0) ** 2).mean((0, 2)))
    print(f"the joints moved {np.degrees(moved).round(2)} deg RMS at 0.5 and 1.0 s; the hand's path is {np.linalg.norm(np.diff(rl, axis=1), axis=2).sum(1).mean():.2f} m a sequence")
    word = lambda ok: "passes" if ok else "FAILS"
    for f in ("rift.json", "rift_16.json", "mj_euler.json", "rift_heavy.json", "mj_heavy.json"):
        if not os.path.exists(f"{out}/{f}"):
            continue
        r = load(f)
        print(f"\n{f}")
        if "accel" in r:
            e = (np.abs(np.array(r["accel"], float) - exact) / np.abs(exact).max(1, keepdims=True)).max()
            print(f"  A1 worst acceleration error {e:.3%} (limit 2%) -> {word(e <= 0.02)}")
        b = np.array(r["blind"], float)
        e = np.sqrt(((b - rb) ** 2).mean((0, 2)))
        print(f"  A2 joint error {np.degrees(e).round(3)} deg, {(e / moved * 100).round(2)}% of the motion (limit 2%) -> {word((e <= 0.02 * moved).all())}")
        print(f"     per joint at 1 s, deg: {np.degrees(np.sqrt(((b - rb)[:, 1] ** 2).mean(0))).round(3)}; worst single {np.degrees(np.abs(b - rb).max()):.2f}")
        if r["loop"]:
            e = np.linalg.norm(np.array(r["loop"], float) - rl, axis=2) * 1000
            gap = r.get("gap", 0.0)
            ok = np.sqrt((e**2).mean()) <= 1 and e.max() <= 5 and gap <= 1e-4
            print(f"  A3 hand {np.sqrt((e**2).mean()):.3f} mm RMS, {e.max():.3f} mm at worst (limits 1 and 5); joint gap {gap * 1000:.4f} mm (limit 0.1) -> {word(ok)}")


if __name__ == "__main__":
    {"make": make, "run": run, "score": score}[sys.argv[1]](*sys.argv[2:])

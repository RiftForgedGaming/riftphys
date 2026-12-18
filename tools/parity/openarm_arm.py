# SPDX-License-Identifier: Apache-2.0
"""OpenArm V1's left arm for docs/ROBOT_ARM.md: the published model and its rigid-body equations (numpy only).

  python openarm_arm.py check    # the equations against MuJoCo on Enactic's own MJCF (needs mujoco)

The arm comes from Enactic's v1.urdf. The gripper is welded at FINGER metres open and keeps its mass.
"""
import os
import re
import sys
import xml.etree.ElementTree as ET

import numpy as np

DATA = os.environ.get("OPENARM_DATA") or "parity-data/openarm"
G = 9.81
FINGER = 0.022  # half open
N = 7


def rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]])


def load(path=None):
    """{base: rotation of the arm's mount, joints: 7 x {R, p (in the parent), axis, bodies: [(m, centre, I)]}}."""
    root = ET.parse(path or os.path.join(DATA, "model", "v1.urdf")).getroot()
    vec = lambda e, k: np.array([float(x) for x in e.get(k).split()])

    def body(name):
        i = next(l for l in root.findall("link") if l.get("name") == name).find("inertial")
        t = i.find("inertia")
        ixx, iyy, izz, ixy, ixz, iyz = (float(t.get(k)) for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz"))
        o = i.find("origin")
        R = rpy(*vec(o, "rpy")) if o.get("rpy") else np.eye(3)
        return float(i.find("mass").get("value")), vec(o, "xyz"), R @ np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]]) @ R.T

    js = {j.get("name"): j for j in root.findall("joint")}
    place = lambda n: (rpy(*vec(js[n].find("origin"), "rpy")), vec(js[n].find("origin"), "xyz"))
    joints = []
    for k in range(1, N + 1):
        n = f"openarm_left_joint{k}"
        R, p = place(n)
        joints.append({"R": R, "p": p, "axis": vec(js[n].find("axis"), "xyz"), "bodies": [body(f"openarm_left_link{k}")]})
    _, hand = place("openarm_left_hand_joint")
    joints[-1]["bodies"].append((lambda m, c, i: (m, c + hand, i))(*body("openarm_left_hand")))
    for n, link in (("openarm_left_finger_joint1", "openarm_left_right_finger"), ("openarm_left_finger_joint2", "openarm_left_left_finger")):
        m, c, i = body(link)
        joints[-1]["bodies"].append((m, hand + place(n)[1] + FINGER * vec(js[n].find("axis"), "xyz") + c, i))
    return {"base": place("openarm_left_link0_mount_joint")[0], "joints": joints}


def torque(arm, q, qd, qdd, g):
    """Joint torques (samples x 7) by Newton-Euler; g is gravity in the world frame."""
    n = len(q)
    cross = np.cross
    w, wd = np.zeros((n, 3)), np.zeros((n, 3))
    a = np.tile(-arm["base"].T @ np.asarray(g, float), (n, 1))
    turns, fs, ms = [], [], []
    for k, j in enumerate(arm["joints"]):
        a = a + cross(wd, j["p"]) + cross(w, cross(w, j["p"]))
        x = j["axis"]
        K = np.array([[0, -x[2], x[1]], [x[2], 0, -x[0]], [-x[1], x[0], 0]])
        s, c = np.sin(q[:, k])[:, None, None], np.cos(q[:, k])[:, None, None]
        R = j["R"] @ (np.eye(3) + s * K + (1 - c) * (K @ K))  # this link's axes, in the parent
        turns.append(R)
        down = lambda v: np.einsum("nji,nj->ni", R, v)
        w, wd, a = down(w), down(wd), down(a)
        wd = wd + x * qdd[:, k:k + 1] + cross(w, x * qd[:, k:k + 1])
        w = w + x * qd[:, k:k + 1]
        F, M = np.zeros((n, 3)), np.zeros((n, 3))
        for m, c, i in j["bodies"]:
            f = m * (a + cross(wd, c) + cross(w, cross(w, c)))
            F += f
            M += cross(c, f) + wd @ i.T + cross(w, w @ i.T)
        fs.append(F)
        ms.append(M)
    out = np.zeros((n, N))
    f, m = np.zeros((n, 3)), np.zeros((n, 3))
    for k in reversed(range(N)):
        if k < N - 1:
            R = turns[k + 1]
            f = np.einsum("nij,nj->ni", R, f)
            m = np.einsum("nij,nj->ni", R, m) + cross(arm["joints"][k + 1]["p"], f)
        f, m = f + fs[k], m + ms[k]
        out[:, k] = m @ arm["joints"][k]["axis"]
    return out


def check():
    """Against mj_inverse on Enactic's own left_arm.xml: a different file and a different program."""
    import mujoco
    v1 = os.path.join(DATA, "model", "v1", "components")
    arm_xml = ET.parse(os.path.join(v1, "left_arm.xml")).getroot()
    for e in list(arm_xml.iter()):
        for c in list(e):
            if c.tag == "geom":
                e.remove(c)
    inner = "".join(ET.tostring(c, encoding="unicode") for c in arm_xml)
    assembly = open(os.path.join(DATA, "model", "v1", "pedestal", "assembly.xml"), encoding="utf-8").read()
    quat = re.search(r'name="openarm_left_link0"[^>]*quat="([^"]+)"', assembly).group(1)
    common = ET.tostring(ET.parse(os.path.join(v1, "common.xml")).getroot().find("default"), encoding="unicode")
    common = re.sub(r'(armature|damping|frictionloss)="[^"]*"', "", re.sub(r' material="[^"]*"', "", common))
    model = mujoco.MjModel.from_xml_string(
        f'<mujoco><compiler angle="radian"/><option gravity="0 0 {-G}"/>{common}<worldbody><body quat="{quat}">{inner}</body></worldbody></mujoco>')
    d = mujoco.MjData(model)
    assert model.nv == N + 2, model.nv
    rng = np.random.default_rng(1)
    q, qd, qdd = rng.uniform(-1.5, 1.5, (300, N)), rng.uniform(-2, 2, (300, N)), rng.uniform(-8, 8, (300, N))
    mine, theirs = torque(load(), q, qd, qdd, [0, 0, -G]), np.zeros((300, N))
    for k in range(300):
        d.qpos[:] = np.r_[q[k], FINGER, FINGER]
        d.qvel[:], d.qacc[:] = np.r_[qd[k], 0, 0], np.r_[qdd[k], 0, 0]
        d.qfrc_constraint[:] = 0
        model.opt.disableflags = mujoco.mjtDisableBit.mjDSBL_CONSTRAINT
        mujoco.mj_inverse(model, d)
        theirs[k] = d.qfrc_inverse[:N]
    rel = np.abs(mine - theirs).max(0) / np.abs(theirs).max(0)
    ok = rel.max() < 1e-3  # the two files round the same numbers differently
    print(f"equations against mj_inverse on Enactic's MJCF: worst difference per joint {rel} (limit 1e-3) -> {'passes' if ok else 'FAILS'}")
    print(f"largest gravity torque, N m: {np.abs(torque(load(), q, 0 * q, 0 * q, [0, 0, -G])).max(0).round(2)}")
    return ok


if __name__ == "__main__":
    sys.exit(0 if check() else 1)

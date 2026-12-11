"""Simulación a paso fijo + escenarios deterministas + telemetría."""
from __future__ import annotations

import math
import os
import numpy as np

from lab.core import mathx as mx
from lab.core.brain import CatInput
from lab.core.cat import Cat
from lab.core.legs import STANCE, SWING, AIR
from lab.rig.gltf_loader import load_skeleton
from lab.world.rooms import build_lab

MAIN_BONES = None


def make(seed=1):
    sk = load_skeleton()
    world, spawns = build_lab()
    cat = Cat(sk, world, seed=seed)
    return cat, world, spawns


class FixedStepper:
    """Acumulador: la simulación nunca ve el dt de render (C16)."""

    def __init__(self, cat):
        self.cat = cat
        self.acc = 0.0
        self.pending_jump = False
        self.pending_sit = False

    def advance(self, frame_dt, inp: CatInput):
        self.acc += min(frame_dt, 0.25)
        self.pending_jump |= inp.jump
        self.pending_sit |= inp.sit
        n = 0
        while self.acc >= self.cat.p.dt:
            i = CatInput(move=inp.move, mode=inp.mode, jump=self.pending_jump, sit=self.pending_sit)
            self.pending_jump = self.pending_sit = False
            self.cat.step(i)
            self.acc -= self.cat.p.dt
            n += 1
        return n


# --------------------------------------------------------------------- escenarios
def load_scenario(path):
    import yaml

    with open(path) as f:
        return yaml.safe_load(f)


def input_at(scn, t):
    """Segmentos: {t0, t1, move:[x,z] | heading_deg, mode} y eventos {t, jump|sit}."""
    move = np.zeros(2)
    mode = "walk"
    for seg in scn.get("segments", []):
        if seg["t0"] <= t < seg["t1"]:
            if "heading_deg" in seg:
                a = math.radians(seg["heading_deg"])
                move = np.array([math.sin(a), math.cos(a)]) * seg.get("mag", 1.0)
            else:
                move = np.array(seg.get("move", [0, 0]), float)
            mode = seg.get("mode", "walk")
    return move, mode


class ScenarioInput:
    """Translate the YAML timeline into one input per simulation tick."""

    def __init__(self, scenario):
        self.scenario = scenario
        self.events = sorted(scenario.get("events", []), key=lambda e: e["t"])
        self.index = 0

    def at(self, t):
        move, mode = input_at(self.scenario, t)
        jump = sit = False
        while self.index < len(self.events) and self.events[self.index]["t"] <= t:
            jump |= bool(self.events[self.index].get("jump"))
            sit |= bool(self.events[self.index].get("sit"))
            self.index += 1
        return CatInput(move=move, mode=mode, jump=jump, sit=sit)


class Telemetry:
    def __init__(self, cat):
        self.cat = cat
        self.rows = []
        self.contacts = []
        self.thorax = []
        self.min_sdf = []
        self.paw_err = []
        self.reach_viol = 0
        self.joint_pen = []
        self.slip = []
        self._plant = {}

    def sample(self, t, skeleton_every=4, k=0):
        c = self.cat
        b = c.body
        C, R = b.sphere_centers()
        if b.grounded:
            d = c.world.sdf(C) - R
            self.min_sdf.append(float(d.min()))
        self.thorax.append((t, *c.pose.thorax.pos))
        self.contacts.append([1 if l.state == STANCE else 0 for l in c.gait.legs])
        for l in c.gait.legs:
            if l.state == STANCE:
                key = l.d.name
                if key not in self._plant or self._plant[key][0] is not l.plant_pos:
                    self._plant[key] = (l.plant_pos, l.foot.copy())
                self.slip.append(float(np.linalg.norm(l.foot - l.plant_pos)))
            else:
                self._plant.pop(l.d.name, None)
        if k % skeleton_every == 0:
            Gt, _ = c.skeleton()
            self.reach_viol += c.pose.reach_violations
            self.paw_err.extend(l.paw_error for l in c.gait.legs if l.state == STANCE)
            idx = [c.sk.index[n] for n in KEY_JOINTS if n in c.sk.index]
            self.joint_pen.append(float(c.world.sdf(Gt[idx]).min()))
        self.rows.append(dict(t=t, state=c.brain.state, x=b.pos[0], y=b.pos[1], z=b.pos[2], yaw=b.yaw,
                              speed=b.speed, gait_trot=c.gait.w_trot, gait_gallop=c.gait.w_gallop,
                              freq=c.gait.freq, duty=c.gait.duty, crouch=b.crouch,
                              ty=c.pose.thorax.pos[1], py=c.pose.pelvis.pos[1]))

    def metrics(self):
        th = np.array(self.thorax)
        out = {}
        if len(th) > 10:
            dt = th[1, 0] - th[0, 0]
            p = th[:, 1:]
            j = np.diff(p, n=3, axis=0) / dt ** 3
            out["jerk_torax_rms"] = float(np.sqrt((np.linalg.norm(j, axis=1) ** 2).mean()))
        out["penetracion_max_mm"] = float(max(0.0, -min(self.min_sdf)) * 1000) if self.min_sdf else 0.0
        out["articulaciones_dentro_mm"] = float(max(0.0, -min(self.joint_pen)) * 1000) if self.joint_pen else 0.0
        pe = np.array(self.paw_err) if self.paw_err else np.zeros(1)
        out["desliz_visual_mediana_mm"] = float(np.median(pe) * 1000)
        out["desliz_visual_p99_mm"] = float(np.percentile(pe, 99) * 1000)
        sl = np.array(self.slip) if self.slip else np.zeros(1)
        out["desliz_pie_max_mm"] = float(sl.max() * 1000)
        out["violaciones_alcance"] = int(self.reach_viol)
        out["caidas_no_pedidas"] = int(self.cat.unrequested_falls)
        out["saltos_pedidos"] = int(self.cat.brain.jumps_requested)
        out["saltos_ok"] = int(self.cat.brain.jumps_ok)
        return out


KEY_JOINTS = ["spine", "spine.002", "spine.004", "spine.006", "upper_arm.L", "forearm.L", "hand.L",
              "upper_arm.R", "forearm.R", "hand.R", "thigh.L", "shin.L", "foot.L", "thigh.R", "shin.R", "foot.R",
              "tail.003", "tail.004", "tail.005"]


def run_scenario(scn, cat=None, spawns=None, record=True, frame_dt=None, skeleton_every=4):
    if cat is None:
        cat, _, spawns = make(seed=scn.get("seed", 1))
    pos, yaw = spawns[scn["spawn"]]
    cat.spawn(pos, yaw)
    tel = Telemetry(cat)
    T = scn["duration"]
    timeline = ScenarioInput(scn)
    dt = cat.p.dt
    n = int(round(T / dt))
    trace = []
    for k in range(n):
        t = k * dt
        cat.step(timeline.at(t))
        if record:
            tel.sample(t, skeleton_every=skeleton_every, k=k)
        trace.append(cat.body.pos.copy())
    return cat, tel, np.array(trace)

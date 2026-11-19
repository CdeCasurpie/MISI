"""Cat: orquesta Brain → MotionPlanner → BodyController → GaitEngine → PoseSolver a paso fijo."""
from __future__ import annotations

import math
import numpy as np

from lab.core import mathx as mx
from lab.core.params import Params, build_cat_desc
from lab.core.body import BodyController
from lab.core.legs import GaitEngine, AIR, STANCE
from lab.core.pose import PoseSolver
from lab.core.brain import Brain, CatInput, AIR as S_AIR
from lab.core.motion import edge_speed_limit


class Cat:
    def __init__(self, skeleton, world, params: Params = None, seed=1):
        self.p = params or Params()
        self.sk = skeleton
        self.world = world
        self.desc = build_cat_desc(skeleton, self.p)
        self.body = BodyController(self.desc, self.p, world)
        self.gait = GaitEngine(self.desc, self.p, world, rng_seed=seed)
        self.pose = PoseSolver(self.desc, self.p, skeleton, world)
        self.brain = Brain(self.p)
        self.t = 0.0
        self.events = []
        self.unrequested_falls = 0

    def spawn(self, pos, yaw):
        self.body.teleport(pos, yaw)
        self.pose.reset(self.body)
        self.gait.reset(self.pose)
        self.brain.state = "idle"
        self.brain.sitting = False
        self.brain.sit_w = 0.0
        # dejar que las alturas converjan
        for _ in range(30):
            self.step(CatInput())

    def step(self, inp: CatInput):
        dt = self.p.dt
        self.t += dt
        self.events = []
        b, g, ps, br = self.body, self.gait, self.pose, self.brain
        br.update(dt, inp, self)
        # despegue
        if br.takeoff is not None:
            b.yaw = br.takeoff.yaw
            b.start_jump(br.takeoff)
            g.set_air()
            self.events.append("takeoff")
        # instinto de borde
        limit = None
        br.edge_dist = None
        if b.grounded and b.jump is None:
            limit, edist = edge_speed_limit(self.world, b, self.desc, self.p)
            if limit is not None and limit < br.speed_des:
                br.edge_dist = edist
            if g.no_support:
                limit = 0.0
        g.frozen = br.state in ("jump_prep",) or br.sit_w > 0.3
        if br.state == "jump_prep" and br.plan is not None:
            # cargar el peso hacia atrás hasta el punto de despegue planificado
            dlt = br.plan.start - b.pos
            b.pos[0] += dlt[0] * min(1.0, dt * 9)
            b.pos[2] += dlt[2] * min(1.0, dt * 9)
        b.update(dt, br.speed_des, br.heading_des, br.crouch, speed_limit=limit, accel=br.accel)
        for ev in b.events:
            if ev == "fall":
                if br.state != S_AIR:
                    self.unrequested_falls += 1
                g.set_air()
                self.events.append("fall")
            elif isinstance(ev, tuple) and ev[0] == "land":
                ps.update_xz(dt, b)
                g.land(ps)
                br.on_land(ev[1])
                self.events.append("land")
        ps.update_xz(dt, b)
        if any(l.state == AIR for l in g.legs) and b.grounded and br.state not in ("land",):
            g.land(ps, delay_hind=0.0)
        if b.grounded:
            g.update(dt, b, ps)
        else:
            self._air_legs(dt)
        ps.update_heights(dt, b, g, br)
        ps.update_secondary(dt, b, g, br)
        self.events.extend(g.events)

    def _air_legs(self, dt):
        """Patas en el aire: delanteras se estiran hacia el destino, traseras se recogen al final."""
        b, ps = self.body, self.pose
        jp = b.jump
        u = 0.5
        if jp is not None:
            t = (b.pos - jp.start)
            horiz = math.hypot(t[0], t[2])
            total = max(1e-3, math.hypot(jp.end[0] - jp.start[0], jp.end[2] - jp.start[2]))
            u = mx.clamp(horiz / total, 0.0, 1.0)
        for leg in self.gait.legs:
            a = ps.anchor(leg.d.anchor)
            R = mx.ry(a.yaw)
            j = a.pos + R @ leg.d.joint_off
            if leg.d.front:
                tuck = np.array([0.0, -0.10, 0.035])
                reach = np.array([0.0, -0.16, 0.10])
                off = tuck + (reach - tuck) * mx.smoothstep(0.35, 0.8, u)
            else:
                ext = np.array([0.0, -0.15, -0.13])
                tuck = np.array([0.0, -0.15, 0.02])
                off = ext + (tuck - ext) * mx.smoothstep(0.3, 0.85, u)
            off[0] = leg.d.joint_off[0] * 0.1
            target = j + R @ off - mx.UP * leg.d.paw_h
            leg.foot = leg.foot + (target - leg.foot) * min(1.0, dt * 32)
            leg.state = AIR

    # ------------------------------------------------------------- salida
    def skeleton(self):
        return self.pose.build(self.gait, self.brain)

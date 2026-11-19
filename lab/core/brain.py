"""Brain: HFSM de comportamiento + intención (C14). No mueve nada directamente: produce objetivos."""
from __future__ import annotations

from dataclasses import dataclass, field
import math
import numpy as np

from lab.core import mathx as mx
from lab.core.motion import plan_jump

IDLE, LOCOMOTE, EDGE, JUMP_PREP, AIR, LAND, SIT, FALL = (
    "idle", "locomote", "edge_inspect", "jump_prep", "airborne", "land", "sit", "fall")


@dataclass
class CatInput:
    move: np.ndarray = field(default_factory=lambda: np.zeros(2))   # dirección deseada en el mundo (x, z), |m| <= 1
    mode: str = "walk"            # walk | run | sneak
    jump: bool = False            # flanco (pulsación)
    sit: bool = False             # flanco (pulsación): sentarse / levantarse


class Brain:
    def __init__(self, p):
        self.p = p
        self.state = IDLE
        self.timer = 0.0
        self.sitting = False
        self.sit_w = 0.0
        self.plan = None
        self.takeoff = None
        self.refused = 0.0
        # salidas
        self.speed_des = 0.0
        self.heading_des = None
        self.accel = p.accel
        self.crouch = 1.0
        self.look_yaw = None
        self.look_pitch = 0.05
        self.focus = 0.0
        self.tail_raise = 1.0
        self.arch = -1.0
        self.edge_dist = None
        self.ready_plan = None          # plan de salto precalculado (se piensa ANTES de pulsar)
        self.ready_pos = None
        self.ready_age = 9.0
        self._replan = 0.0
        self.anticipating = False
        self.jumps_requested = 0
        self.jumps_ok = 0

    def update(self, dt, inp: CatInput, cat):
        p = self.p
        body = cat.body
        self.takeoff = None
        self.refused = max(0.0, self.refused - dt)
        m = np.asarray(inp.move, float)
        mag = float(np.linalg.norm(m))
        speeds = {"walk": p.speed_walk, "run": p.speed_run, "sneak": p.speed_sneak}
        want_speed = speeds.get(inp.mode, p.speed_walk) * min(1.0, mag) if mag > 0.1 else 0.0
        want_heading = math.atan2(m[0], m[1]) if mag > 0.1 else None

        # --------------------------------------------------- estados aéreos
        if self.state in (JUMP_PREP,):
            # carga muy breve (el plan ya estaba pensado): agacharse un instante y despegar
            self.timer -= dt
            self.speed_des, self.heading_des = 0.0, None
            self.crouch = 0.74
            self.arch = 0.6
            self.focus = 1.0
            self.tail_raise = 0.4
            self._look_at(cat, self.plan.end)
            if self.timer <= 0:
                self.takeoff = self.plan
                self.state = AIR
                self.timer = 0.0
            return
        if self.state == AIR or (not body.grounded):
            if self.state != AIR:
                self.state = FALL
            self.timer += dt
            self.crouch = 1.0
            jp = body.jump
            # ascenso: lomo algo flexionado; descenso: se estira hacia el destino
            desc_ = jp is not None and body.vel[1] < 0
            self.arch = -1.0 if desc_ else 0.2
            self.focus = 1.0
            self.tail_raise = 0.75
            self.speed_des = 0.0
            if jp is not None:
                self._look_at(cat, jp.end)     # los ojos fijos en el punto de aterrizaje
            else:
                self.look_pitch = 0.4
            return
        if self.state == LAND:
            self.timer -= dt
            k = mx.clamp(self.timer / p.land_time, 0, 1)
            x = 1.0 - k                                   # 0 → 1 durante el aterrizaje
            self.crouch = 1.0 - 0.30 * min(1.0, x * 5.0) * (1.0 - x) ** 1.5
            self.arch = -1.0
            self.focus = 0.5
            self.look_pitch = 0.1
            # tras absorber el impacto ya puede seguir caminando
            self.speed_des = want_speed if k < 0.5 else 0.0
            self.heading_des = want_heading if k < 0.5 else None
            if self.timer <= 0:
                self.state = IDLE
            return

        # --------------------------------------------------- sentarse
        if inp.sit:
            if self.sitting:
                self.sitting = False
            elif body.speed < 0.05:
                self.sitting = True
        if self.sitting and want_speed > 0:
            self.sitting = False
        self.sit_w = mx.clamp(self.sit_w + (dt / 0.7 if self.sitting else -dt / 0.45), 0.0, 1.0)

        # --------------------------------------------------- salto (pensado de antemano)
        self.ready_age += dt
        self._replan -= dt
        near_edge = self.edge_dist is not None
        blocked_now = want_speed > 0 and body.speed < 0.06
        if self._replan <= 0 and body.grounded and self.sit_w < 0.2 and (near_edge or blocked_now):
            self._replan = 0.25
            self.ready_plan = plan_jump(cat.world, body, cat.desc, p, heading=body.yaw, quick=True)
            self.ready_pos = body.pos.copy()
            self.ready_age = 0.0
        fresh = (self.ready_plan is not None and self.ready_age < 0.3
                 and np.linalg.norm(body.pos - self.ready_pos) < 0.05)
        blocked = want_speed > 0 and body.speed < 0.06
        self.anticipating = fresh and (near_edge or blocked)
        if inp.jump and self.sit_w < 0.2:
            self.jumps_requested += 1
            plan = self.ready_plan if fresh else plan_jump(cat.world, body, cat.desc, p, heading=body.yaw)
            if plan is not None:
                self.plan = plan
                self.state = JUMP_PREP
                back = float(np.linalg.norm((plan.start - body.pos)[[0, 2]]))
                # ya agachado y mirando el destino → casi inmediato
                self.timer = (0.035 if self.anticipating else 0.08) + back / 1.2
                self.speed_des = 0.0
                self.ready_plan = None
                return
            self.refused = 0.6
        # --------------------------------------------------- locomoción normal
        self.speed_des = 0.0 if self.sit_w > 0.25 else want_speed
        self.heading_des = want_heading if self.sit_w <= 0.25 else None
        self.accel = p.accel_run if inp.mode == "run" else p.accel
        self.crouch = 0.82 if inp.mode == "sneak" else 1.0
        self.arch = -1.0
        self.tail_raise = mx.lerp(0.9, 1.25, min(1.0, body.speed / 0.6)) * (1 - self.sit_w) + (-0.6) * self.sit_w
        if inp.mode == "sneak":
            self.tail_raise = 0.3
        self.focus = 0.0
        # la cabeza mira a dónde VA a ir (anticipación)
        self.look_yaw = want_heading if want_heading is not None else None
        self.look_pitch = 0.08 if body.speed > 0.05 else 0.02
        ed = self.edge_dist
        if ed is not None and self.speed_des > 0 and body.speed < 0.06:
            self.state = EDGE
            self.look_pitch = 0.95
            self.focus = 0.8
            self.tail_raise = 0.6
        elif self.sit_w > 0.5:
            self.state = SIT
        elif body.speed > 0.03 or self.speed_des > 0:
            self.state = LOCOMOTE
        else:
            self.state = IDLE
        if self.anticipating:
            # pre-carga: mirada en el aterrizaje posible; cerca de un borde además se agacha un poco
            if near_edge:
                self.crouch = min(self.crouch, 0.9)
            self.focus = 0.9
            self.tail_raise = 0.55
            self._look_at(cat, self.ready_plan.end)
        if self.refused > 0:
            self.look_pitch = 0.35

    def _look_at(self, cat, point):
        h = cat.pose.thorax.pos + mx.UP * 0.03
        d = point + mx.UP * 0.03 - h
        self.look_yaw = math.atan2(d[0], d[2])
        self.look_pitch = mx.clamp(math.atan2(-d[1], max(0.05, math.hypot(d[0], d[2]))), -0.7, 1.1)

    def on_land(self, impact):
        self.state = LAND
        self.timer = self.p.land_time * (0.6 + 0.4 * min(1.0, impact / 4.0))
        self.jumps_ok += 1

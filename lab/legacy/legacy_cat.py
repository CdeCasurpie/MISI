"""Réplica fiel (solo caminata) de source_godot/scripts/Main/main.gd para comparación A/B.

Se conservan sus constantes, umbrales, máquina de estados PASO_1..PASO_5, la parábola de swing,
el centro = promedio de las 4 patas y el giro POR FRAME (dependiente de FPS), tal como en Godot.
Unidades: las de Godot (1 u = UNIT m); la salida se convierte a metros.
Diferencias deliberadas: el objetivo WASD se coloca a una distancia fija delante (16 u) para
mantener el modo "walk" (en el original el objetivo se aleja 0.8 u/frame y salta a "run").
"""
from __future__ import annotations

import math
import numpy as np

from lab.rig.gltf_loader import UNIT

E = 0.05
DISTANCIA_ENTRE_PATAS = 12 * E
LONGITUD_PASO = 220 * E
UMBRAL_DISTANCIA = 200 * E
UMBRAL_PATAS_FRONT = 140 * E
UMBRAL_PATAS_BACK = 110 * E
ALTURA_PASO = 70 * E
UMBRAL_ALTURA_CRITICA = 80 * E
DISTANCIA_MAXIMA_PATA = 300 * E
VELOCIDAD_BASE = 1.2
VELOCIDAD_MOVIMIENTO = 0.7
VELOCIDAD_ROTACION = 0.1
LEAD = 16.0


def _dist(a, b):
    return math.hypot(a[0] - b[0], a[2] - b[2])


class LegacyCat:
    """Replica de main.gd. El mundo se consulta en metros y se convierte."""

    def __init__(self, world):
        self.w = world
        self.reset((0, 0, 0), 0.0)

    def reset(self, pos_m, yaw):
        o = np.array(pos_m, float) / UNIT
        f = np.array([math.sin(yaw), 0, math.cos(yaw)])
        l = np.array([math.cos(yaw), 0, -math.sin(yaw)])
        self.dir = f.copy()
        mk = lambda dz, dx: o + f * dz + l * dx
        self.obj = {"frontL": mk(2.5, DISTANCIA_ENTRE_PATAS / 2), "frontR": mk(2.5, -DISTANCIA_ENTRE_PATAS / 2),
                    "backL": mk(-2.5, DISTANCIA_ENTRE_PATAS / 2), "backR": mk(-2.5, -DISTANCIA_ENTRE_PATAS / 2)}
        self.patas = {k: v.copy() for k, v in self.obj.items()}
        self.ini = {k: v.copy() for k, v in self.obj.items()}
        self.prog = {k: 1.0 for k in self.obj}
        self.estado = 1
        self.target = self.centro() + f * LEAD

    def centro(self):
        return sum(self.patas.values()) / 4.0

    def punto_mas_alto(self, x, z):
        hit = self.w.ground(x * UNIT, z * UNIT, (self.centro()[1] + 30) * UNIT, 1000 * UNIT)
        if hit is None:
            return np.array([x, 0.0, z])     # el original inventa suelo en y = 0
        return hit.pos / UNIT

    def debe_avanzar(self):
        return _dist(self.centro(), self.target) > UMBRAL_DISTANCIA

    def validar_siguiente_paso(self):
        c = self.centro()
        d = self.dir / np.linalg.norm(self.dir)
        lat = np.array([self.dir[2], 0, -self.dir[0]]) * (DISTANCIA_ENTRE_PATAS / 2)
        hl = self.punto_mas_alto(*(c + d * LONGITUD_PASO + lat)[[0, 2]])[1]
        hr = self.punto_mas_alto(*(c + d * LONGITUD_PASO - lat)[[0, 2]])[1]
        if hl < c[1] - UMBRAL_ALTURA_CRITICA or hr < c[1] - UMBRAL_ALTURA_CRITICA:
            return False   # (simplificación: el original busca un borde seguro y casi siempre falla igual)
        return abs(hl - c[1]) <= UMBRAL_ALTURA_CRITICA * 1.5 and abs(hr - c[1]) <= UMBRAL_ALTURA_CRITICA * 1.5

    def cohesion(self, p):
        c = self.centro()
        dc = math.hypot(p[0] - c[0], p[2] - c[2])
        if dc > DISTANCIA_MAXIMA_PATA:
            dd = c - p
            dd = dd / np.linalg.norm(dd)
            p = p + dd * (dc - DISTANCIA_MAXIMA_PATA)
            p[1] = self.punto_mas_alto(p[0], p[2])[1]
        return p

    def sig_delantera(self, izq):
        d = self.dir / np.linalg.norm(self.dir)
        c = self.centro()
        fac = max(min(VELOCIDAD_BASE / 1.2, 1.2), 1)
        p = c + d * LONGITUD_PASO * fac
        lat = np.array([self.dir[2], 0, -self.dir[0]]) * (DISTANCIA_ENTRE_PATAS / 2)
        p = p + lat if izq else p - lat
        p[1] = self.punto_mas_alto(p[0], p[2])[1]
        return p

    def cambiar(self, e):
        self.estado = e
        start = lambda k: (self.ini.__setitem__(k, self.patas[k].copy()), self.prog.__setitem__(k, 0.0))
        if e == 2:
            self.obj["backR"] = self.cohesion(self.obj["frontR"].copy()); start("backR")
        elif e == 3:
            self.obj["frontR"] = self.cohesion(self.sig_delantera(False)); start("frontR")
        elif e == 4:
            self.obj["backL"] = self.cohesion(self.obj["frontL"].copy()); start("backL")
        elif e == 5:
            self.obj["frontL"] = self.cohesion(self.sig_delantera(True)); start("frontL")

    def parabola(self, a, b, t):
        y0, y1 = a[1], b[1]
        bajada = y1 < y0 - ALTURA_PASO
        hmax = y0 + ALTURA_PASO * 0.5 if bajada else max(y0, y1) + ALTURA_PASO
        A = y0 + y1 - 2 * hmax
        B = -2 * y0 + 2 * hmax
        return A * t * t + B * t + y0

    def step(self, delta, move_dir):
        """move_dir: (x, z) en el mundo; el objetivo se coloca LEAD u por delante."""
        c = self.centro()
        if np.linalg.norm(move_dir) > 0.1:
            m = np.array([move_dir[0], 0, move_dir[1]])
            self.target = c + m / np.linalg.norm(m) * LEAD
        # WalkBehavior.update
        go = self.debe_avanzar()
        if not (go and not self.validar_siguiente_paso()):
            e = self.estado
            if go and e in (1, 5) and _dist(self.patas["frontL"], self.obj["frontL"]) < UMBRAL_PATAS_FRONT:
                self.cambiar(2)
            elif _dist(self.patas["backR"], self.obj["backR"]) < UMBRAL_PATAS_BACK and e == 2:
                self.cambiar(3)
            elif go and e == 3 and _dist(self.patas["frontR"], self.obj["frontR"]) < UMBRAL_PATAS_FRONT:
                self.cambiar(4)
            elif _dist(self.patas["backL"], self.obj["backL"]) < UMBRAL_PATAS_BACK and e == 4:
                self.cambiar(5)
        # mover_patas
        for k in self.patas:
            if self.prog[k] < 1.0:
                self.prog[k] = min(1.0, self.prog[k] + VELOCIDAD_MOVIMIENTO * VELOCIDAD_BASE * delta * 5)
                t = self.prog[k]
                s = t * t * (3 - 2 * t)
                p = self.ini[k] + (self.obj[k] - self.ini[k]) * s
                p[1] = self.parabola(self.ini[k], self.obj[k], s)
                self.patas[k] = p
        dist = _dist(self.centro(), self.target)
        if dist > UMBRAL_DISTANCIA * 0.3:
            fv = 1 / (0.2 * dist)
            vr = max(VELOCIDAD_ROTACION * VELOCIDAD_BASE * (1 + fv), VELOCIDAD_ROTACION * VELOCIDAD_BASE * 1.3)
            c = self.centro()
            want = self.target - c
            a0 = math.atan2(self.dir[2], self.dir[0])
            a1 = math.atan2(want[2], want[0])
            d = (a1 - a0 + math.pi) % (2 * math.pi) - math.pi
            a = a0 + max(-vr, min(vr, d))          # ← rad POR FRAME (depende de los FPS)
            self.dir = np.array([math.cos(a), 0, math.sin(a)])

    # ---------------------------------------------------------- en metros
    def center_m(self):
        return self.centro() * UNIT

    def feet_m(self):
        return {k: v * UNIT for k, v in self.patas.items()}

    def in_swing(self):
        return {k: self.prog[k] < 1.0 for k in self.patas}

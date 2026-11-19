"""Sala de test (todas las medidas en metros). Cada zona tiene un punto de aparición.

El gato aparece mirando a +Z; los obstáculos de cada zona están delante (z > 0).
"""
from __future__ import annotations

import math
from lab.world.primitives import BoxWorld

WALL = (120, 130, 150)
STEP = (150, 140, 120)
ROOF = (170, 110, 90)
BEAM = (120, 160, 120)


def build_lab():
    w = BoxWorld()
    spawns = {}
    # piso
    w.add_block(-10, 60, -1.0, 0.0, -10, 15, color=(70, 72, 78), tag="floor")

    # Z0 libre
    spawns["Z0_libre"] = ((0.0, 0.0, 0.0), 0.0)

    # Z1 pared frontal + esquina en L
    w.add_block(4.0, 8.0, 0.0, 0.6, 1.5, 1.6, color=WALL)
    w.add_block(7.9, 8.0, 0.0, 0.6, -1.0, 1.5, color=WALL)
    spawns["Z1_pared"] = ((6.0, 0.0, 0.0), 0.0)
    # Z1b túnel bajo (alto libre 0.22 m, ancho 0.30 m)
    w.add_block(8.70, 8.85, 0.0, 0.6, 1.0, 3.0, color=WALL)
    w.add_block(9.15, 9.30, 0.0, 0.6, 1.0, 3.0, color=WALL)
    w.add_block(8.70, 9.30, 0.22, 0.27, 1.0, 3.0, color=(110, 110, 140))
    spawns["Z1_tunel"] = ((9.0, 0.0, 0.0), 0.0)

    # Z2 rampas 10/20/35/50 grados, con plataforma arriba
    for k, deg in enumerate([10, 20, 35, 50]):
        x = 12.0 + 1.5 * k
        L = 1.5
        h = L * math.tan(math.radians(deg))
        w.add_ramp(x, 1.0, L, 0.8, h, color=STEP)
        w.add_block(x - 0.4, x + 0.4, 0.0, h, 1.0 + L, 1.0 + L + 1.0, color=STEP)
        spawns[f"Z2_rampa{deg}"] = ((x, 0.0, 0.0), 0.0)

    # Z3 escaleras: contrahuellas 3, 6, 10, 20, 40 cm (4 peldaños de 30 cm)
    for k, rise in enumerate([0.03, 0.06, 0.10, 0.20, 0.40]):
        x = 20.0 + 1.2 * k
        for s in range(4):
            w.add_block(x - 0.4, x + 0.4, 0.0, rise * (s + 1), 1.0 + 0.3 * s, 1.0 + 0.3 * (s + 1) + (0.6 if s == 3 else 0.0),
                        color=STEP)
        spawns[f"Z3_escalon{int(rise * 100)}"] = ((x, 0.0, 0.0), 0.0)

    # Z4 vigas 12/8/5 cm de ancho, a 0.4 m de altura, con plataformas
    for k, width in enumerate([0.12, 0.08, 0.05]):
        x = 27.0 + 1.5 * k
        w.add_block(x - 0.4, x + 0.4, 0.0, 0.4, -1.0, 0.5, color=BEAM)
        w.add_block(x - width / 2, x + width / 2, 0.3, 0.4, 0.5, 2.5, color=BEAM)
        w.add_block(x - 0.4, x + 0.4, 0.0, 0.4, 2.5, 3.5, color=BEAM)
        spawns[f"Z4_viga{int(width * 100)}"] = ((x, 0.4, -0.6), 0.0)

    # Z5 borde: plataforma de 1.5 m
    w.add_block(33.0, 35.0, 0.0, 1.5, -1.0, 1.0, color=ROOF)
    spawns["Z5_borde"] = ((34.0, 1.5, -0.6), 0.0)
    spawns["Z5_borde_diagonal"] = ((33.6, 1.5, -0.6), math.radians(35))

    # Z6 techos con huecos 0.4 / 0.8 / 1.5 m y desnivel +0.5 m
    w.add_block(39.4, 40.6, 0.0, 1.0, -1.5, 0.5, color=ROOF)
    w.add_block(39.4, 40.6, 0.0, 1.0, 0.9, 2.4, color=ROOF)      # hueco 0.4
    w.add_block(39.4, 40.6, 0.0, 1.5, 3.2, 4.7, color=ROOF)      # hueco 0.8, +0.5 m
    w.add_block(39.4, 40.6, 0.0, 1.0, 6.2, 7.7, color=ROOF)      # hueco 1.5, -0.5 m
    spawns["Z6_techos"] = ((40.0, 1.0, -0.8), 0.0)

    # Z7 obstáculos bajos: caja 8 cm y tubo 5 cm
    w.add_block(45.6, 46.4, 0.0, 0.08, 1.0, 1.15, color=STEP)
    w.add_block(45.6, 46.4, 0.0, 0.05, 2.0, 2.05, color=STEP)
    spawns["Z7_obstaculos"] = ((46.0, 0.0, 0.0), 0.0)

    # Z8 subir de un salto: bloques de 0.5 m y 1.0 m
    w.add_block(49.5, 50.5, 0.0, 0.5, 1.0, 2.5, color=ROOF)
    w.add_block(51.5, 52.5, 0.0, 1.0, 1.0, 2.5, color=ROOF)
    spawns["Z8_subir50"] = ((50.0, 0.0, 0.0), 0.0)
    spawns["Z8_subir100"] = ((52.0, 0.0, 0.0), 0.0)
    return w, spawns

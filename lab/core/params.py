"""Parámetros del gato (SI: metros, segundos, radianes) y anatomía derivada del rig."""
from __future__ import annotations

from dataclasses import dataclass, field
import math
import numpy as np

from lab.core.skeleton import SkeletonDesc

G = 9.81


@dataclass
class Params:
    dt: float = 1.0 / 120.0
    # velocidades de intención (m/s)
    speed_sneak: float = 0.22
    speed_walk: float = 0.45
    speed_run: float = 2.2
    accel: float = 2.0
    accel_run: float = 4.5
    brake: float = 4.0
    yaw_rate_max: float = 3.2         # rad/s (en el sitio, con pasos)
    yaw_rate_run: float = 2.2
    yaw_accel: float = 14.0
    # cuerpo
    stand_factor: float = 0.88        # altura de anclas = reposo * factor (el reposo es casi pata recta)
    height_smooth: float = 0.07
    ground_snap_smooth: float = 0.05
    max_step_up: float = 0.11         # escalón caminable (más alto → chocan esferas, salto)
    max_step_down: float = 0.11
    edge_margin: float = 0.012        # m entre la almohadilla delantera y el borde al detenerse
    # marcha
    froude_trot: tuple = (0.35, 0.55)
    froude_gallop: tuple = (1.4, 2.0)
    offsets_walk: tuple = (0.0, 0.25, 0.5, 0.75)    # orden: HL, FL, HR, FR
    offsets_trot: tuple = (0.0, 0.5, 0.5, 0.0)
    offsets_gallop: tuple = (0.0, 0.55, 0.12, 0.67)
    duty_walk: float = 0.66
    duty_trot: float = 0.45
    duty_gallop: float = 0.32
    freq_base: float = 0.95           # Hz a v→0
    freq_gain: float = 0.75           # Hz por m/s
    freq_max: float = 3.6
    swing_height_walk: float = 0.022
    swing_height_trot: float = 0.035
    swing_height_gallop: float = 0.05
    retarget_until: float = 0.7
    comfort_threshold: float = 0.045  # m de error para paso de reajuste
    comfort_yaw_threshold: float = 0.30
    comfort_swing_time: float = 0.22
    paw_radius: float = 0.014
    max_slope_deg: float = 40.0
    reach_margin: float = 0.97
    timing_noise: float = 0.03
    # salto
    jump_max_up: float = 1.25
    jump_max_down: float = 1.7
    jump_max_dist: float = 2.1
    jump_v_max: float = 6.0
    jump_prep_time: float = 0.35
    land_time: float = 0.35
    # columna / cola / cabeza
    spine_max_stretch: float = 0.985
    tail_stiffness: float = 26.0
    tail_damping: float = 0.92
    head_smooth: float = 0.12


@dataclass
class LegDesc:
    name: str              # HL, FL, HR, FR
    front: bool
    side: float            # +1 izquierda, -1 derecha
    anchor: str            # 'pelvis' | 'thorax'
    joint_off: np.ndarray  # articulación raíz (cadera/hombro) en el marco del ancla (reposo)
    neutral: np.ndarray    # pie neutro (xz) en el marco del ancla, y = 0 (suelo)
    lengths: tuple         # segmentos usados por la IK
    reach: float
    paw_h: float           # altura del punto "pata" sobre el suelo
    bones: tuple           # nombres de huesos de la cadena


@dataclass
class CatDesc:
    pelvis_rest: np.ndarray
    thorax_rest: np.ndarray
    body_half: float                 # distancia origen-cuerpo ↔ ancla (horizontal)
    h_pelvis: float                  # altura nominal de anclas sobre el suelo
    h_thorax: float
    spine_bones: tuple
    spine_len: float
    tail_bones: tuple
    tail_lengths: np.ndarray
    legs: list
    spheres: list = field(default_factory=list)   # (z_off, y_off, r) en marco del cuerpo
    wrist_off_front: np.ndarray = None             # paw → muñeca (reposo, marco del cuerpo)


def build_cat_desc(sk: SkeletonDesc, p: Params) -> CatDesc:
    H = sk.head
    pelvis = H("spine")
    thorax = H("spine.004")
    mid_z = 0.5 * (pelvis[2] + thorax[2])
    half = 0.5 * (thorax[2] - pelvis[2])

    spine_bones = ("spine", "spine.001", "spine.002", "spine.003")
    pts = [H(b) for b in spine_bones] + [thorax]
    spine_len = float(sum(np.linalg.norm(pts[k + 1] - pts[k]) for k in range(4)))

    tail = tuple(sk.chain("tail.001", "tail"))
    tpts = [H(b) for b in tail]
    tail_len = np.array([np.linalg.norm(tpts[k + 1] - tpts[k]) for k in range(len(tpts) - 1)] + [0.04])

    legs = []
    for side, s in ((1.0, "L"), (-1.0, "R")):
        # trasera: pelvis.L → thigh (cadera) → shin → foot (metatarso) → r_toe (pata)
        hip, knee, hock, paw = H(f"thigh.{s}"), H(f"shin.{s}"), H(f"foot.{s}"), H(f"r_toe.{s}")
        L1, L2, L3 = (np.linalg.norm(knee - hip), np.linalg.norm(hock - knee), np.linalg.norm(paw - hock))
        legs.append(LegDesc(
            name="H" + s, front=False, side=side, anchor="pelvis",
            joint_off=hip - pelvis,
            neutral=np.array([hip[0] * 0.85, 0.0, hip[2] - pelvis[2] - 0.012]),
            lengths=(L1, L2, L3), reach=L1 + L2 + L3, paw_h=paw[1],
            bones=(f"thigh.{s}", f"shin.{s}", f"foot.{s}", f"r_toe.{s}")))
        # delantera: shoulder (escápula) → upper_arm (hombro) → forearm (codo) → hand (muñeca) → f_toe
        sh, el, wr, fpaw = H(f"upper_arm.{s}"), H(f"forearm.{s}"), H(f"hand.{s}"), H(f"f_toe.{s}")
        A, B = np.linalg.norm(el - sh), np.linalg.norm(wr - el)
        Cw = np.linalg.norm(fpaw - wr)
        legs.append(LegDesc(
            name="F" + s, front=True, side=side, anchor="thorax",
            joint_off=sh - thorax,
            neutral=np.array([sh[0] * 0.85, 0.0, sh[2] - thorax[2] + 0.004]),
            lengths=(A, B, Cw), reach=A + B + Cw, paw_h=fpaw[1],
            bones=(f"shoulder.{s}", f"upper_arm.{s}", f"forearm.{s}", f"hand.{s}", f"f_toe.{s}")))
    # orden fijo: HL, FL, HR, FR
    order = {"HL": 0, "FL": 1, "HR": 2, "FR": 3}
    legs.sort(key=lambda l: order[l.name])

    wr, fpaw = H("hand.L"), H("f_toe.L")
    d = CatDesc(
        pelvis_rest=pelvis, thorax_rest=thorax, body_half=float(half),
        h_pelvis=float(pelvis[1] * p.stand_factor), h_thorax=float(thorax[1] * p.stand_factor),
        spine_bones=spine_bones, spine_len=spine_len, tail_bones=tail, tail_lengths=tail_len,
        legs=legs, wrist_off_front=np.array([0.0, wr[1] - fpaw[1], wr[2] - fpaw[2]]))
    # esferas de colisión (z relativo al origen del cuerpo, altura sobre el suelo, radio)
    d.spheres = [
        (pelvis[2] - mid_z + 0.03, 0.195, 0.055),   # cadera
        (0.0, 0.185, 0.060),                        # vientre
        (thorax[2] - mid_z - 0.03, 0.190, 0.058),   # pecho
        (H("spine.006")[2] - mid_z + 0.075, 0.245, 0.045),  # cabeza
    ]
    return d

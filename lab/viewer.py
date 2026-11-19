"""Visor interactivo (raylib) del laboratorio.

Controles
  WASD          mover (relativo a la cámara)     Shift  correr     Ctrl  acechar (agachado)
  Espacio       saltar (hacia donde mira)        C      sentarse / levantarse
  1-9, 0        zonas de la sala                 R      reiniciar zona actual
  Clic der.     orbitar cámara                   Rueda  zoom
  F1 apoyos/fases   F2 colisión   F3 objetivos/trayectorias   F4 HUD métricas
  M  malla del gato on/off          K  esqueleto on/off
  P  pausa   .  avanzar un paso   [ ]  velocidad de simulación

Modo automático (para capturas):  python -m lab.viewer --auto scenarios/z5_borde.yaml --shots 3 4.5 --outdir out/
"""
from __future__ import annotations

import argparse
import math
import os
import sys
import time

import numpy as np
import pyray as rl
from raylib import ffi
import raylib as RL

from lab.core import mathx as mx
from lab.core.brain import CatInput
from lab.core.legs import STANCE, SWING, AIR
from lab.rig.skin import SkinnedMesh
from lab.sim import make, FixedStepper, load_scenario, input_at

SKIP_PREFIX = ("face", "nose", "lip", "jaw", "chin", "brow", "lid", "forehead", "temple", "cheek", "eye",
               "teeth", "tongue", "ear", "f_palm", "f_pinky", "f_index", "f_middle", "f_ring", "r_palm",
               "r_pinky", "r_index", "r_middle", "r_ring", "Breast", "belly", "pelvis.C")

LEG_COL = {"HL": (220, 60, 60, 255), "HR": (240, 140, 170, 255), "FL": (60, 170, 70, 255), "FR": (180, 190, 40, 255)}


def V(p):
    return rl.Vector3(float(p[0]), float(p[1]), float(p[2]))


class MeshDrawer:
    """Malla dinámica en GPU actualizada cada frame con el skinning."""

    def __init__(self, skin: SkinnedMesh):
        self.skin = skin
        tri = skin.idx.reshape(-1, 3)
        # desindexar para colores por cara sin compartir (más simple y robusto)
        self.tri = tri
        nv = tri.size
        self.nv = nv
        self.mesh = ffi.new("Mesh *")
        self.mesh.vertexCount = nv
        self.mesh.triangleCount = len(tri)
        self._v = ffi.new("float[]", nv * 3)
        self._c = ffi.new("unsigned char[]", nv * 4)
        self.mesh.vertices = self._v
        self.mesh.colors = self._c
        RL.UploadMesh(self.mesh, True)
        self.mat = RL.LoadMaterialDefault()
        self.ident = ffi.new("Matrix *", [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1])
        self.light = mx.normalize(np.array([0.4, 1.0, 0.3]))

    def update(self, Gt, GR):
        P, N = self.skin.deform(Gt, GR)
        v = P[self.tri].reshape(-1, 3).astype(np.float32)
        n = N[self.tri].reshape(-1, 3)
        shade = 0.30 + 0.70 * np.clip(n @ self.light, 0, 1)
        base = np.array([85, 88, 100])
        col = np.empty((len(v), 4), np.uint8)
        col[:, :3] = np.clip(base[None] * shade[:, None] + 15, 0, 255).astype(np.uint8)
        col[:, 3] = 255
        RL.UpdateMeshBuffer(self.mesh[0], 0, ffi.from_buffer(v), v.nbytes, 0)
        RL.UpdateMeshBuffer(self.mesh[0], 3, ffi.from_buffer(col), col.nbytes, 0)

    def draw(self):
        RL.DrawMesh(self.mesh[0], self.mat, self.ident[0])


class Viewer:
    def __init__(self, auto=None, shots=None, outdir="out", width=1280, height=760):
        self.cat, self.world, self.spawns = make()
        self.zone_names = list(self.spawns.keys())
        self.zone = 0
        self.stepper = FixedStepper(self.cat)
        self.speed = 1.0
        self.paused = False
        self.show = dict(phases=True, collision=False, targets=True, hud=True, mesh=True, skeleton=True)
        self.cam_yaw = math.radians(-60)
        self.cam_pitch = math.radians(22)
        self.cam_dist = 1.4
        self.auto = load_scenario(auto) if auto else None
        self.shots = sorted(shots or [])
        self.outdir = outdir
        self.sim_t = 0.0
        self.trail = []
        rl.set_config_flags(rl.FLAG_MSAA_4X_HINT | rl.FLAG_WINDOW_RESIZABLE)
        rl.init_window(width, height, "MISI Locomotion Lab")
        rl.set_target_fps(60)
        self.camera = rl.Camera3D(V((0, 1, -2)), V((0, 0, 0)), V((0, 1, 0)), 45.0, rl.CAMERA_PERSPECTIVE)
        self.mesh = MeshDrawer(SkinnedMesh(self.cat.sk))
        self.spawn(0 if not self.auto else self.zone_names.index(self.auto["spawn"]))
        self._events_i = 0

    # ----------------------------------------------------------------- utils
    def spawn(self, k):
        self.zone = k % len(self.zone_names)
        pos, yaw = self.spawns[self.zone_names[self.zone]]
        self.cat.spawn(pos, yaw)
        self.cam_yaw = yaw + math.radians(-120)
        self.trail.clear()
        self.sim_t = 0.0
        self._events_i = 0

    def read_input(self):
        if self.auto:
            move, mode = input_at(self.auto, self.sim_t)
            jump = sit = False
            ev = sorted(self.auto.get("events", []), key=lambda e: e["t"])
            while self._events_i < len(ev) and ev[self._events_i]["t"] <= self.sim_t:
                jump |= bool(ev[self._events_i].get("jump"))
                sit |= bool(ev[self._events_i].get("sit"))
                self._events_i += 1
            return CatInput(move=move, mode=mode, jump=jump, sit=sit)
        f = np.array([-math.sin(self.cam_yaw), -math.cos(self.cam_yaw)])   # hacia donde mira la cámara (x,z)
        r = np.array([-f[1], f[0]])
        m = np.zeros(2)
        if rl.is_key_down(rl.KEY_W): m += f
        if rl.is_key_down(rl.KEY_S): m -= f
        if rl.is_key_down(rl.KEY_D): m -= r
        if rl.is_key_down(rl.KEY_A): m += r
        if np.linalg.norm(m) > 0:
            m = m / np.linalg.norm(m)
        mode = "walk"
        if rl.is_key_down(rl.KEY_LEFT_SHIFT) or rl.is_key_down(rl.KEY_RIGHT_SHIFT):
            mode = "run"
        elif rl.is_key_down(rl.KEY_LEFT_CONTROL):
            mode = "sneak"
        return CatInput(move=m, mode=mode, jump=rl.is_key_pressed(rl.KEY_SPACE), sit=rl.is_key_pressed(rl.KEY_C))

    def handle_keys(self):
        for k, key in enumerate([rl.KEY_ONE, rl.KEY_TWO, rl.KEY_THREE, rl.KEY_FOUR, rl.KEY_FIVE, rl.KEY_SIX,
                                 rl.KEY_SEVEN, rl.KEY_EIGHT, rl.KEY_NINE, rl.KEY_ZERO]):
            if rl.is_key_pressed(key):
                # 1..0 recorren las zonas; con Shift saltan de 10 en 10
                off = 10 if rl.is_key_down(rl.KEY_LEFT_SHIFT) else 0
                self.spawn(k + off)
        if rl.is_key_pressed(rl.KEY_R): self.spawn(self.zone)
        if rl.is_key_pressed(rl.KEY_F1): self.show["phases"] ^= True
        if rl.is_key_pressed(rl.KEY_F2): self.show["collision"] ^= True
        if rl.is_key_pressed(rl.KEY_F3): self.show["targets"] ^= True
        if rl.is_key_pressed(rl.KEY_F4): self.show["hud"] ^= True
        if rl.is_key_pressed(rl.KEY_M): self.show["mesh"] ^= True
        if rl.is_key_pressed(rl.KEY_K): self.show["skeleton"] ^= True
        if rl.is_key_pressed(rl.KEY_P): self.paused ^= True
        if rl.is_key_pressed(rl.KEY_LEFT_BRACKET): self.speed = max(0.1, self.speed / 2)
        if rl.is_key_pressed(rl.KEY_RIGHT_BRACKET): self.speed = min(2.0, self.speed * 2)
        if rl.is_mouse_button_down(rl.MOUSE_BUTTON_RIGHT):
            d = rl.get_mouse_delta()
            self.cam_yaw -= d.x * 0.005
            self.cam_pitch = mx.clamp(self.cam_pitch + d.y * 0.004, math.radians(-10), math.radians(80))
        self.cam_dist = mx.clamp(self.cam_dist * (1 - 0.1 * rl.get_mouse_wheel_move()), 0.35, 8.0)

    def update_camera(self):
        tgt = self.cat.pose.thorax.pos * 0.5 + self.cat.pose.pelvis.pos * 0.5
        cp = math.cos(self.cam_pitch)
        off = np.array([math.sin(self.cam_yaw) * cp, math.sin(self.cam_pitch), math.cos(self.cam_yaw) * cp]) * self.cam_dist
        cur_t = np.array([self.camera.target.x, self.camera.target.y, self.camera.target.z])
        t = cur_t + (tgt - cur_t) * 0.15
        self.camera.target = V(t)
        self.camera.position = V(t + off)

    # ------------------------------------------------------------------ draw
    def draw_world(self):
        w = self.world
        for c, h, R, col in zip(w.C, w.H, w.R, w.colors):
            ang = math.acos(mx.clamp((np.trace(R) - 1) / 2, -1, 1))
            axis = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
            rl.rl_push_matrix()
            rl.rl_translatef(float(c[0]), float(c[1]), float(c[2]))
            if ang > 1e-6 and np.linalg.norm(axis) > 1e-9:
                axis = axis / np.linalg.norm(axis)
                rl.rl_rotatef(math.degrees(ang), float(axis[0]), float(axis[1]), float(axis[2]))
            size = V(2 * h)
            rl.draw_cube_v(V((0, 0, 0)), size, rl.Color(*col, 255))
            rl.draw_cube_wires_v(V((0, 0, 0)), size, rl.Color(40, 42, 48, 255))
            rl.rl_pop_matrix()

    def draw_cat(self, Gt):
        cat = self.cat
        sk = cat.sk
        if self.show["skeleton"]:
            for i, n in enumerate(sk.names):
                p = sk.parents[i]
                if p < 0:
                    continue
                if n.startswith(SKIP_PREFIX) or sk.names[p].startswith(SKIP_PREFIX):
                    rl.draw_line_3d(V(Gt[p]), V(Gt[i]), rl.Color(200, 200, 210, 120))
                    continue
                col = rl.Color(70, 140, 230, 255)
                for k, c in LEG_COL.items():
                    side = "L" if k[1] == "L" else "R"
                    front = k[0] == "F"
                    if n.endswith("." + side) and n.startswith(("shoulder", "upper_arm", "forearm", "hand", "f_toe") if front else ("thigh", "shin", "foot", "r_toe")):
                        col = rl.Color(*c)
                if n.startswith("tail"):
                    col = rl.Color(170, 90, 200, 255)
                rl.draw_cylinder_ex(V(Gt[p]), V(Gt[i]), 0.004, 0.004, 6, col)
                rl.draw_sphere_ex(V(Gt[i]), 0.0055, 5, 6, rl.Color(240, 240, 250, 255))
        for leg in cat.gait.legs:
            col = rl.Color(60, 220, 90, 255) if leg.state == STANCE else rl.Color(255, 160, 40, 255)
            if self.show["phases"]:
                rl.draw_sphere_ex(V(leg.foot + mx.UP * 0.004), 0.012, 6, 8, col)
            if self.show["targets"] and leg.state == SWING:
                rl.draw_sphere_ex(V(leg.p1 + mx.UP * 0.003), 0.008, 5, 6, rl.Color(255, 230, 60, 255))
                rl.draw_line_3d(V(leg.foot), V(leg.p1), rl.Color(255, 230, 60, 255))
        if self.show["phases"]:
            st = [l.foot for l in cat.gait.legs if l.state == STANCE]
            if len(st) >= 2:
                order = sorted(st, key=lambda q: math.atan2(q[0] - np.mean(st, 0)[0], q[2] - np.mean(st, 0)[2]))
                for a, b in zip(order, order[1:] + order[:1]):
                    rl.draw_line_3d(V(a + mx.UP * 0.002), V(b + mx.UP * 0.002), rl.Color(60, 220, 90, 255))
        if self.show["collision"]:
            C, R = cat.body.sphere_centers()
            for c, r in zip(C, R):
                rl.draw_sphere_wires(V(c), float(r), 6, 8, rl.Color(255, 80, 80, 200))
        if self.show["targets"]:
            jp = cat.brain.plan if cat.brain.state in ("jump_prep", "airborne") else None
            if jp is not None:
                pts = [jp.pos_at(jp.T * k / 30) for k in range(31)]
                for a, b in zip(pts, pts[1:]):
                    rl.draw_line_3d(V(a), V(b), rl.Color(255, 220, 40, 255))
                rl.draw_sphere_ex(V(jp.end), 0.02, 6, 8, rl.Color(255, 220, 40, 255))
            if cat.brain.edge_dist is not None:
                f = mx.forward(cat.body.yaw)
                q = cat.body.pos + f * (cat.desc.body_half + cat.desc.legs[1].neutral[2] + cat.brain.edge_dist)
                l = mx.left(cat.body.yaw)
                rl.draw_line_3d(V(q + l * 0.1 + mx.UP * 0.005), V(q - l * 0.1 + mx.UP * 0.005), rl.Color(255, 50, 50, 255))
            for a, b in zip(self.trail, self.trail[1:]):
                rl.draw_line_3d(V(a), V(b), rl.Color(120, 200, 255, 160))

    def draw_hud(self, fps_sim):
        cat = self.cat
        b, g, br = cat.body, cat.gait, cat.brain
        gait = "gallop" if g.w_gallop > 0.5 else "trot" if g.w_trot > 0.5 else "walk"
        lines = [
            f"zona [{self.zone + 1}] {self.zone_names[self.zone]}   sim x{self.speed:g}{'  PAUSA' if self.paused else ''}",
            f"estado: {br.state}   v={b.speed:.2f} m/s   marcha={gait}  f={g.freq:.2f} Hz  duty={g.duty:.2f}",
            f"agachado={b.crouch:.2f}  sentado={br.sit_w:.2f}  borde={'%.2f m' % br.edge_dist if br.edge_dist is not None else '-'}"
            f"  sin_apoyo={g.no_support}  caídas_no_pedidas={cat.unrequested_falls}",
            "patas: " + "  ".join(f"{l.d.name}:{'S' if l.state == STANCE else 'w' if l.state == SWING else 'a'}" for l in g.legs),
        ]
        if br.refused > 0:
            lines.append("salto rechazado: no hay aterrizaje alcanzable")
        y = 8
        for s in lines:
            rl.draw_text(s, 10, y, 18, rl.Color(235, 235, 240, 255))
            y += 22
        # diagrama de marcha (últimos 2 s)
        H = 12
        x0, y0 = 10, y + 6
        hist = self.contact_hist[-240:]
        rl.draw_rectangle(x0 - 2, y0 - 2, 244, 4 * (H + 3) + 4, rl.Color(20, 20, 25, 180))
        for li, name in enumerate(["HL", "FL", "HR", "FR"]):
            rl.draw_text(name, x0 + 246, y0 + li * (H + 3) - 1, 12, rl.Color(*LEG_COL[name]))
            for k, c in enumerate(hist):
                if c[li]:
                    rl.draw_rectangle(x0 + k, y0 + li * (H + 3), 1, H, rl.Color(*LEG_COL[name]))
        rl.draw_text("WASD mover · Shift correr · Ctrl acechar · Espacio saltar · C sentarse · 1-0 zonas · R reiniciar · "
                     "F1-F4 capas · M malla · K esqueleto · P pausa", 10, rl.get_screen_height() - 26, 16,
                     rl.Color(200, 200, 210, 255))
        rl.draw_fps(rl.get_screen_width() - 90, 8)

    # ------------------------------------------------------------------- loop
    def run(self):
        self.contact_hist = []
        shot_i = 0
        os.makedirs(self.outdir, exist_ok=True)
        while not rl.window_should_close():
            dt = rl.get_frame_time()
            if self.auto:
                dt = 1.0 / 60.0
            self.handle_keys()
            inp = self.read_input()
            step_once = rl.is_key_pressed(rl.KEY_PERIOD)
            if not self.paused or step_once:
                n = self.stepper.advance((dt if not step_once else self.cat.p.dt) * self.speed, inp)
                self.sim_t += n * self.cat.p.dt
                for _ in range(max(1, n)):
                    self.contact_hist.append([l.state == STANCE for l in self.cat.gait.legs])
                self.contact_hist = self.contact_hist[-240:]
                if not self.trail or np.linalg.norm(self.trail[-1] - self.cat.body.pos) > 0.03:
                    self.trail.append(self.cat.body.pos.copy() + mx.UP * 0.003)
                    self.trail = self.trail[-300:]
            Gt, GR = self.cat.skeleton()
            if self.show["mesh"]:
                self.mesh.update(Gt, GR)
            self.update_camera()
            rl.begin_drawing()
            rl.clear_background(rl.Color(28, 30, 36, 255))
            rl.begin_mode_3d(self.camera)
            self.draw_world()
            if self.show["mesh"]:
                self.mesh.draw()
            self.draw_cat(Gt)
            rl.end_mode_3d()
            if self.show["hud"]:
                self.draw_hud(0)
            rl.end_drawing()
            if self.auto:
                if shot_i < len(self.shots) and self.sim_t >= self.shots[shot_i]:
                    img = rl.load_image_from_screen()
                    path = os.path.join(self.outdir, f"view_{os.path.basename(self.auto.get('name', 'auto'))[:12]}_{self.shots[shot_i]:.2f}.png".replace(" ", "_"))
                    rl.export_image(img, path)
                    rl.unload_image(img)
                    print(path)
                    shot_i += 1
                if self.sim_t >= self.auto["duration"] or shot_i >= len(self.shots) > 0:
                    break
        rl.close_window()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--auto")
    ap.add_argument("--shots", type=float, nargs="*")
    ap.add_argument("--outdir", default="out")
    ap.add_argument("--zone", type=int, default=0)
    a = ap.parse_args()
    v = Viewer(auto=a.auto, shots=a.shots, outdir=a.outdir)
    if not a.auto and a.zone:
        v.spawn(a.zone)
    v.run()


if __name__ == "__main__":
    main()

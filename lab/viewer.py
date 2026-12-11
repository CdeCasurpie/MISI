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
WORLD_BACKGROUND = (194, 196, 194, 255)
WORLD_GRID = b"""
#version 330
in vec2 fragTexCoord;
in vec4 fragColor;
out vec4 finalColor;
uniform vec4 colDiffuse;

float gridLine(vec2 p) {
    vec2 width = max(fwidth(p), vec2(0.0001));
    vec2 line = abs(fract(p + 0.5) - 0.5) / width;
    float fade = 1.0 - smoothstep(0.16, 0.55, max(width.x, width.y));
    return (1.0 - smoothstep(0.0, 1.0, min(line.x, line.y))) * fade;
}

void main() {
    float grid = 1.0 - 0.18 * gridLine(fragTexCoord * 10.0)
                     - 0.15 * gridLine(fragTexCoord * 2.0);
    float depth = 0.105 / gl_FragCoord.w;
    vec3 sky = vec3(194.0, 196.0, 194.0) / 255.0;
    vec3 surface = fragColor.rgb * colDiffuse.rgb * grid;
    finalColor = vec4(mix(sky, surface, exp(-depth * depth)), fragColor.a);
}
"""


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
        RL.rlDisableBackfaceCulling()
        RL.DrawMesh(self.mesh[0], self.mat, self.ident[0])
        RL.rlEnableBackfaceCulling()


class WorldMesh:
    """Todas las cajas en UNA malla estática (una sola llamada de dibujo)."""

    def __init__(self, world):
        corners = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)], float)
        faces = [(0, 1, 3, 2, (-1, 0, 0)), (4, 6, 7, 5, (1, 0, 0)), (0, 4, 5, 1, (0, -1, 0)),
                 (2, 3, 7, 6, (0, 1, 0)), (0, 2, 6, 4, (0, 0, -1)), (1, 5, 7, 3, (0, 0, 1))]
        light = mx.normalize(np.array([0.4, 1.0, 0.3]))
        V_, C_, UV_ = [], [], []
        for c, h, R in zip(world.C, world.H, world.R):
            local = corners * h
            w = local @ R.T + c
            for a, b, cc, d, n in faces:
                nn = R @ np.array(n, float)
                sh = 0.66 + 0.34 * max(0.0, float(nn @ light))
                rgb = tuple(int(v * sh) for v in (190, 192, 187))
                uv = local[:, np.flatnonzero(np.array(n) == 0)]
                for tri in ((a, b, cc), (a, cc, d)):
                    for k in tri:
                        V_.append(w[k])
                        C_.append(rgb + (255,))
                        UV_.append(uv[k])
        v = np.array(V_, np.float32)
        col = np.array(C_, np.uint8)
        uv = np.array(UV_, np.float32)
        # orientar triángulos hacia afuera (raylib descarta caras traseras)
        tri = v.reshape(-1, 3, 3)
        nrm = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        cen = tri.mean(1)
        self.mesh = ffi.new("Mesh *")
        self.mesh.vertexCount = len(v)
        self.mesh.triangleCount = len(v) // 3
        self._v = ffi.new("float[]", v.size)
        self._c = ffi.new("unsigned char[]", col.size)
        self._uv = ffi.new("float[]", uv.size)
        ffi.memmove(self._v, v.tobytes(), v.nbytes)
        ffi.memmove(self._c, col.tobytes(), col.nbytes)
        ffi.memmove(self._uv, uv.tobytes(), uv.nbytes)
        self.mesh.vertices = self._v
        self.mesh.colors = self._c
        self.mesh.texcoords = self._uv
        RL.UploadMesh(self.mesh, False)
        self.mat = RL.LoadMaterialDefault()
        self.mat.shader = RL.LoadShaderFromMemory(ffi.NULL, WORLD_GRID)
        self.ident = ffi.new("Matrix *", [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1])

    def draw(self):
        RL.rlDisableBackfaceCulling()
        RL.DrawMesh(self.mesh[0], self.mat, self.ident[0])
        RL.rlEnableBackfaceCulling()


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
        self.world_mesh = WorldMesh(self.world)
        self._bones = self._bone_table()
        self.spawn(0 if not self.auto else self.zone_names.index(self.auto["spawn"]))
        self._events_i = 0

    # ----------------------------------------------------------------- utils
    def _bone_table(self):
        sk = self.cat.sk
        out = []
        for i, n in enumerate(sk.names):
            p = sk.parents[i]
            if p < 0:
                continue
            if n.startswith(SKIP_PREFIX) or sk.names[p].startswith(SKIP_PREFIX):
                out.append((i, p, n, None))
                continue
            col = (70, 140, 230, 255)
            for k, c in LEG_COL.items():
                side = k[1]
                front = k[0] == "F"
                if n.endswith("." + side) and n.startswith(("shoulder", "upper_arm", "forearm", "hand", "f_toe") if front else ("thigh", "shin", "foot", "r_toe")):
                    col = c
            if n.startswith("tail"):
                col = (170, 90, 200, 255)
            out.append((i, p, n, col))
        return out

    def spawn(self, k):
        self.zone = k % len(self.zone_names)
        pos, yaw = self.spawns[self.zone_names[self.zone]]
        self.cat.spawn(pos, yaw)
        self.cam_yaw = yaw + math.radians(-120)
        self.trail.clear()
        self.sim_t = 0.0
        if hasattr(self, "_cam_t"):
            del self._cam_t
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
        if rl.is_key_down(rl.KEY_D): m += r      # r = derecha de la cámara
        if rl.is_key_down(rl.KEY_A): m -= r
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

    def update_camera(self, dt):
        """Seguimiento con resorte críticamente amortiguado (independiente de los FPS) + anticipación."""
        cat = self.cat
        tgt = 0.5 * (cat.pose.thorax.pos + cat.pose.pelvis.pos)
        tgt = tgt + cat.body.vel * 0.25                     # mirar un poco hacia donde va
        if not hasattr(self, "_cam_t"):
            self._cam_t = tgt.copy()
            self._cam_v = np.zeros(3)
        dt_ = max(dt, 1e-4)
        xz, vxz = mx.smooth_damp(self._cam_t, tgt, self._cam_v, 0.10, dt_)
        y, vy = mx.smooth_damp(self._cam_t[1], tgt[1], self._cam_v[1], 0.55, dt_)
        self._cam_t = np.array([xz[0], y, xz[2]])
        self._cam_v = np.array([vxz[0], vy, vxz[2]])
        self._cam_t[1] = mx.clamp(self._cam_t[1], tgt[1] - 0.35, tgt[1] + 0.35)
        # nunca dejar al gato a más de 0.6 m del centro de la vista
        d = tgt - self._cam_t
        d[1] = 0.0
        n = np.linalg.norm(d)
        if n > 0.6:
            self._cam_t = tgt - d / n * 0.6
        dist = self.cam_dist * (1.0 + 0.35 * min(1.0, cat.body.speed / 2.0))   # alejarse un poco al correr
        cp = math.cos(self.cam_pitch)
        off = np.array([math.sin(self.cam_yaw) * cp, math.sin(self.cam_pitch), math.cos(self.cam_yaw) * cp]) * dist
        self.camera.target = V(self._cam_t)
        self.camera.position = V(self._cam_t + off)

    # ------------------------------------------------------------------ draw
    def draw_world(self):
        self.world_mesh.draw()

    def draw_cat(self, Gt):
        cat = self.cat
        sk = cat.sk
        T = lambda p: (float(p[0]), float(p[1]), float(p[2]))
        mesh_on = self.show["mesh"]
        if self.show["skeleton"]:
            for i, p, n, col in self._bones:
                if col is None:            # huesos de la cara: solo sin malla, como líneas finas
                    if not mesh_on:
                        RL.DrawLine3D(T(Gt[p]), T(Gt[i]), (200, 200, 210, 120))
                    continue
                if mesh_on:
                    RL.DrawLine3D(T(Gt[p]), T(Gt[i]), col)
                else:
                    RL.DrawCylinderEx(T(Gt[p]), T(Gt[i]), 0.004, 0.004, 5, col)
                    RL.DrawSphereEx(T(Gt[i]), 0.0055, 4, 5, (240, 240, 250, 255))
        for leg in cat.gait.legs:
            col = (60, 220, 90, 255) if leg.state == STANCE else (255, 160, 40, 255)
            if self.show["phases"]:
                RL.DrawSphereEx(T(leg.foot + mx.UP * 0.004), 0.012, 5, 6, col)
            if self.show["targets"] and leg.state == SWING:
                RL.DrawSphereEx(T(leg.p1 + mx.UP * 0.003), 0.008, 4, 5, (255, 230, 60, 255))
                RL.DrawLine3D(T(leg.foot), T(leg.p1), (255, 230, 60, 255))
        if self.show["phases"]:
            st = [l.foot for l in cat.gait.legs if l.state == STANCE]
            if len(st) >= 2:
                m = np.mean(st, 0)
                order = sorted(st, key=lambda q: math.atan2(q[0] - m[0], q[2] - m[2]))
                for a, b in zip(order, order[1:] + order[:1]):
                    RL.DrawLine3D(T(a + mx.UP * 0.002), T(b + mx.UP * 0.002), (60, 220, 90, 255))
        if self.show["collision"]:
            C, R = cat.body.sphere_centers()
            for c, r in zip(C, R):
                RL.DrawSphereWires(T(c), float(r), 6, 8, (255, 80, 80, 200))
        if self.show["targets"]:
            br = cat.brain
            jp = br.plan if br.state in ("jump_prep", "airborne") else (br.ready_plan if br.anticipating else None)
            if jp is not None:
                pts = [jp.pos_at(jp.T * k / 24) for k in range(25)]
                col = (255, 220, 40, 255) if br.state in ("jump_prep", "airborne") else (255, 220, 40, 110)
                for a, b in zip(pts, pts[1:]):
                    RL.DrawLine3D(T(a), T(b), col)
                RL.DrawSphereEx(T(jp.end), 0.02, 5, 6, col)
            if br.edge_dist is not None:
                f = mx.forward(cat.body.yaw)
                q = cat.body.pos + f * (cat.desc.body_half + cat.desc.legs[1].neutral[2] + br.edge_dist)
                l = mx.left(cat.body.yaw)
                RL.DrawLine3D(T(q + l * 0.1 + mx.UP * 0.005), T(q - l * 0.1 + mx.UP * 0.005), (255, 50, 50, 255))
            for a, b in zip(self.trail, self.trail[1:]):
                RL.DrawLine3D(T(a), T(b), (120, 200, 255, 160))

    def draw_hud(self, fps_sim):
        cat = self.cat
        b, g, br = cat.body, cat.gait, cat.brain
        gait = "gallop" if g.w_gallop > 0.5 else "trot" if g.w_trot > 0.5 else "walk"
        lines = [
            f"zona [{self.zone + 1}] {self.zone_names[self.zone]}   sim x{self.speed:g}{'  PAUSA' if self.paused else ''}",
            f"estado: {br.state}   v={b.speed:.2f} m/s   marcha={gait}  f={g.freq:.2f} Hz  duty={g.duty:.2f}",
            f"agachado={b.crouch:.2f}  sentado={br.sit_w:.2f}  borde={'%.2f m' % br.edge_dist if br.edge_dist is not None else '-'}"
            f"  salto listo={'sí' if br.anticipating else 'no'}  caídas_no_pedidas={cat.unrequested_falls}",
            "patas: " + "  ".join(f"{l.d.name}:{'S' if l.state == STANCE else 'w' if l.state == SWING else 'a'}" for l in g.legs),
        ]
        if br.refused > 0:
            lines.append("salto rechazado: no hay aterrizaje alcanzable")
        y = 8
        for s_ in lines:
            RL.DrawText(s_.encode(), 10, y, 18, (235, 235, 240, 255))
            y += 22
        # diagrama de marcha (últimos 2 s): un rectángulo por tramo de apoyo
        H = 12
        x0, y0 = 10, y + 6
        hist = np.array(self.contact_hist[-240:], bool) if self.contact_hist else np.zeros((0, 4), bool)
        RL.DrawRectangle(x0 - 2, y0 - 2, 244, 4 * (H + 3) + 4, (20, 20, 25, 180))
        for li, name in enumerate(["HL", "FL", "HR", "FR"]):
            RL.DrawText(name.encode(), x0 + 246, y0 + li * (H + 3) - 1, 12, LEG_COL[name])
            if len(hist) == 0:
                continue
            c = np.concatenate([[False], hist[:, li], [False]])
            starts = np.nonzero(~c[:-1] & c[1:])[0]
            ends = np.nonzero(c[:-1] & ~c[1:])[0]
            for a_, b_ in zip(starts, ends):
                RL.DrawRectangle(x0 + int(a_), y0 + li * (H + 3), int(b_ - a_), H, LEG_COL[name])
        RL.DrawText("WASD mover · Shift correr · Ctrl acechar · Espacio saltar · C sentarse · 1-0 zonas · R reiniciar · "
                    "F1-F4 capas · M malla · K esqueleto · P pausa".encode(), 10, RL.GetScreenHeight() - 26, 16,
                    (200, 200, 210, 255))
        RL.DrawFPS(RL.GetScreenWidth() - 90, 8)

    # ------------------------------------------------------------------- loop
    def run(self):
        self.contact_hist = []
        shot_i = 0
        os.makedirs(self.outdir, exist_ok=True)
        frame_ms = []
        while not rl.window_should_close():
            t_frame = time.perf_counter()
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
            self.update_camera(dt)
            rl.begin_drawing()
            rl.clear_background(rl.Color(*WORLD_BACKGROUND))
            rl.begin_mode_3d(self.camera)
            self.draw_world()
            if self.show["mesh"]:
                self.mesh.draw()
            self.draw_cat(Gt)
            rl.end_mode_3d()
            if self.show["hud"]:
                self.draw_hud(0)
            rl.end_drawing()
            frame_ms.append((time.perf_counter() - t_frame) * 1000)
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
        if frame_ms:
            fm = np.array(frame_ms[5:] or frame_ms)
            print(f"frame: media {fm.mean():.1f} ms, p95 {np.percentile(fm, 95):.1f} ms")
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

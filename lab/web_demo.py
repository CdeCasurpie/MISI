"""Headless browser adapter; no renderer or browser APIs in the controller."""
from __future__ import annotations

import json

import numpy as np

from lab.core.brain import CatInput
from lab.core.cat import Cat
from lab.core.legs import STANCE
from lab.core.skeleton import SkeletonDesc
from lab.sim import ScenarioInput, Telemetry
from lab.world.rooms import build_lab
from tools.run_scenarios import check


class WebDemo:
    def __init__(self, config):
        self.config = config
        s = config["skeleton"]
        self.skeleton = SkeletonDesc(s["names"], np.array(s["parents"]),
                                     np.array(s["local_r"]), np.array(s["local_t"]))
        self.scenario = config["scenario"]
        self.pose = np.zeros((len(self.skeleton.names), 12), dtype=np.float32)
        self.reset("free")

    def reset(self, mode):
        world, spawns = build_lab()
        self.cat = Cat(self.skeleton, world, seed=self.scenario.get("seed", 1))
        self.cat.spawn(*spawns[self.scenario["spawn"]])
        self.mode = mode
        self.tick = 0
        self.total = round(self.scenario["duration"] / self.cat.p.dt)
        self.timeline = ScenarioInput(self.scenario)
        self.trace = []
        self.telemetry = Telemetry(self.cat) if mode == "benchmark" else None
        self.result = None

    def advance(self, count, move, gait, jump, sit):
        movement = np.asarray(move, dtype=float) if self.mode == "free" else None
        for i in range(count):
            t = self.tick * self.cat.p.dt
            if self.mode == "benchmark":
                if self.tick == self.total:
                    break
                inp = self.timeline.at(t)
            else:
                inp = CatInput(move=movement, mode=gait, jump=jump and i == 0, sit=sit and i == 0)
            self.cat.step(inp)
            if self.telemetry is not None:
                self.telemetry.sample(t, k=self.tick)
                self.trace.append(self.cat.body.pos.copy())
            self.tick += 1
            if self.telemetry is not None and self.tick == self.total:
                self.result = self.compare()

    def compare(self):
        trace = np.asarray(self.trace)
        metrics, fails = check(self.scenario, self.cat, self.telemetry, trace)
        reference = self.config["reference"]
        indices = reference["indices"]
        drift = np.linalg.norm(trace[indices] - np.asarray(reference["positions"]), axis=1)
        max_drift_mm = float(drift.max() * 1000)
        state_changes = sum(self.telemetry.rows[idx]["state"] != expected
                            for idx, expected in zip(indices, reference["states"]))
        return dict(metrics=metrics, fails=fails, drift_mm=max_drift_mm, state_changes=state_changes,
                    close=bool(max_drift_mm <= 2 and state_changes == 0))

    def snapshot(self, debug):
        cat = self.cat
        gt, gr = cat.skeleton()
        self.pose[:, :9] = gr.reshape(-1, 9)
        self.pose[:, 9:] = gt
        plan = cat.body.jump or cat.brain.plan or cat.brain.ready_plan
        return dict(
            position=cat.body.pos.tolist(), state=cat.brain.state,
            speed=float(cat.body.speed), tick=self.tick, dt=cat.p.dt, total=self.total,
            air=not cat.body.grounded, result=self.result,
            jumps=int(cat.brain.jumps_ok), falls=int(cat.unrequested_falls),
            contacts=[leg.foot.tolist() for leg in cat.gait.legs if leg.state == STANCE] if debug else [],
            arc=[plan.pos_at(t).tolist() for t in np.linspace(0, plan.T, 25)] if debug and plan else [],
        )

    def handle(self, payload):
        request = json.loads(payload)
        if request["type"] == "reset":
            self.reset(request["mode"])
        else:
            self.advance(request["count"], request["move"], request["gait"], request["jump"], request["sit"])
        return json.dumps(self.snapshot(request["debug"]), allow_nan=False)

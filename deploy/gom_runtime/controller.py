"""Chooses which policy runs, hands over between them, and catches falls. numpy only.

    controller = Controller.from_folder("deploy/bundles")
    controller.start(sensors)                 # robot standing at controller.start_pose()
    controller.walk(0.15)                     # requests; carried out over the next steps
    targets = controller.step(sensors)        # every 20 ms: {joint name: target angle, URDF radians}

Roles: "walk" and "crouch" (needed), "sit" and "fall" (optional). Which bundle plays which role is set in ROLES or
passed in, so a retrained policy is a one-line change.

Handovers copy what scripts/express.py tested in simulation: the walk policy stops and stands for 2 s before the
crouch policy takes over, the crouch policy stands 1 s before a greeting, and the walk policy stands 0.5 s before
walking off.
"""

import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from .bundle import Bundle
from .scripted import Expressions, turn_command_for
from .skills import BodySkill, GaitSkill, Shared

ROLES = {"walk": "paw-stride-v1", "crouch": "paw-crouch-v1", "sit": "paw-sitdown-v1", "fall": "paw-fall-v1"}


@dataclass
class Settings:
    # Fall detector (walk and crouch only). Placeholder values, not tuned: the walk policy recovers from 0.4 m/s
    # pushes in simulation, and the fall policy was trained from up to 15 deg of tilt with a fast topple.
    fall_tilt_deg: float = 35.0  # fall when tilted this far
    fall_tilt_fast_deg: float = 20.0  # ... or this far while tipping faster than fall_rate
    fall_rate: float = 1.5  # rad/s, roll/pitch rate from the gyro
    stand_before_switch_s: float = 2.0  # walk policy stands still this long before another policy takes over
    settle_s: float = 1.0  # crouch policy stands this long before a greeting
    walk_start_s: float = 0.5  # walk policy stands this long before it walks off
    resume_max_tilt_deg: float = 15.0  # resume() only when held this upright
    bare_arm: bool = False  # arms without the mascot shell: allow the 110 deg greetings


class Controller:
    def __init__(self, bundles, expressions=None, settings=None):
        self.settings = settings or Settings()
        self.expressions = expressions
        self.walk_skill = GaitSkill(bundles["walk"], expressions)
        self.crouch_skill = GaitSkill(bundles["crouch"], expressions)
        self.sit_skill = BodySkill(bundles["sit"]) if "sit" in bundles else None
        self.fall_skill = BodySkill(bundles["fall"]) if "fall" in bundles else None
        skills = [s for s in (self.walk_skill, self.crouch_skill, self.sit_skill, self.fall_skill) if s]
        if len({s.dt for s in skills}) != 1 or len({s.spec["model_hash"] for s in skills}) != 1:
            raise ValueError("bundles differ in control rate or robot model")
        if self.walk_skill.default != self.crouch_skill.default or self.walk_skill.filter != self.crouch_skill.filter:
            raise ValueError("walk and crouch policies differ in stance or action filter (scripts/express.py requires both equal)")
        self.dt = skills[0].dt
        limits = self.crouch_skill.spec["limits"]
        self.limits = {j: list(v) for j, v in limits.items()}
        if self.settings.bare_arm and expressions:
            for joint in self.crouch_skill.spec["arms"]["joints"]:
                self.limits[joint] = [-expressions.bare_arm, expressions.bare_arm]
        self.mode = None
        self.goal = None
        self.events = []  # (time s, message), for logging

    @classmethod
    def from_folder(cls, folder, roles=None, settings=None):
        folder = Path(folder)
        roles = {**ROLES, **(roles or {})}
        bundles = {role: Bundle(folder / name) for role, name in roles.items() if name and (folder / name).exists()}
        expressions = Expressions(folder / "expressions.json") if (folder / "expressions.json").exists() else None
        return cls(bundles, expressions, settings)

    # ---- start and requests
    def start_pose(self):
        """Joint targets to bring the robot to (slowly, see loop.ramp_to) before start()."""
        return dict(self.crouch_skill.default)

    def start(self, sensors):
        self.shared = Shared(self.start_pose(), sensors.yaw)
        self.time = 0.0
        self._switch("crouch")
        self.goal = None

    def walk(self, speed, yaw_rate=None):
        """Walk at speed m/s (0 = step in place). yaw_rate None holds the current heading, else turns at yaw_rate rad/s.
        Turning in place (speed 0) at a set rate goes through the policy's measured rate table when it has one."""
        if yaw_rate is not None and float(speed) == 0.0:
            yaw_rate = turn_command_for(yaw_rate, self.walk_skill.spec["steering"].get("turn_rate_table"))
        self.goal = ("walk", float(speed), None if yaw_rate is None else float(yaw_rate))

    def turn(self, degrees):
        """Turn in place by an angle (+ = left), then stand."""
        self.goal = ("walk", 0.0, ("turn", float(degrees)))

    def stop(self):
        self.goal = ("walk", 0.0, 0.0) if self.mode == "walk" else None

    def crouch(self, drop_m):
        self.goal = ("crouch", float(drop_m))

    def greet(self, name):
        if not self.expressions or name not in self.expressions.motions:
            raise ValueError(f"unknown greeting {name!r}")
        if name in self.expressions.needs_bare_arm and not self.settings.bare_arm:
            raise ValueError(f"{name} raises the arm to 110 deg: only without the arm shell (Settings.bare_arm)")
        self.goal = ("greet", name)

    def sit(self):
        if not self.sit_skill:
            raise ValueError("no sit-down policy loaded")
        self.goal = ("sit",)

    def resume(self):
        """After a fall or sitting: a person has stood the robot up at the start pose. Hands back to the crouch policy."""
        self.goal = ("resume",)

    # ---- every control step
    def step(self, sensors):
        if self.mode in ("walk", "crouch") and self.fall_skill and self._falling(sensors):
            self._switch("fall")
            self.goal = None
        self._pursue(sensors)
        skill = self.active
        if skill is not None:
            obs = skill.observe(sensors, self.shared)
            action = skill.net(obs)
            if not np.all(np.isfinite(action)):
                raise FloatingPointError(f"{skill.bundle.name} produced a non-finite action")
            skill.act(action, sensors, self.shared)
            self.shared.tick += 1
        self.time += self.dt
        if self.mode == "fall" and self.time - self.since >= self.fall_skill.spec.get("episode_s", 3.0):
            self._switch("down")  # trained for 3 s: hold the landing pose until resume()
        return {j: min(max(v, self.limits[j][0]), self.limits[j][1]) for j, v in self.shared.targets.items()}

    # ---- internals
    def _log(self, message):
        self.events.append((round(self.time, 2), message))

    def _switch(self, mode):
        skill = {"walk": self.walk_skill, "crouch": self.crouch_skill, "sit": self.sit_skill, "fall": self.fall_skill}.get(mode)
        if skill is not None:
            skill.enter(self.shared)
        self.mode, self.active, self.since = mode, skill, self.time
        self._log(f"mode {mode}")

    def _falling(self, sensors):
        s = self.settings
        tilt = sensors.tilt
        rate = math.hypot(sensors.gyro[0], sensors.gyro[1])
        return tilt > math.radians(s.fall_tilt_deg) or (tilt > math.radians(s.fall_tilt_fast_deg) and rate > s.fall_rate)

    def _still_since(self):
        """Seconds the walk policy has been commanded to stand still (no forward or turning command)."""
        if self.walk_skill.stepping() or self.walk_skill.pending is not None or self.walk_skill.busy:
            self._stood = None
            return 0.0
        if getattr(self, "_stood", None) is None:
            self._stood = self.time
        return self.time - self._stood

    def _to_crouch(self):
        """From walking: stop, stand still, then hand over. True once the crouch policy runs."""
        if self.mode == "crouch":
            return True
        if self.mode == "walk":
            if self.walk_skill.stepping() and self.walk_skill.pending is None:
                self.walk_skill.pending = (0.0, 0.0)
            if self._still_since() >= self.settings.stand_before_switch_s:
                self._switch("crouch")
                return True
        return False

    def _pursue(self, sensors):
        goal = self.goal
        if goal is None or self.mode in ("fall",):
            return
        kind = goal[0]
        if kind == "resume":
            if self.mode in ("sit", "down") and sensors.tilt < math.radians(self.settings.resume_max_tilt_deg):
                self.shared.filtered = None
                self.shared.head.heading_ref = sensors.yaw
                self._switch("crouch")
            self.goal = None
        elif self.mode in ("sit", "down"):
            return  # only resume() leaves these
        elif kind == "walk":
            if self.mode == "crouch":
                c = self.crouch_skill
                if c.expression is None:
                    c.drop_goal = 0.0
                if not c.busy:
                    self._switch("walk")
                return
            if self.mode == "walk" and self.time - self.since >= self.settings.walk_start_s:
                self.walk_skill.pending = goal[1:]
                self.goal = None
        elif kind == "crouch":
            if self._to_crouch() and self.crouch_skill.expression is None:
                self.crouch_skill.drop_goal = min(max(goal[1], 0.0), self.crouch_skill.max_drop)
                self.goal = None
        elif kind == "greet":
            if self._to_crouch() and not self.crouch_skill.busy and self.time - self.since >= self.settings.settle_s:
                self.crouch_skill.expression = (goal[1], 0.0)
                self._log(f"greet {goal[1]}")
                self.goal = None
        elif kind == "sit":
            if self.mode == "crouch" and not self.crouch_skill.busy:
                self._switch("sit")
                self.goal = None
            elif self.mode == "walk":
                if self.walk_skill.stepping() and self.walk_skill.pending is None:
                    self.walk_skill.pending = (0.0, 0.0)
                if self._still_since() >= self.settings.stand_before_switch_s:
                    self._switch("sit")
                    self.goal = None

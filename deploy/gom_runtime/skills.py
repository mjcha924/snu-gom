"""One trained policy plus the code that ran around it in training: inputs in, joint targets out. numpy only.

GaitSkill  walk and crouch policies (snu_gom_walk/env.py GomEnv, snu_gom_walk/crouch.py GomCrouchEnv): 10 leg actions
           around a reference pose, action filter, scripted head and arms, steering.
BodySkill  sit-down and protective-fall policies (skills/sitstand.py, skills/fall.py): legs, neck and arms (14 actions)
           around the policy's own stance pose.

Both are driven the same way every control step: obs = skill.observe(sensors, shared); action = skill.net(obs);
skill.act(action, sensors, shared). Shared holds what carries over when the controller switches policies.
"""

import math

import numpy as np

from .scripted import ArmSwing, HeadState, Steering, head_targets

NECK = ("neck_yaw_joint", "neck_pitch_joint")


class Shared:
    def __init__(self, targets, yaw=0.0):
        self.targets = dict(targets)  # last joint targets sent, URDF radians
        self.tick = 0  # control steps since start; drives the gait clock
        self.phase_offset = 0.0
        self.filtered = None  # leg targets after the action filter, {joint: rad}
        self.head = HeadState(yaw)


class _Skill:
    def __init__(self, bundle):
        self.bundle = bundle
        self.spec = spec = bundle.spec
        self.net = bundle.net
        self.dt = spec["control_dt"]
        a = spec["action"]
        self.joints = list(a["joints"])
        self.default = spec["default_pose"]
        self.neutral = np.array([self.default[j] for j in self.joints])
        limits = np.array([spec["limits"][j] for j in self.joints])
        self.lo, self.hi = limits[:, 0], limits[:, 1]
        self.speed = np.array(a["speed_limits"])
        self.knees = [(self.joints.index(j), bound) for j, bound in (a.get("knee_min_flex") or {}).items()]
        self.actions = np.zeros(len(self.joints))

    def _legs_from(self, shared):
        return np.array([shared.targets[j] for j in self.joints])

    def _limit(self, desired, shared):
        desired = np.clip(desired, self.lo, self.hi)
        for index, bound in self.knees:  # knees only on their natural side (left +, right -)
            desired[index] = max(desired[index], bound) if "left" in self.joints[index] else min(desired[index], bound)
        previous = self._legs_from(shared)
        step = self.speed * self.dt
        new = previous + np.clip(desired - previous, -step, step)
        shared.targets.update(zip(self.joints, new.tolist()))
        return new

    def _joint_blocks(self, block, sensors, hide=None):
        hide = hide or {}
        if block["kind"] == "joint_pos":
            return [sensors.joint_pos[j] - self.default[j] - hide.get(j, (0.0, 0.0))[0] for j in block["joints"]]
        return [(sensors.joint_vel[j] - hide.get(j, (0.0, 0.0))[1]) * block["scale"] for j in block["joints"]]


class GaitSkill(_Skill):
    def __init__(self, bundle, expressions=None):
        super().__init__(bundle)
        spec = self.spec
        self.scales = np.array(spec["action"]["scales"])
        self.filter = spec["action"]["filter"]
        self.period = spec["gait"]["period"]
        self.commands = np.zeros(3)
        self.steering = Steering(spec["steering"], self.period) if spec.get("steering") else None
        self.arms = ArmSwing(spec["arms"]) if spec["arms"]["joints"] else None
        self.crouch = spec.get("crouch")
        if self.crouch:
            self.rows = np.array(self.crouch["rows"])
            self.max_drop = self.crouch["max_drop"]
        self.drop, self.drop_goal = 0.0, 0.0
        self.drop_rate = self.crouch["default_rate"] if self.crouch else 0.0
        self.pending = None  # (forward m/s, yaw request) applied at the next act(), as GomEnv.apply_schedule
        self.expressions = expressions
        self.expression = None  # (name, seconds since it started)
        self.shown = None  # expression pose applied at the last act(): hidden from the next observation

    # ---- state
    def enter(self, shared):
        """Take over from whatever ran before: keep the targets, re-express them as this policy's last action."""
        legs = self._legs_from(shared)
        if shared.filtered is None:
            shared.filtered = dict(zip(self.joints, legs.tolist()))
        self.commands[:] = 0
        self.pending = None
        self.drop = self.drop_goal = 0.0
        self.expression = self.shown = None
        if self.steering:
            self.steering.hold = False
            self.steering.turn.active = self.steering.turn.done = False
        self.actions = (legs - self.reference()) / self.scales

    def reference(self):
        if not self.crouch:
            return self.neutral
        x = min(max(self.drop / self.max_drop, 0.0), 1.0) * (len(self.rows) - 1)
        low = min(int(math.floor(x)), len(self.rows) - 2)
        return self.rows[low] + (self.rows[low + 1] - self.rows[low]) * (x - low)

    def stepping(self):
        if not self.spec["gait"]["stepping"]:
            return False
        steer = self.spec.get("steering")
        active = self.commands[0] > 0.005
        if steer:
            active = active or abs(self.commands[2]) > steer["stepping_yaw"]
        return bool(active)

    def phase(self, shared):
        return (shared.tick * self.dt / self.period + shared.phase_offset) % 1.0

    @property
    def busy(self):
        """Still moving between commands: crouching, greeting or turning."""
        turning = self.steering is not None and self.steering.turn.active and not self.steering.turn.done
        return self.expression is not None or abs(self.drop - self.drop_goal) > 1e-6 or turning

    # ---- one control step
    def observe(self, sensors, shared):
        hide = {}
        if self.shown is not None:  # scripts/express.py: the policy never saw the scripted head offset in training
            pose, ahead = self.shown
            head = self.spec["head"]
            for k, (joint, channel) in enumerate(zip(NECK, ("yaw", "pitch"))):
                hide[joint] = (math.radians(pose[channel]) / head["signs"][k],
                               math.radians(ahead[channel] - pose[channel]) / 1e-3 / head["signs"][k])
        out = []
        for block in self.spec["observation"]:
            kind = block["kind"]
            if kind == "ang_vel":
                out += list(np.asarray(sensors.gyro) * block["scale"])
            elif kind == "gravity":
                out += list(sensors.gravity)
            elif kind == "commands":
                out += list(self.commands * np.asarray(block["scale"]))
            elif kind in ("joint_pos", "joint_vel"):
                out += self._joint_blocks(block, sensors, hide)
            elif kind == "last_action":
                out += list(self.actions)
            elif kind == "clock":
                phase = self.phase(shared) * 2 * math.pi
                out += [math.sin(phase), math.cos(phase)] if self.stepping() else [0.0, 0.0]
            else:
                raise ValueError(f"unknown observation block {kind!r}")
        return np.array(out)

    def act(self, action, sensors, shared):
        dt = self.dt
        pose = None
        if self.expression is not None:
            name, t = self.expression
            pose = self.expressions.pose(name, t)
            ahead = self.expressions.pose(name, t + 1e-3)
            self.expression = (name, t + dt) if t + dt < self.expressions.duration(name) else None
        if self.crouch:
            if pose is not None:
                self.drop = min(pose["drop"] / 1000, self.max_drop)
            else:
                step = self.drop_rate * dt
                self.drop += min(max(self.drop_goal - self.drop, -step), step)
            self.commands[:] = [0.0, self.drop, 0.0]
        baseline = self.reference()
        desired = baseline + np.clip(action, -1, 1) * self.scales
        if self.filter:
            previous = np.array([shared.filtered[j] for j in self.joints])
            desired = self.filter * desired + (1 - self.filter) * previous
            shared.filtered = dict(zip(self.joints, desired.tolist()))
        legs = self._limit(desired, shared)
        self.actions = (legs - baseline) / self.scales
        if self.arms:
            joints = self.spec["arms"]["joints"]
            arms = self.arms.targets([self.default[j] for j in joints], self.phase(shared), self.commands[0], dt)
            if pose is not None:
                arms = arms + np.radians([pose["left"], pose["right"]]) * np.asarray(self.spec["arms"]["forward_signs"])
            shared.targets.update(zip(joints, np.asarray(arms).tolist()))
        if self.steering:
            if self.pending is not None:
                offset = self.steering.apply(self.commands, *self.pending, sensors.yaw, shared.tick, dt)
                if offset is not None:
                    shared.phase_offset = offset
                self.pending = None
            self.steering.update(self.commands, sensors.yaw, dt)
        head = self.spec["head"]
        if head:
            neck = head_targets(head, shared.head, sensors, dt, self.commands, self.stepping(), self.phase(shared),
                                self.steering.turn if self.steering else None)
            if pose is not None:
                limits = np.asarray(head["limits"])
                neck = np.clip(neck + np.radians([pose["yaw"], pose["pitch"]]) / np.asarray(head["signs"]), limits[:, 0], limits[:, 1])
            shared.targets.update(zip(head["joints"], np.asarray(neck).tolist()))
        self.shown = (pose, ahead) if pose is not None else None


class BodySkill(_Skill):
    def __init__(self, bundle):
        super().__init__(bundle)
        a = self.spec["action"]
        self.up, self.down = np.array(a["scale_up"]), np.array(a["scale_down"])
        self.command = float(self.spec["sit_command"])

    def to_offset(self, action):
        return np.where(action > 0, action * self.up, action * self.down)

    def to_action(self, offset):
        return np.where(offset > 0, offset / self.up, offset / self.down)

    def enter(self, shared):
        self.actions = self.to_action(self._legs_from(shared) - self.neutral)

    @property
    def busy(self):
        return False

    def observe(self, sensors, shared):
        out = []
        for block in self.spec["observation"]:
            kind = block["kind"]
            if kind == "ang_vel":
                out += list(np.asarray(sensors.gyro) * block["scale"])
            elif kind == "gravity":
                out += list(sensors.gravity)
            elif kind == "sit_command":
                out.append(self.command)
            elif kind in ("joint_pos", "joint_vel"):
                out += self._joint_blocks(block, sensors)
            elif kind == "last_action":
                out += list(self.actions)
            else:
                raise ValueError(f"unknown observation block {kind!r}")
        return np.array(out)

    def act(self, action, sensors, shared):
        new = self._limit(self.neutral + self.to_offset(np.clip(action, -1, 1)), shared)
        self.actions = self.to_action(new - self.neutral)


def make_skill(bundle, expressions=None):
    if bundle.task in ("walk", "crouch"):
        return GaitSkill(bundle, expressions)
    return BodySkill(bundle)

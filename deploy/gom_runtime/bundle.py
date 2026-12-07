"""Load a policy bundle written by deploy/export.py: spec.json plus the network weights. numpy only."""

import json
from pathlib import Path

import numpy as np

SPEC_VERSION = 1
BLOCK_SIZES = {"ang_vel": 3, "gravity": 3, "commands": 3, "sit_command": 1, "clock": 2}


class Network:
    """The trained actor: input normalizer, then an ELU multilayer perceptron. Outputs the mean action (no noise)."""

    def __init__(self, weights):
        self.mean = np.asarray(weights["obs_mean"], dtype=float)
        self.std = np.asarray(weights["obs_std"], dtype=float)
        self.eps = float(weights["obs_eps"])
        self.layers = [(np.asarray(weights[f"w{i}"], dtype=float), np.asarray(weights[f"b{i}"], dtype=float))
                       for i in range(int(weights["layers"]))]

    @property
    def inputs(self):
        return self.layers[0][0].shape[1]

    @property
    def outputs(self):
        return self.layers[-1][0].shape[0]

    def __call__(self, obs):
        x = (np.asarray(obs, dtype=float) - self.mean) / (self.std + self.eps)
        for i, (w, b) in enumerate(self.layers):
            x = x @ w.T + b
            if i < len(self.layers) - 1:
                x = np.where(x > 0, x, np.expm1(np.minimum(x, 0.0)))
        return x


class Bundle:
    def __init__(self, folder):
        self.folder = Path(folder)
        self.spec = json.loads((self.folder / "spec.json").read_text())
        if self.spec.get("spec_version") != SPEC_VERSION:
            raise ValueError(f"{self.folder}: spec version {self.spec.get('spec_version')}, runtime expects {SPEC_VERSION}; re-export")
        with np.load(self.folder / "weights.npz") as weights:
            self.weights = dict(weights)
        self.net = Network(self.weights)
        size = sum(len(b["joints"]) if "joints" in b else BLOCK_SIZES.get(b["kind"], len(self.action_joints))
                   for b in self.spec["observation"])
        if size != self.net.inputs or self.net.outputs != len(self.action_joints):
            raise ValueError(f"{self.folder}: spec and network sizes differ ({size} vs {self.net.inputs} inputs)")

    @property
    def name(self):
        return self.spec["policy"]

    @property
    def task(self):
        return self.spec["task"]

    @property
    def dt(self):
        return self.spec["control_dt"]

    @property
    def action_joints(self):
        return self.spec["action"]["joints"]

    def self_check(self, atol=1e-4):
        """The numpy network reproduces the outputs torch gave at export."""
        out = self.net(self.weights["check_obs"])
        return float(np.abs(out - self.weights["check_out"]).max()) <= atol


def load_bundles(folder):
    """{policy name: Bundle} for every bundle under folder."""
    return {path.parent.name: Bundle(path.parent) for path in sorted(Path(folder).glob("*/spec.json"))}

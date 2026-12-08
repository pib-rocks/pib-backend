"""Epoch budgets (training.epochs, 8 Dec 2026): a fixed number of steps on any machine, a checkpoint after every
epoch, and a training stopped part-way that is started again ends with the same network."""

import json

import numpy as np
import pytest

from skill_lab.pipeline import train_pipeline as TP

torch = pytest.importorskip("torch")


def _data(d, seeds=range(60, 70)):
    rng = np.random.default_rng(3)
    d.mkdir(parents=True, exist_ok=True)
    with open(d / "meta_0.jsonl", "w") as fh:
        for s in seeds:
            T = int(rng.integers(60, 120))
            np.savez(d / f"ep_{s}.npz", obs=rng.normal(size=(T, 14)).astype(np.float32),
                     act=rng.normal(size=(T, 7)).astype(np.float32), seg=np.zeros(T, int))
            fh.write(json.dumps({"seed": s, "keep": True}) + "\n")


def _recipe(epochs=2.0, loader="windowed", minutes=None):
    return {"network": {"history_frames": 8, "history_stride_ticks": 5, "chunk": 10, "width": 32, "depth": 2},
            "training": {"epochs": epochs, "minutes": minutes, "batch": 64, "lr": 1e-3, "loader": loader,
                         "val_every_seed_mod": 5, "val_seed_rest": 2}, "relative": [[0, 6, 0]]}


class _P:
    def __init__(self, job_dir):
        self.job_dir = job_dir
        self.updates = []

    def update(self, stage, frac, message="", **extra):
        self.updates.append((stage, frac, message))


def _weights(npz):
    z = np.load(npz, allow_pickle=True)
    return {k: z[k] for k in z.files if k != "info"}


def test_epochs_fix_the_steps(tmp_path):
    _data(tmp_path / "data")
    info = TP.train(_P(tmp_path), tmp_path / "data", _recipe(epochs=1.5), tmp_path / "skill" / "p.npz", 1)
    n = info["train_samples"]
    assert info["steps"] == info["steps_target"] == int(np.ceil(1.5 * n / 64))
    assert info["epochs_target"] == 1.5 and abs(info["epochs"] - 1.5) < 64 / n + 1e-9
    assert not list((tmp_path / "skill" / "checkpoints").glob("*.pt"))     # removed when the training has finished


def test_stopped_training_goes_on_to_the_same_network(tmp_path):
    _data(tmp_path / "data")
    whole = TP.train(_P(tmp_path), tmp_path / "data", _recipe(), tmp_path / "a" / "p.npz", 1)
    per_epoch = int(np.ceil(whole["train_samples"] / 64))
    with pytest.raises(RuntimeError, match="stopped after"):           # a crash after the first epoch's checkpoint
        TP.train(_P(tmp_path), tmp_path / "data", _recipe(), tmp_path / "b" / "p.npz", 1, _stop_after=per_epoch + 3)
    assert len(list((tmp_path / "b" / "checkpoints").glob("*.pt"))) == 1
    again = TP.train(_P(tmp_path), tmp_path / "data", _recipe(), tmp_path / "b" / "p.npz", 1)
    assert again["resumed_from_step"] == per_epoch and again["steps"] == whole["steps"]
    a, b = _weights(tmp_path / "a" / "p.npz"), _weights(tmp_path / "b" / "p.npz")
    assert a.keys() == b.keys() and all(np.array_equal(a[k], b[k]) for k in a)
    assert again["val_loss"] == whole["val_loss"]


def test_stored_and_windowed_give_the_same_network(tmp_path):
    _data(tmp_path / "data")
    s = TP.train(_P(tmp_path), tmp_path / "data", _recipe(loader="stored"), tmp_path / "s" / "p.npz", 1)
    w = TP.train(_P(tmp_path), tmp_path / "data", _recipe(loader="windowed"), tmp_path / "w" / "p.npz", 1)
    a, b = _weights(tmp_path / "s" / "p.npz"), _weights(tmp_path / "w" / "p.npz")
    assert all(np.array_equal(a[k], b[k]) for k in a) and s["val_loss"] == w["val_loss"]


def test_minutes_cap_an_epoch_budget(tmp_path):
    _data(tmp_path / "data")
    info = TP.train(_P(tmp_path), tmp_path / "data", _recipe(epochs=10_000, minutes=0.01), tmp_path / "c" / "p.npz", 1)
    assert info["steps"] < info["steps_target"]


def test_estimate_from_epochs(monkeypatch):
    from skill_lab import estimates
    monkeypatch.setattr(estimates, "speeds", lambda: {"trainings": []})
    monkeypatch.setattr(estimates, "benchmark", lambda: {"cores": __import__("os").cpu_count(),
                                                         "measured_at": "2026-12-08T00:00:00+00:00",
                                                         "training": {"networks": {"1024x3_b2048": 0.2}}})
    recipe = {"network": {"width": 1024, "depth": 3}, "training": {"epochs": 7, "minutes": None, "batch": 2048}}
    t = estimates.training_minutes("some_scene", recipe, 1500)
    steps = 7 * int(np.ceil(1000 * 1500 / 2048))
    assert t["epochs"] == 7 and abs(t["minutes"] - (steps * 0.2 / 60 + 1)) < 1e-6 and t["quality"] == "speed test"
    capped = estimates.training_minutes("some_scene", {**recipe, "training": {**recipe["training"], "minutes": 10}}, 1500)
    assert capped["minutes"] == 11 and capped["capped"]            # 7 epochs need ~17 min here: the cap holds
    old = estimates.training_minutes("some_scene", {"network": {"width": 1024, "depth": 3},
                                                    "training": {"minutes": 30, "batch": 2048}}, 1500)
    assert old == {"minutes": 31.0, "epochs": None, "basis": "the recipe's training time", "quality": "budget"}

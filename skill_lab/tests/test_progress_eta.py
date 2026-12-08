"""Time left in the Queue (9 Dec 2026): pauses while pib is busy are not slow progress, and a training counts the
steps it still has to do at its own speed, so a pause or a resume from a checkpoint does not throw the minutes off."""

import json
import time
import types

import numpy as np
import pytest

from skill_lab.pipeline import common
from skill_lab.pipeline import train_pipeline as TP

from test_epoch_budget import _data, _recipe


class _Clock:
    def __init__(self):
        self.t = 1000.0

    def time(self):
        return self.t


def _clock_in(module, monkeypatch, fn):
    """Only this module's clock (the time module itself stays as it is for everything else)."""
    monkeypatch.setattr(module, "time", types.SimpleNamespace(time=fn, sleep=time.sleep, monotonic=time.monotonic,
                                                              perf_counter=time.perf_counter, strftime=time.strftime))


def _eta(job_dir):
    return json.loads((job_dir / "progress.json").read_text())["stage_eta_s"]


def test_pauses_stay_out_of_the_time_left(tmp_path, monkeypatch):
    clock = _Clock()
    _clock_in(common, monkeypatch, clock.time)
    p = common.Progress(tmp_path, {"data": ("Demonstrations", 1.0)})
    p.update("data", 0.0, "starting")
    clock.t += 100
    p.update("data", 0.5, "half")
    assert _eta(tmp_path) == 100.0                        # 100 s for half: 100 s to go
    p.note("paused: pib busy (pib's CPU)", paused="pib's CPU")
    clock.t += 300
    p.note("paused: pib busy (a skill runs on pib)", paused="a skill runs on pib")
    assert _eta(tmp_path) == 100.0                        # frozen while paused, not growing
    p.note("going on: pib is no longer busy", paused=None)
    clock.t += 100
    p.update("data", 0.75, "three quarters")
    assert _eta(tmp_path) == pytest.approx(200 / 0.75 - 200, abs=0.1)   # 200 s of work, not 500 s with the pause


def test_a_stage_can_give_its_own_time_left(tmp_path, monkeypatch):
    clock = _Clock()
    _clock_in(common, monkeypatch, clock.time)
    p = common.Progress(tmp_path, {"train": ("Training", 1.0), "test": ("Tests", 1.0)})
    p.update("train", 0.6, "epoch 4.2 of 7", eta_s=600)
    assert _eta(tmp_path) == 600.0
    p.note("paused: pib busy (the motors move)", paused="the motors move")
    clock.t += 50
    assert p.current == "train" and _eta(tmp_path) == 600.0
    p.note("going on: pib is no longer busy", paused=None)
    p.update("test", 0.0, "starting")                    # another stage: elapsed / fraction again
    clock.t += 10
    p.update("test", 0.5, "5 of 10")
    assert _eta(tmp_path) == pytest.approx(10.0, abs=0.1)


class _Rec:
    def __init__(self):
        self.updates = []

    def update(self, stage, frac, message="", eta_s=None, **extra):
        self.updates.append((frac, eta_s))


def test_training_time_left_counts_its_steps_after_a_resume(tmp_path, monkeypatch):
    pytest.importorskip("torch")
    _data(tmp_path / "data")
    whole = TP.train(_Rec(), tmp_path / "data", _recipe(), tmp_path / "a" / "p.npz", 1)
    total = whole["steps_target"]
    per_epoch = int(np.ceil(whole["train_samples"] / 64))
    with pytest.raises(RuntimeError, match="stopped after"):
        TP.train(_Rec(), tmp_path / "data", _recipe(), tmp_path / "b" / "p.npz", 1, _stop_after=per_epoch + 3)

    class _SlowClock:                                     # each look at the clock: one more second of training
        t = 0.0

        @classmethod
        def time(cls):
            cls.t += 1.0
            return cls.t

    _clock_in(TP, monkeypatch, _SlowClock.time)
    rec = _Rec()
    again = TP.train(rec, tmp_path / "data", _recipe(), tmp_path / "b" / "p.npz", 1)
    assert again["resumed_from_step"] == per_epoch
    steps = [(round(f * total), eta) for f, eta in rec.updates]
    assert all(eta is not None and eta >= 0 for _, eta in steps) and steps[-1] == (total, 0.0)
    first_step, first_eta = steps[0]
    # a few seconds per step at this run's speed, for the steps still to go: the steps before the resume do not
    # make it look fast (the old elapsed / fraction said about 0 here)
    assert (total - first_step) * 1.0 <= first_eta <= (total - first_step) * 3.0

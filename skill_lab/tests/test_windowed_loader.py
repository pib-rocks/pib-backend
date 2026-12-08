"""The windowed loader (training.loader "windowed", 8 Dec 2026) gives the stored loader's samples, statistics and
validation split, built per batch from each tick stored once."""

import json

import numpy as np
import pytest

from skill_lab.pipeline import train_pipeline as TP

RECIPE = {"network": {"history_frames": 8, "history_stride_ticks": 5, "chunk": 10},
          "training": {"val_every_seed_mod": 3, "val_seed_rest": 1}, "relative": [[0, 6, 0]]}


def _write(d, seeds, segs=2, teach_from=None, rng=None, keep=None):
    """Demonstrations like record_demos writes them: ep_<seed>.npz (obs 14, act 7, seg, teach) and meta lines."""
    rng = rng or np.random.default_rng(0)
    d.mkdir(parents=True, exist_ok=True)
    with open(d / "meta_0.jsonl", "a") as fh:
        for s in seeds:
            T = int(rng.integers(40, 160))
            seg = np.sort(rng.integers(0, segs, T))
            z = {"obs": rng.normal(size=(T, 14)).astype(np.float32), "act": rng.normal(size=(T, 7)).astype(np.float32),
                 "seg": seg}
            if teach_from is not None:
                z["teach"] = (np.arange(T) >= min(T - 1, teach_from)).astype(np.int8)
            np.savez(d / f"ep_{s}.npz", **z)
            fh.write(json.dumps({"seed": s, "keep": True if keep is None else keep(s)}) + "\n")


def _same(W, Xtr, Ytr, Xva, Yva):
    X, Y = W.gather(np.arange(len(Xtr)))
    assert np.array_equal(X, Xtr) and np.array_equal(Y, Ytr)
    X, Y = W.gather(np.arange(len(Xva)), "val")
    assert np.array_equal(X, Xva) and np.array_equal(Y, Yva)


def test_windowed_equals_stored(tmp_path):
    _write(tmp_path / "data", range(10, 22), segs=3, keep=lambda s: s != 15)
    Xtr, Ytr, Xva, Yva, info = TP.load_dataset(tmp_path / "data", RECIPE)
    W, winfo = TP.load_windowed(tmp_path / "data", RECIPE)
    assert (W.n("train"), W.n("val")) == (len(Xtr), len(Xva))
    assert winfo["episodes"] == info["episodes"] == 11
    _same(W, Xtr, Ytr, Xva, Yva)
    (xm, xs), (ym, ys) = W.mean_std(rows=97)       # blocks that cut through demonstrations
    for a, b in ((xm, TP._mean_std(Xtr, rows=97)[0]), (xs, TP._mean_std(Xtr, rows=97)[1]),
                 (ym, TP._mean_std(Ytr, rows=97)[0]), (ys, TP._mean_std(Ytr, rows=97)[1])):
        assert np.array_equal(a, b)
    assert W.nbytes() * 5 < Xtr.nbytes + Ytr.nbytes + Xva.nbytes + Yva.nbytes


def test_a_correction_round_and_two_folders(tmp_path):
    """A correction round's network part is history only: the samples are the teacher's ticks."""
    _write(tmp_path / "data", range(30, 38))
    _write(tmp_path / "data" / "corrections_x_r1", range(30, 34), teach_from=25, rng=np.random.default_rng(5))
    dirs = [tmp_path / "data", tmp_path / "data" / "corrections_x_r1"]
    Xtr, Ytr, Xva, Yva, info = TP.load_dataset(dirs, RECIPE)
    W, winfo = TP.load_windowed(dirs, RECIPE)
    assert info["corrections"] == winfo["corrections"] == 4
    assert winfo["ticks"] > W.n("train") + W.n("val")              # history-only ticks are stored, not samples
    _same(W, Xtr, Ytr, Xva, Yva)


def test_tiny_set_validates_on_training_data(tmp_path):
    _write(tmp_path / "data", [4, 7])                              # both in the validation split (mod 3 == 1)
    Xtr, Ytr, Xva, Yva, _ = TP.load_dataset(tmp_path / "data", RECIPE)
    assert Xva is Xtr
    W, _ = TP.load_windowed(tmp_path / "data", RECIPE)
    assert W.same and W.n("val") == W.n("train") == len(Xtr)
    _same(W, Xtr, Ytr, Xva, Yva)


def test_memory_mapped(tmp_path):
    _write(tmp_path / "data", range(40, 46))
    Xtr, Ytr, Xva, Yva, _ = TP.load_dataset(tmp_path / "data", RECIPE)
    W, info = TP.load_windowed(tmp_path / "data", RECIPE, mmap_dir=tmp_path / "mm")
    assert info["mmap"] and isinstance(W.F, np.memmap)
    _same(W, Xtr, Ytr, Xva, Yva)


def test_windowed_size_formula():
    # the dice recipe (VM, 22 Nov): ~2.1 M samples of 8 x 14 inputs and 10 x 7 targets
    stored = 2_100_000 * (112 + 70) * 4
    windowed = TP.windowed_bytes(2_200_000, 2_100_000, 14, 7, 60000, 112, 70)
    assert stored / windowed > 5
    assert windowed < 0.3 * 2**30


@pytest.mark.parametrize("loader", ["stored", "windowed"])
def test_train_runs_with_either_loader(tmp_path, loader, monkeypatch):
    pytest.importorskip("torch")
    _write(tmp_path / "data", range(50, 58))
    recipe = {**RECIPE, "network": {**RECIPE["network"], "width": 32, "depth": 1},
              "training": {**RECIPE["training"], "minutes": 0.02, "batch": 64, "lr": 1e-3, "loader": loader}}

    class P:
        job_dir = tmp_path

        def update(self, *a, **k):
            pass
    info = TP.train(P(), tmp_path / "data", recipe, tmp_path / "p.npz", 1)
    assert info["loader"] == loader and info["steps"] > 0 and (tmp_path / "p.npz").exists()

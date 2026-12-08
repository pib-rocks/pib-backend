import numpy as np
import pytest

from skill_lab import onnx_policy

pytest.importorskip("onnx")
pytest.importorskip("onnxruntime")


def tiny_npz(path, in_size=28, width=32, depth=2, K=10, A=7, seed=0):
    rng = np.random.default_rng(seed)
    sizes = [in_size] + [width] * depth + [K * A]
    z = {"n_hidden": depth, "K": K, "act_dim": A, "hist_n": 2, "hist_stride": 5,
         "x_mu": rng.normal(size=in_size), "x_sd": rng.uniform(0.5, 2, in_size),
         "y_mu": rng.normal(size=K * A), "y_sd": rng.uniform(0.5, 2, K * A)}
    for i in range(depth + 1):
        z[f"W{i}"] = rng.normal(0, 1 / np.sqrt(sizes[i]), (sizes[i], sizes[i + 1]))
        z[f"b{i}"] = rng.normal(0, 0.1, sizes[i + 1])
    for i in range(depth):
        z[f"g{i}"] = rng.uniform(0.8, 1.2, width)
        z[f"be{i}"] = rng.normal(0, 0.1, width)
    np.savez(path, **z)


def test_export_matches_numpy(tmp_path):
    tiny_npz(tmp_path / "net.npz")
    check = onnx_policy.export(tmp_path / "net.npz", tmp_path / "net.onnx")
    assert check["passed"] and check["max_abs_diff"] < 1e-4
    pol = onnx_policy.OnnxPolicy(tmp_path / "net.onnx", hist_n=2, hist_stride=5, K=10, act_dim=7)
    out = pol.forward(np.zeros((3, 28), np.float32))
    assert out.shape == (3, 70)
    assert onnx_policy.sha256(tmp_path / "net.onnx") == onnx_policy.sha256(tmp_path / "net.onnx")


def test_a_policy_json_says_which_camera_rule_its_network_learned_with(tmp_path):
    import json
    tiny_npz(tmp_path / "net.npz")
    onnx_policy.export(tmp_path / "net.npz", tmp_path / "net.onnx")
    spec = {"file": "net.onnx", "input": {"history_frames": 2, "history_stride_ticks": 5}, "output": {"chunk": 10, "act_dim": 7}}
    (tmp_path / "old.json").write_text(json.dumps(spec))
    (tmp_path / "new.json").write_text(json.dumps({**spec, "camera_centre": "offset_20261121"}))
    assert onnx_policy.OnnxPolicy.from_policy_json(tmp_path / "old.json").camera_centre == "push"
    assert onnx_policy.OnnxPolicy.from_policy_json(tmp_path / "new.json").camera_centre == "offset_20261121"


def _episodes(folder, seeds, T=12, teach_none=()):
    import json
    folder.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(0)
    with open(folder / "meta_1.jsonl", "w") as fh:
        for s in seeds:
            obs, act = rng.normal(size=(T, 4)).astype(np.float32), rng.normal(size=(T, 3)).astype(np.float32)
            extra = {"teach": np.zeros(T, np.int8)} if s in teach_none else {}
            np.savez(folder / f"ep_{s}.npz", obs=obs, act=act, seg=np.zeros(T, np.int8), **extra)
            fh.write(json.dumps({"seed": s, "keep": True}) + "\n")


RECIPE = {"network": {"history_frames": 2, "history_stride_ticks": 1, "chunk": 2}, "relative": [[0, 1, 0]],
          "training": {"val_every_seed_mod": 20, "val_seed_rest": 7}}


def test_the_dataset_is_sized_first_and_split_as_before(tmp_path):
    """21 Nov: load_dataset sizes its arrays first and fills them one demonstration at a time (stacking copies
    held twice the data). Same samples, same order, same split as before: seeds with seed % 20 == 7 validate;
    all validation -> train on it too; no validation -> the last demonstration; no teacher ticks -> left out."""
    from skill_lab.pipeline import train_pipeline as TP
    _episodes(tmp_path / "a", [1, 7, 2, 40], teach_none=(40,))
    Xtr, Ytr, Xva, Yva, info = TP.load_dataset(tmp_path / "a", RECIPE)
    ep = {s: TP._episode_xy(tmp_path / "a" / f"ep_{s}.npz", 2, 1, 2, [[0, 1, 0]]) for s in (1, 2, 7)}
    assert np.array_equal(Xtr, np.concatenate([ep[1][0], ep[2][0]])) and np.array_equal(Ytr, np.concatenate([ep[1][1], ep[2][1]]))
    assert np.array_equal(Xva, ep[7][0]) and np.array_equal(Yva, ep[7][1])
    assert info == {"episodes": 4, "max_ticks": 12, "corrections": 0} and Xtr.dtype == np.float32
    _episodes(tmp_path / "b", [7, 27])
    Xtr, _, Xva, _, _ = TP.load_dataset(tmp_path / "b", RECIPE)
    assert Xtr is Xva and len(Xtr) == 24
    _episodes(tmp_path / "c", [3, 4])
    Xtr, _, Xva, _, _ = TP.load_dataset(tmp_path / "c", RECIPE)
    assert len(Xtr) == 12 and np.array_equal(Xva, TP._episode_xy(tmp_path / "c" / "ep_4.npz", 2, 1, 2, [[0, 1, 0]])[0])


def test_mean_and_std_in_blocks_match_numpy():
    from skill_lab.pipeline import train_pipeline as TP
    a = (np.random.default_rng(1).normal(size=(70000, 5)) * [1, 10, 0.01, 100, 3] + [5, -2, 0, 1000, 0.5]).astype(np.float32)
    mu, sd = TP._mean_std(a, rows=6000)
    assert np.allclose(mu, a.astype(np.float64).mean(0), rtol=1e-6, atol=1e-6)
    assert np.allclose(sd, a.astype(np.float64).std(0), rtol=1e-5) and mu.dtype == np.float32


def test_a_training_that_will_not_fit_says_so_before_loading(tmp_path, monkeypatch):
    """21 Nov: a training holding more than the VM's memory froze it for over 2 hours. load_dataset sizes the
    samples first and refuses with a message when they will not fit in what the Skill Lab has left."""
    from skill_lab.pipeline import common, train_pipeline as TP
    _episodes(tmp_path / "a", [1, 7, 2])
    assert common.memory_room() > 0
    monkeypatch.setattr(common, "memory_room", lambda: 100 << 20)
    with pytest.raises(RuntimeError, match="not enough memory for this training"):
        TP.load_dataset(tmp_path / "a", RECIPE)
    monkeypatch.setattr(common, "memory_room", lambda: 4 << 30)
    assert len(TP.load_dataset(tmp_path / "a", RECIPE)[0]) == 24


def test_memory_room_counts_the_container_and_the_machine():
    """22 Nov: the 8 GB VM's desktop, browser and pib containers use ~3 GB; a 5 GB container limit alone would let a
    training push the VM into swap. The room is the smaller of the container's and the machine's."""
    from skill_lab.pipeline import common
    G = 1 << 30
    files = {"/sys/fs/cgroup/memory.max": str(5 * G), "/sys/fs/cgroup/memory.current": str(1 * G),
             "/proc/meminfo": "MemTotal: 7400000 kB\nMemAvailable: 3145728 kB\n"}
    assert common.memory_room(files.get) == 3 * G
    files["/proc/meminfo"] = "MemAvailable: 8388608 kB\n"
    assert common.memory_room(files.get) == 4 * G
    assert common.memory_room({"/proc/meminfo": "MemAvailable: 1048576 kB"}.get) == 1 * G
    assert common.memory_room({}.get) == 1 << 62

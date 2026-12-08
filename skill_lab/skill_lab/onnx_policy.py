"""Networks as ONNX: export the laptop's numpy networks (pibsim/policy_big.py npz) without PyTorch,
check the export against the original, and run it with ONNX Runtime (twin runs, the ROS runner).

The graph contains the whole network including the input standardisation (clipped to +-10) and the
output de-standardisation, so a caller feeds the raw observation history and gets the raw chunk:
    input  "obs_history": float32 [batch, history_frames * frame_size]
    output "chunk":       float32 [batch, chunk * act_dim]
"""

from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path

import numpy as np

OPSET = 17
GELU_C = math.sqrt(2.0 / math.pi)


def _npz(path: Path) -> dict:
    z = np.load(path, allow_pickle=False)
    n = int(z["n_hidden"])
    return {
        "n": n,
        "W": [z[f"W{i}"].astype(np.float32) for i in range(n + 1)],
        "b": [z[f"b{i}"].astype(np.float32) for i in range(n + 1)],
        "g": [z[f"g{i}"].astype(np.float32) for i in range(n)],
        "be": [z[f"be{i}"].astype(np.float32) for i in range(n)],
        "x_mu": z["x_mu"].astype(np.float32), "x_sd": z["x_sd"].astype(np.float32),
        "y_mu": z["y_mu"].astype(np.float32), "y_sd": z["y_sd"].astype(np.float32),
        "K": int(z["K"]), "act_dim": int(z["act_dim"]),
        "hist_n": int(z["hist_n"]), "hist_stride": int(z["hist_stride"]),
        "obs_keep": int(z["obs_keep"]) if "obs_keep" in z.files else None,
    }


def numpy_forward(net: dict, x: np.ndarray) -> np.ndarray:
    """The reference: exactly pibsim.policy_big.BigPolicy.forward."""
    h = np.clip((np.asarray(x, np.float32) - net["x_mu"]) / net["x_sd"], -10.0, 10.0)
    for i in range(net["n"]):
        h = h @ net["W"][i] + net["b"][i]
        mu = h.mean(-1, keepdims=True)
        var = ((h - mu) ** 2).mean(-1, keepdims=True)
        h = (h - mu) / np.sqrt(var + 1e-5) * net["g"][i] + net["be"][i]
        h = 0.5 * h * (1.0 + np.tanh(GELU_C * (h + 0.044715 * h ** 3)))
    h = h @ net["W"][net["n"]] + net["b"][net["n"]]
    return h * net["y_sd"] + net["y_mu"]


def build_model(net: dict, producer: str = "pib-skill-lab"):
    import onnx
    from onnx import TensorProto, helper, numpy_helper

    inits, nodes = [], []

    def const(name, arr):
        inits.append(numpy_helper.from_array(np.asarray(arr, np.float32), name))
        return name

    d_in, d_out = net["x_mu"].shape[0], net["y_mu"].shape[0]
    const("x_mu", net["x_mu"]), const("x_sd", net["x_sd"]), const("y_mu", net["y_mu"]), const("y_sd", net["y_sd"])
    const("c_half", 0.5), const("c_one", 1.0), const("c_gelu", GELU_C), const("c_cube", 0.044715), const("c_three", 3.0)
    nodes += [helper.make_node("Sub", ["obs_history", "x_mu"], ["x0"]),
              helper.make_node("Div", ["x0", "x_sd"], ["x1"]),
              helper.make_node("Clip", ["x1", const("c_lo", -10.0), const("c_hi", 10.0)], ["h0"])]
    cur = "h0"
    for i in range(net["n"]):
        const(f"W{i}", net["W"][i]), const(f"b{i}", net["b"][i]), const(f"g{i}", net["g"][i]), const(f"be{i}", net["be"][i])
        nodes += [
            helper.make_node("MatMul", [cur, f"W{i}"], [f"m{i}"]),
            helper.make_node("Add", [f"m{i}", f"b{i}"], [f"a{i}"]),
            helper.make_node("LayerNormalization", [f"a{i}", f"g{i}", f"be{i}"], [f"n{i}"], axis=-1, epsilon=1e-5),
            # tanh GELU: 0.5 h (1 + tanh(c (h + 0.044715 h^3)))
            helper.make_node("Pow", [f"n{i}", "c_three"], [f"p{i}"]),
            helper.make_node("Mul", [f"p{i}", "c_cube"], [f"q{i}"]),
            helper.make_node("Add", [f"n{i}", f"q{i}"], [f"r{i}"]),
            helper.make_node("Mul", [f"r{i}", "c_gelu"], [f"s{i}"]),
            helper.make_node("Tanh", [f"s{i}"], [f"t{i}"]),
            helper.make_node("Add", [f"t{i}", "c_one"], [f"u{i}"]),
            helper.make_node("Mul", [f"n{i}", f"u{i}"], [f"v{i}"]),
            helper.make_node("Mul", [f"v{i}", "c_half"], [f"h{i + 1}"]),
        ]
        cur = f"h{i + 1}"
    n = net["n"]
    const(f"W{n}", net["W"][n]), const(f"b{n}", net["b"][n])
    nodes += [helper.make_node("MatMul", [cur, f"W{n}"], ["mo"]),
              helper.make_node("Add", ["mo", f"b{n}"], ["ao"]),
              helper.make_node("Mul", ["ao", "y_sd"], ["so"]),
              helper.make_node("Add", ["so", "y_mu"], ["chunk"])]
    graph = helper.make_graph(
        nodes, "pib_skill_policy",
        [helper.make_tensor_value_info("obs_history", TensorProto.FLOAT, ["batch", d_in])],
        [helper.make_tensor_value_info("chunk", TensorProto.FLOAT, ["batch", d_out])],
        initializer=inits)
    model = helper.make_model(graph, producer_name=producer, opset_imports=[helper.make_opsetid("", OPSET)])
    model.ir_version = min(model.ir_version, 9)
    onnx.checker.check_model(model)
    return model


def export(npz_path: Path, onnx_path: Path, check_samples: int = 256, seed: int = 0) -> dict:
    """Write policy.onnx and return the check: largest difference to the numpy network."""
    import onnx

    net = _npz(Path(npz_path))
    model = build_model(net)
    onnx_path = Path(onnx_path)
    onnx_path.parent.mkdir(parents=True, exist_ok=True)
    onnx.save(model, str(onnx_path))
    rng = np.random.default_rng(seed)
    x = (net["x_mu"] + rng.normal(0, 1.5, (check_samples, net["x_mu"].shape[0])) * net["x_sd"]).astype(np.float32)
    ref = numpy_forward(net, x)
    got = OnnxPolicy(onnx_path, hist_n=net["hist_n"], hist_stride=net["hist_stride"], K=net["K"],
                     act_dim=net["act_dim"]).forward(x)
    diff = float(np.max(np.abs(ref - got)))
    scale = float(np.max(np.abs(ref)))
    return {"max_abs_diff": diff, "max_abs_output": scale, "samples": check_samples,
            "passed": diff <= 1e-4 * max(1.0, scale), "net": {k: net[k] for k in ("n", "K", "act_dim", "hist_n", "hist_stride")},
            "inputs": int(net["x_mu"].shape[0]), "outputs": int(net["y_mu"].shape[0]),
            "params": int(sum(w.size for w in net["W"]) + sum(b.size for b in net["b"]) + sum(g.size for g in net["g"]) * 2)}


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


class OnnxPolicy:
    """Drop-in for pibsim.policy_big.BigPolicy (predict(x) -> (K, act_dim)), run by ONNX Runtime."""

    def __init__(self, path: Path, hist_n: int = 8, hist_stride: int = 5, K: int = 10, act_dim: int = 7,
                 threads: int = 1):
        import onnxruntime as ort
        so = ort.SessionOptions()
        so.intra_op_num_threads = threads
        so.inter_op_num_threads = 1
        self.sess = ort.InferenceSession(str(path), sess_options=so, providers=["CPUExecutionProvider"])
        self.hist_n, self.hist_stride, self.K, self.act_dim = hist_n, hist_stride, K, act_dim
        self.obs_keep = None
        self.in_size = int(self.sess.get_inputs()[0].shape[1])
        self.x_mu = np.zeros(self.in_size, np.float32)   # only its size is read (pibsim's policy loops)

    @classmethod
    def from_policy_json(cls, policy_json: Path, threads: int = 1) -> "OnnxPolicy":
        spec = json.loads(Path(policy_json).read_text())
        pol = cls(Path(policy_json).parent / spec["file"], spec["input"]["history_frames"],
                  spec["input"]["history_stride_ticks"], spec["output"]["chunk"], spec["output"]["act_dim"], threads)
        pol.camera_centre = spec.get("camera_centre", "push")     # blocks_generic.CAMERA_CENTRE: the rule it learned with
        return pol

    def forward(self, x: np.ndarray) -> np.ndarray:
        x = np.asarray(x, np.float32)
        single = x.ndim == 1
        out = self.sess.run(["chunk"], {"obs_history": x[None] if single else x})[0]
        return out[0] if single else out

    def predict(self, x: np.ndarray) -> np.ndarray:
        return self.forward(x).astype(np.float64).reshape(self.K, self.act_dim)

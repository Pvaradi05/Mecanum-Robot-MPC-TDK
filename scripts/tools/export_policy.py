"""Exports the actor of an RSL-RL (5.x) MLP checkpoint as a standalone policy, without Isaac Lab or rsl_rl:
<run>/exported/policy.pt (TorchScript) and policy.onnx, both obs (1, D) -> deterministic action (1, A), with the
observation normalizer built in. Checks that both match the checkpoint computed by hand (numpy).

    python scripts/tools/export_policy.py logs/rsl_rl/<experiment>/<run>/model_<it>.pt
"""

import argparse
import os

import numpy as np
import torch
from torch import nn


class Policy(nn.Module):
    """obs -> (obs - mean) / (std + eps) -> MLP (ELU) -> action mean, as rsl_rl's MLPModel in deterministic mode."""

    def __init__(self, sd: dict[str, torch.Tensor], eps: float = 1e-2):  # eps: rsl_rl EmpiricalNormalization default
        super().__init__()
        self.register_buffer("mean", sd["obs_normalizer._mean"].clone())
        self.register_buffer("std", sd["obs_normalizer._std"].clone())
        self.eps = eps
        n = 1 + max(int(k.split(".")[1]) for k in sd if k.startswith("mlp."))
        layers: list[nn.Module] = []
        for i in range(n):
            if f"mlp.{i}.weight" in sd:
                w = sd[f"mlp.{i}.weight"]
                lin = nn.Linear(w.shape[1], w.shape[0])
                lin.weight.data.copy_(w)
                lin.bias.data.copy_(sd[f"mlp.{i}.bias"])
                layers.append(lin)
            else:
                layers.append(nn.ELU())
        self.mlp = nn.Sequential(*layers)

    def forward(self, obs: torch.Tensor) -> torch.Tensor:
        return self.mlp((obs - self.mean) / (self.std + self.eps))


def numpy_policy(sd: dict[str, torch.Tensor], obs: np.ndarray) -> np.ndarray:
    x = (obs - sd["obs_normalizer._mean"].numpy()) / (sd["obs_normalizer._std"].numpy() + 1e-2)
    i = 0
    while f"mlp.{i}.weight" in sd:
        x = x @ sd[f"mlp.{i}.weight"].numpy().T + sd[f"mlp.{i}.bias"].numpy()
        if f"mlp.{i + 2}.weight" in sd:
            x = np.where(x > 0, x, np.expm1(x))  # ELU
        i += 2
    return x


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("checkpoint")
    args = parser.parse_args()

    sd = torch.load(args.checkpoint, map_location="cpu", weights_only=True)["actor_state_dict"]
    policy = Policy(sd).eval()
    obs_dim = sd["obs_normalizer._mean"].shape[-1]
    out_dir = os.path.join(os.path.dirname(os.path.abspath(args.checkpoint)), "exported")
    os.makedirs(out_dir, exist_ok=True)

    jit_path = os.path.join(out_dir, "policy.pt")
    torch.jit.script(policy).save(jit_path)
    onnx_path = os.path.join(out_dir, "policy.onnx")
    torch.onnx.export(
        policy, torch.zeros(1, obs_dim), onnx_path, input_names=["obs"], output_names=["actions"], opset_version=17,
        dynamic_axes={"obs": {0: "batch"}, "actions": {0: "batch"}}, dynamo=False,
    )

    # self-check on observations drawn around the training statistics
    rng = np.random.default_rng(0)
    std = sd["obs_normalizer._std"].numpy()
    obs = (sd["obs_normalizer._mean"].numpy() + 2.0 * std * rng.standard_normal((256, obs_dim))).astype(np.float32)
    ref = numpy_policy(sd, obs.astype(np.float64))
    jit = torch.jit.load(jit_path)
    with torch.no_grad():
        err_jit = np.abs(jit(torch.from_numpy(obs)).numpy() - ref).max()
    err_onnx = float("nan")
    try:
        import onnxruntime as ort

        sess = ort.InferenceSession(onnx_path, providers=["CPUExecutionProvider"])
        err_onnx = np.abs(sess.run(None, {"obs": obs})[0] - ref).max()
    except ImportError:
        pass
    print(f"[export] obs {obs_dim} -> action {ref.shape[1]}; max |diff| vs numpy: jit {err_jit:.2e}, onnx {err_onnx:.2e}")
    print(f"[export] {jit_path}\n[export] {onnx_path}")


if __name__ == "__main__":
    main()

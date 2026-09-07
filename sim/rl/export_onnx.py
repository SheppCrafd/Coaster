"""export_onnx.py -- trained .pt actor-critic -> deterministic actor .onnx for the Pi."""

from __future__ import annotations

import os
import sys

# torch.onnx's exporter prints check-mark progress lines; force UTF-8 on our
# streams so a cp1252 Windows console can't kill the export on UnicodeEncodeError.
for _s in (sys.stdout, sys.stderr):
    try:
        _s.reconfigure(encoding="utf-8", errors="replace")
    except (AttributeError, ValueError):
        pass

sys.path.insert(0, os.path.dirname(__file__))

import torch                                   # noqa: E402
from net import RecurrentActorCritic, ActorOnnx   # noqa: E402
from env import OBS_DIM                        # noqa: E402


def export(pt_path: str, onnx_path: str) -> None:
    ck = torch.load(pt_path, map_location="cpu", weights_only=True)
    ac = RecurrentActorCritic(ck["hidden"])
    ac.load_state_dict(ck["state_dict"])
    ac.eval()
    actor = ActorOnnx(ac).eval()
    obs = torch.zeros(1, OBS_DIM)
    h = torch.zeros(ac.gru.num_layers, 1, ck["hidden"])
    torch.onnx.export(
        actor, (obs, h), onnx_path,
        input_names=["obs", "h_in"], output_names=["action", "h_out", "loc"],
        opset_version=17,
        dynamo=True,            # the TorchScript exporter is gone in torch 2.14
        external_data=False,    # one self-contained .onnx (no .onnx.data sidecar) for the Pi
    )
    import datetime as _dt
    print(f"{_dt.datetime.now():%H:%M:%S} exported {onnx_path}  "
          f"(hidden={ck['hidden']}, sensor={ck.get('sensor')}, "
          f"from step {ck.get('step', '?')})")


if __name__ == "__main__":
    src = sys.argv[1]
    export(src, sys.argv[2] if len(sys.argv) > 2 else src.replace(".pt", ".onnx"))

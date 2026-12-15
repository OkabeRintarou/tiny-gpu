"""M0 Python / CPU PyTorch toolchain smoke test."""

import numpy as np
import torch


def test_torch_cpu_and_numpy() -> None:
    assert "+cpu" in torch.__version__, f"Expected CPU PyTorch wheel, got {torch.__version__}"
    assert not torch.cuda.is_available()

    g = torch.Generator(device="cpu").manual_seed(0)
    a = torch.randn((4, 8), dtype=torch.float32, generator=g)
    b = torch.randn((8, 4), dtype=torch.float32, generator=g)
    c_torch = (a @ b).numpy()
    c_np = a.numpy() @ b.numpy()
    np.testing.assert_allclose(c_torch, c_np, rtol=1e-5, atol=1e-5)

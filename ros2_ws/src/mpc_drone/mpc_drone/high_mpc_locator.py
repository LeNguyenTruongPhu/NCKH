from __future__ import annotations

import os
import sys
from pathlib import Path


def _is_high_mpc_root(path: Path) -> bool:
    return (path / "high_mpc" / "__init__.py").is_file()


def find_high_mpc_root(start: Path | None = None) -> Path:
    env_path = os.environ.get("HIGH_MPC_DIR") or os.environ.get("HIGH_MPC_PATH")
    if env_path:
        candidate = Path(env_path).expanduser().resolve()
        if _is_high_mpc_root(candidate):
            return candidate

    start_path = (start or Path(__file__)).resolve()
    for parent in start_path.parents:
        candidate = parent / "high_mpc"
        if _is_high_mpc_root(candidate):
            return candidate

    raise FileNotFoundError(
        "Cannot find 'high_mpc' project root. Set HIGH_MPC_DIR to the folder "
        "that contains high_mpc/__init__.py (example: /home/truongphu/mo_phong/high_mpc)."
    )


def ensure_high_mpc_on_path() -> Path:
    root = find_high_mpc_root()
    root_str = str(root)
    if root_str not in sys.path:
        sys.path.insert(0, root_str)
    return root


def mpc_v1_so_path(high_mpc_root: Path) -> str:
    return str(high_mpc_root / "high_mpc" / "mpc" / "saved" / "mpc_v1.so")


def high_mpc_so_path(high_mpc_root: Path) -> str:
    return str(high_mpc_root / "high_mpc" / "mpc" / "saved" / "high_mpc.so")


"""Print a development-environment report (stdlib only, read-only).

Usage:
    python scripts/env_report.py            # human readable
    python scripts/env_report.py --json     # machine readable

It never installs or changes anything. Safe to run on any OS.
"""

from __future__ import annotations

import argparse
import importlib.metadata as md
import json
import os
import platform
import shutil
import subprocess
import sys
from typing import Any

PACKAGES = [
    "numpy", "scipy", "opencv-python", "opencv-contrib-python", "av", "torch",
    "torchvision", "pybullet", "gymnasium", "stable-baselines3", "optuna",
    "fastapi", "uvicorn", "osqp", "pytest", "segmentation-models-pytorch",
]


def _run(cmd: list[str], timeout: float = 15.0) -> str | None:
    exe = shutil.which(cmd[0])
    if exe is None:
        return None
    try:
        out = subprocess.run([exe, *cmd[1:]], capture_output=True, text=True,
                             timeout=timeout, check=False)
        return (out.stdout or out.stderr).strip()
    except (OSError, subprocess.SubprocessError) as exc:
        return f"error: {exc}"


def _ram_bytes() -> int | None:
    if sys.platform == "win32":
        import ctypes

        class MemStatus(ctypes.Structure):
            _fields_ = [("dwLength", ctypes.c_ulong), ("dwMemoryLoad", ctypes.c_ulong),
                        ("ullTotalPhys", ctypes.c_ulonglong), ("ullAvailPhys", ctypes.c_ulonglong),
                        ("ullTotalPageFile", ctypes.c_ulonglong), ("ullAvailPageFile", ctypes.c_ulonglong),
                        ("ullTotalVirtual", ctypes.c_ulonglong), ("ullAvailVirtual", ctypes.c_ulonglong),
                        ("ullAvailExtendedVirtual", ctypes.c_ulonglong)]

        st = MemStatus()
        st.dwLength = ctypes.sizeof(MemStatus)
        if ctypes.windll.kernel32.GlobalMemoryStatusEx(ctypes.byref(st)):  # type: ignore[attr-defined]
            return int(st.ullTotalPhys)
        return None
    try:
        return os.sysconf("SC_PAGE_SIZE") * os.sysconf("SC_PHYS_PAGES")
    except (ValueError, OSError, AttributeError):
        return None


def collect() -> dict[str, Any]:
    pkgs: dict[str, str | None] = {}
    for name in PACKAGES:
        try:
            pkgs[name] = md.version(name)
        except md.PackageNotFoundError:
            pkgs[name] = None

    torch_info: dict[str, Any] = {}
    if pkgs.get("torch"):
        try:
            import torch  # noqa: PLC0415

            torch_info = {
                "cuda_available": torch.cuda.is_available(),
                "torch_cuda_runtime": torch.version.cuda,
                "device": torch.cuda.get_device_name(0) if torch.cuda.is_available() else None,
            }
        except Exception as exc:  # report, never crash
            torch_info = {"error": repr(exc)}

    disk = shutil.disk_usage(os.getcwd())
    ram = _ram_bytes()
    return {
        "python": sys.version.split()[0],
        "python_executable": sys.executable,
        "bits": platform.architecture()[0],
        "os": platform.platform(),
        "machine": platform.machine(),
        "cpu_logical": os.cpu_count(),
        "ram_gib": round(ram / 2**30, 1) if ram else None,
        "disk_free_gib": round(disk.free / 2**30, 1),
        "packages": pkgs,
        "torch": torch_info,
        "nvidia_smi": _run(["nvidia-smi", "--query-gpu=name,driver_version,memory.total",
                            "--format=csv,noheader"]),
        "nvidia_smi_cuda_line": next((ln.strip() for ln in (_run(["nvidia-smi"]) or "").splitlines()
                                      if "CUDA Version" in ln), None),
        "nvcc": _run(["nvcc", "--version"]),
        "ffmpeg": next(iter((_run(["ffmpeg", "-hide_banner", "-version"]) or "").splitlines()), None),
        "git": _run(["git", "--version"]),
    }


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--json", action="store_true")
    args = ap.parse_args()
    info = collect()
    if args.json:
        print(json.dumps(info, indent=2))
        return
    for key, val in info.items():
        if isinstance(val, dict):
            print(f"{key}:")
            for k, v in val.items():
                print(f"  {k:32s} {v if v is not None else '-- not installed / n/a'}")
        else:
            print(f"{key:20s} {val}")


if __name__ == "__main__":
    main()

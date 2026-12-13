#!/usr/bin/env python3
"""Build pinned ArduPilot SITL (arducopter) natively on Linux without Docker."""

import hashlib
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CACHE = ROOT / ".cache"
ARDUPILOT_DIR = CACHE / "ardupilot"
SRC_DIR = CACHE / "ardupilot-src"
PATCH_PATH = ROOT / "config/ardupilot-webots-clock.patch"
COMMIT = "dbe792162d06cab66c3475fd5556bf7a120f119e"
SUBMODULES = (
    "modules/waf",
    "modules/mavlink",
    "modules/gtest",
    "modules/DroneCAN/DSDL",
    "modules/DroneCAN/pydronecan",
    "modules/DroneCAN/dronecan_dsdlc",
    "modules/DroneCAN/libcanard",
    "modules/littlefs",
    "modules/lwip",
)


def run(cmd, **kwargs):
    print("+", " ".join(str(c) for c in cmd), flush=True)
    subprocess.run([str(c) for c in cmd], check=True, **kwargs)


def sha256_file(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def ensure_build_venv():
    """Isolated uv venv with ArduPilot's exact waf/pymavlink/empy/dronecan codegen deps."""
    venv = CACHE / "ardupilot-venv"
    py = venv / "bin/python"
    if not py.is_file():
        run(["uv", "venv", "--python", "3.12.11", str(venv)])
    # Install build-time codegen packages (empy 3.3.4 is required by ArduPilot waf)
    run(
        [
            "uv",
            "pip",
            "install",
            "--python",
            str(py),
            "empy==3.3.4",
            "future==1.0.0",
            "lxml",
            "pymavlink==2.4.49",
            "pexpect==4.9.0",
            "dronecan==1.0.27",
            "setuptools<81",
            "intelhex",
        ]
    )
    return py


def is_ready():
    stamp_path = ARDUPILOT_DIR / "build-stamp.json"
    binary = ARDUPILOT_DIR / "arducopter"
    if not (stamp_path.is_file() and binary.is_file() and os.access(binary, os.X_OK)):
        return False
    if not (ARDUPILOT_DIR / "default_params/copter.parm").is_file():
        return False
    if not (CACHE / "Webots_Python/protos/Iris.proto").is_file():
        return False
    try:
        stamp = json.loads(stamp_path.read_text())
    except ValueError:
        return False
    return (
        stamp.get("commit") == COMMIT
        and stamp.get("patch_sha256") == sha256_file(PATCH_PATH)
        and stamp.get("binary_sha256") == sha256_file(binary)
    )


def build_native():
    if is_ready():
        print(f"Native ArduPilot SITL up to date: {ARDUPILOT_DIR / 'arducopter'}", flush=True)
        return

    CACHE.mkdir(parents=True, exist_ok=True)
    py = ensure_build_venv()

    if not (SRC_DIR / ".git").exists():
        SRC_DIR.mkdir(parents=True, exist_ok=True)
        run(["git", "init", str(SRC_DIR)])
        run(["git", "-C", str(SRC_DIR), "remote", "add", "origin", "https://github.com/ArduPilot/ardupilot.git"])

    head = subprocess.run(
        ["git", "-C", str(SRC_DIR), "rev-parse", "HEAD"], capture_output=True, text=True
    ).stdout.strip()
    if head != COMMIT:
        run(["git", "-C", str(SRC_DIR), "fetch", "--depth", "1", "origin", COMMIT])
        run(["git", "-C", str(SRC_DIR), "checkout", "--force", "--detach", "FETCH_HEAD"])

    # Clean working tree before checking/applying patch
    run(["git", "-C", str(SRC_DIR), "checkout", "--", "."])
    run(["git", "-C", str(SRC_DIR), "submodule", "update", "--init", "--depth", "1", *SUBMODULES])

    # Apply Ironlark's Webots clock patch
    run(["git", "-C", str(SRC_DIR), "apply", "--check", str(PATCH_PATH)])
    run(["git", "-C", str(SRC_DIR), "apply", str(PATCH_PATH)])

    # Relax upstream -Werror=* flags so modern GCC (14/15/16+) and Clang (18+) compile cleanly,
    # and use lld if installed for faster linking.
    boards_py = SRC_DIR / "Tools/ardupilotwaf/boards.py"
    boards_txt = boards_py.read_text()
    marker = "        if cfg.options.Werror:\n"
    if marker in boards_txt:
        extra = (
            "        env.CFLAGS = [f for f in env.CFLAGS if not str(f).startswith('-Werror')]\n"
            "        env.CXXFLAGS = [f for f in env.CXXFLAGS if not str(f).startswith('-Werror')]\n"
        )
        if shutil.which("ld.lld"):
            extra += "        env.LINKFLAGS += ['-fuse-ld=lld']\n"
        boards_py.write_text(boards_txt.replace(marker, extra + marker, 1))

    env = os.environ.copy()
    env["PATH"] = str(py.parent) + os.pathsep + env.get("PATH", "")
    env["PYTHON"] = str(py)
    jobs = str(max(1, os.cpu_count() or 4))

    cfg_cmd = [str(py), str(SRC_DIR / "waf"), "configure", "--board", "sitl", "--disable-tests"]
    run(cfg_cmd, cwd=str(SRC_DIR), env=env)
    run([str(py), str(SRC_DIR / "waf"), "copter", f"-j{jobs}"], cwd=str(SRC_DIR), env=env)

    # Install minimal runtime artifacts into .cache/ardupilot (zero source tree needed at runtime!)
    ARDUPILOT_DIR.mkdir(parents=True, exist_ok=True)
    built_bin = SRC_DIR / "build/sitl/bin/arducopter"
    dst_bin = ARDUPILOT_DIR / "arducopter"
    shutil.copy2(built_bin, dst_bin)
    if shutil.which("strip"):
        subprocess.run(["strip", "--strip-unneeded", str(dst_bin)], check=False)

    dst_params = ARDUPILOT_DIR / "default_params"
    if dst_params.exists():
        shutil.rmtree(dst_params)
    shutil.copytree(SRC_DIR / "Tools/autotest/default_params", dst_params)

    dst_webots = CACHE / "Webots_Python"
    if dst_webots.exists():
        shutil.rmtree(dst_webots)
    shutil.copytree(SRC_DIR / "libraries/SITL/examples/Webots_Python", dst_webots)
    shutil.copy2(SRC_DIR / "COPYING.txt", CACHE / "ARDUPILOT-LICENSE.txt")
    (CACHE / "ardupilot-commit").write_text(COMMIT + "\n")

    stamp = {
        "commit": COMMIT,
        "patch_sha256": sha256_file(PATCH_PATH),
        "binary_sha256": sha256_file(dst_bin),
    }
    (ARDUPILOT_DIR / "build-stamp.json").write_text(json.dumps(stamp, indent=2) + "\n")
    print(f"Built native ArduPilot SITL: {dst_bin} ({dst_bin.stat().st_size / 1e6:.2f} MB)", flush=True)


if __name__ == "__main__":
    build_native()

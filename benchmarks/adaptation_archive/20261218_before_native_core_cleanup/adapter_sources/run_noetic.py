#!/usr/bin/env python3
"""Run a command in the project-local Focal environment, without host installs.

Only the isolated rootfs and benchmark workspace are writable in the child.
Upstream source is mounted read-only. Network is shared for sensor/bridge traffic.
No host ROS environment is inherited; the ROS master uses an isolated port.
"""
import os
from pathlib import Path
import shutil
import sys


def main():
    base = Path(__file__).resolve().parent
    root = base / "runtime/focal"
    work = base / "runtime/workspace"
    if not (root / "bin/bash").exists():
        sys.exit("Missing project-local Focal rootfs; see runtime_lock.json.")
    bwrap = shutil.which("bwrap")
    if not bwrap:
        sys.exit("bubblewrap is required for this isolated runtime.")
    work.mkdir(parents=True, exist_ok=True)
    logs = work / "upstream_fael_logs"
    logs.mkdir(exist_ok=True)
    args = [
        bwrap, "--unshare-user", "--uid", "0", "--gid", "0",
        "--unshare-pid", "--unshare-ipc", "--unshare-uts",
        "--die-with-parent", "--new-session", "--clearenv",
        "--bind", str(root), "/", "--proc", "/proc", "--dev", "/dev",
        "--ro-bind", str(Path("/etc/resolv.conf").resolve()), "/etc/resolv.conf",
        "--ro-bind", str(base / "upstream"), "/upstream",
        "--bind", str(logs), "/upstream/FAEL/files/exploration_data",
        "--ro-bind", str(base), "/integration",
        "--bind", str(work), "/workspace", "--tmpfs", "/tmp",
        "--chdir", "/workspace",
        "--setenv", "HOME", "/root",
        "--setenv", "PATH", "/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin",
        "--setenv", "LANG", "C.UTF-8",
        "--setenv", "DEBIAN_FRONTEND", "noninteractive",
        "--setenv", "ROS_MASTER_URI", "http://127.0.0.1:11371",
        "--setenv", "ROS_IP", "127.0.0.1",
        "--setenv", "PYTHONNOUSERSITE", "1",
        "--",
    ]
    command = sys.argv[1:] or ["/bin/bash"]
    os.execv(bwrap, args + command)


if __name__ == "__main__":
    main()

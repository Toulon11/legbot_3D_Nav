#!/usr/bin/env python3
"""Read-only audit of baseline source revisions and available runtimes.

This verifies preparation only; it does not build or run a baseline.
Exit 2 indicates missing/mismatched sources or no detected ROS 1/runtime backend.
"""
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess


def git(path, *args):
    result = subprocess.run(
        ["git", "-C", str(path), *args], capture_output=True, text=True,
        env={**os.environ, "GIT_NO_LAZY_FETCH": "1"},
    )
    return result.stdout.strip() if result.returncode == 0 else None


def main():
    base = Path(__file__).resolve().parent
    lock = json.loads((base / "upstream_lock.json").read_text())
    sources = []
    for entry in lock["sources"]:
        path = base / entry["directory"]
        revision = git(path, "rev-parse", "HEAD")
        status = git(path, "status", "--porcelain", "--untracked-files=normal")
        sources.append({
            "method": entry["method"], "revision": revision,
            "matches_lock": revision == entry["commit"],
            "clean": status == "", "status": status,
            "origin_matches_lock": git(path, "remote", "get-url", "origin") == entry["url"],
        })
    provenance = json.loads((base / "scene_provenance.json").read_text())
    mesh = base.parent / provenance["local_mesh"]["path"]
    mesh_matches = hashlib.sha256(mesh.read_bytes()).hexdigest() == provenance["local_mesh"]["sha256"]
    commands = {name: shutil.which(name) for name in (
        "roslaunch", "catkin_make", "docker", "podman", "apptainer", "singularity", "bwrap",
    )}
    native_ros1 = bool(commands["roslaunch"] and commands["catkin_make"])
    available_backends = [name for name in ("docker", "podman", "apptainer", "singularity") if commands[name]]
    local_noetic = bool(commands["bwrap"] and (base / "runtime/focal/opt/ros/noetic/setup.bash").exists())
    report = {
        "stage": "source_preparation_only", "sources": sources,
        "scene_mesh_matches_record": mesh_matches,
        "installed_ros_directories": sorted(p.name for p in Path("/opt/ros").glob("*")),
        "commands": commands, "native_ros1_on_path": native_ros1,
        "container_commands_available": available_backends,
        "local_isolated_noetic_setup_exists": local_noetic,
        "baseline_build_verification": "not_performed_by_this_check",
        "baseline_experiment_verification": "not_performed_by_this_check",
        "note": "A detected container command does not certify a working daemon/image or bridge.",
    }
    print(json.dumps(report, ensure_ascii=False, indent=2))
    sources_ok = all(s["matches_lock"] and s["clean"] and s["origin_matches_lock"] for s in sources)
    return 0 if sources_ok and mesh_matches and (native_ros1 or available_backends or local_noetic) else 2


if __name__ == "__main__":
    raise SystemExit(main())

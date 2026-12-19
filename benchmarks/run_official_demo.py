#!/usr/bin/env python3
"""Observe one official Noetic/Gazebo demo without publishing navigation inputs.

Run inside benchmarks/run_noetic.py after building the original workspaces.
Each method uses its documented default launch files and native controllers.
"""
import argparse
from collections import defaultdict
import csv
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import time

from gazebo_msgs.msg import ModelStates
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
import numpy as np
import rospy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, Float64

SOURCE = Path("/workspace/official_sources")
ENVIRONMENTS = {
    "HPHS": ("indoor_1.world", "robot", "/velodyne_points", "/state_estimation"),
    "TARE": ("garage.world", "robot", "/velodyne_points", "/state_estimation"),
    "FAEL": ("scene_1.world", "jackal", "/jackal/velodyne/velodyne_points", "/base_link/odometry"),
}


def xyz(point):
    return [point.x, point.y, point.z]


class Observer:
    def __init__(self, method, model, scan, odom, trajectory):
        self.clock = None
        self.first_clock = None
        self.pose = None
        self.start_pose = None
        self.meters = 0.0
        self.z_min = None
        self.z_max = None
        self.scans = {}
        self.odom = False
        self.routes = defaultdict(int)
        self.known_cells = 0
        self.init = None
        self.finish = None
        self.finish_meters = None
        self.trajectory = trajectory
        self.last_trajectory = -math.inf
        rospy.Subscriber("/clock", Clock, self.on_clock, queue_size=1)
        rospy.Subscriber("/gazebo/model_states", ModelStates, self.on_models, model, queue_size=1)
        rospy.Subscriber(odom, Odometry, self.on_odom, queue_size=1)
        for topic in dict.fromkeys([scan, "/registered_scan", "/terrain_map", "/terrain_map_ext", "/registered_point_cloud",
                                    *(["/sensor_scan"] if method == "HPHS" else [])]):
            rospy.Subscriber(topic, PointCloud2, self.on_cloud, topic, queue_size=1)
        paths = {"HPHS": ["/move_base/NavfnROS/plan", "/path"],
                 "TARE": ["/sensor_coverage_planner/exploration_path", "/path"],
                 "FAEL": ["/path_execution/local_path", "/path"]}
        for topic in paths[method]:
            rospy.Subscriber(topic, NavPath, self.on_path, topic, queue_size=1)
        if method == "HPHS":
            rospy.Subscriber("/map", OccupancyGrid, self.on_map, queue_size=1)
        elif method == "TARE":
            rospy.Subscriber("/sensor_coverage_planner/exploration_finish", Bool, self.on_finish, queue_size=1)
        else:
            rospy.Subscriber("/explorer_node/explorer_inited", Float64, self.on_init, queue_size=1)
            rospy.Subscriber("/explorer_node/explorer_finish", Float64, self.on_finish, queue_size=1)

    def on_clock(self, msg):
        self.clock = msg.clock.to_sec()
        if self.first_clock is None:
            self.first_clock = self.clock

    def on_models(self, msg, model):
        now = self.clock
        if now is None or now - self.last_trajectory < 0.10 or model not in msg.name:
            return
        p = xyz(msg.pose[msg.name.index(model)].position)
        if not all(math.isfinite(v) for v in p):
            return
        if self.pose is not None:
            self.meters += math.hypot(p[0] - self.pose[0], p[1] - self.pose[1])
        else:
            self.start_pose = p
            self.z_min = self.z_max = p[2]
        self.pose = p
        self.z_min = min(self.z_min, p[2])
        self.z_max = max(self.z_max, p[2])
        self.trajectory.writerow([now, *p, self.meters])
        self.last_trajectory = now

    def on_cloud(self, msg, topic):
        if self.clock is None or not msg.data or not msg.width or not msg.height:
            return
        prev = self.scans.get(topic, {})
        if self.clock - prev.get("last_sim_s", -math.inf) < 2:
            return
        fields = {f.name: f.offset for f in msg.fields if f.datatype == 7}
        if not all(k in fields for k in ("x", "y", "z")):
            return
        # Sample real coordinates, including organized scans containing NaN placeholders.
        fmt = ">f4" if msg.is_bigendian else "<f4"
        valid = np.ones((msg.height, msg.width), dtype=bool)
        for name in ("x", "y", "z"):
            valid &= np.isfinite(np.ndarray(
                valid.shape, dtype=fmt, buffer=msg.data, offset=fields[name],
                strides=(msg.row_step, msg.point_step)))
        self.scans[topic] = {"samples": prev.get("samples", 0) + 1,
                             "last_sim_s": self.clock, "finite_points": int(valid.sum()),
                             "input_points": msg.width * msg.height,
                             "max_finite_points": max(prev.get("max_finite_points", 0), int(valid.sum()))}

    def on_path(self, msg, topic):
        if len(msg.poses) > 1:
            self.routes[topic] += 1

    def on_odom(self, _):
        self.odom = True

    def on_map(self, msg):
        self.known_cells = int(np.count_nonzero(np.asarray(msg.data) >= 0))

    def on_init(self, _):
        self.init = self.clock

    def on_finish(self, msg):
        if msg.data and self.finish is None:
            self.finish = self.clock
            self.finish_meters = self.meters

    def snapshot(self):
        distance_home = math.hypot(*(self.pose[i] - self.start_pose[i] for i in range(2))) if self.pose else None
        return dict(sim_s=self.clock, clock_start_s=self.first_clock, xy_path_m=self.meters,
                    pose=self.pose, start_pose=self.start_pose, xy_from_spawn_m=distance_home,
                    z_min_m=self.z_min, z_max_m=self.z_max, cloud_samples=dict(self.scans),
                    odometry_received=self.odom, nonempty_paths=dict(self.routes),
                    hphs_known_map_cells=self.known_cells, native_exploration_start_s=self.init,
                    native_exploration_finish_s=self.finish, xy_path_at_exploration_finish_m=self.finish_meters)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("method", choices=ENVIRONMENTS)
    ap.add_argument("output", type=Path)
    ap.add_argument("--sim-limit", type=float, default=1800)
    ap.add_argument("--wall-limit", type=float, default=2400)
    ap.add_argument("--ros-port", type=int, default=11375)
    ap.add_argument("--gazebo-port", type=int, default=11385)
    ap.add_argument("--display", type=int, default=88)
    args = ap.parse_args()
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    method = args.method
    world, model, scan, odom = ENVIRONMENTS[method]
    for port in (args.ros_port, args.gazebo_port):
        with socket.socket() as conn:
            conn.settimeout(1)
            if conn.connect_ex(("127.0.0.1", port)) == 0:
                raise SystemExit("Simulation port already in use: {}".format(port))
    os.environ.update(ROS_MASTER_URI="http://127.0.0.1:{}".format(args.ros_port),
                      GAZEBO_MASTER_URI="http://127.0.0.1:{}".format(args.gazebo_port),
                      ROS_LOG_DIR=str(out / "ros"), DISPLAY=":{}".format(args.display),
                      GAZEBO_MODEL_DATABASE_URI="",
                      GAZEBO_MODEL_PATH="/workspace/official_models:" +
                      str(SOURCE / "CMU_ENV/src/vehicle_simulator/mesh"))
    (out / "home").mkdir()
    os.environ["HOME"] = str(out / "home")
    processes = {}
    commands = {}

    def start(name, cmd, setup="", cwd=None):
        shell = "source /opt/ros/noetic/setup.bash; {}\nexec {}".format(setup, cmd)
        path = out / (name + ".log")
        with path.open("wb") as log:
            processes[name] = subprocess.Popen(["/bin/bash", "-ec", shell], cwd=cwd,
                                               start_new_session=True, stdout=log, stderr=subprocess.STDOUT)
        commands[name] = cmd

    def stop_all():
        for sig, seconds in [(signal.SIGINT, 6), (signal.SIGTERM, 2), (signal.SIGKILL, 0)]:
            for proc in reversed(list(processes.values())):
                if proc.poll() is None:
                    os.killpg(proc.pid, sig)
            until = time.monotonic() + seconds
            while time.monotonic() < until and any(p.poll() is None for p in processes.values()):
                time.sleep(0.1)

    def log_has(name, phrase):
        # Logs are preserved verbatim, including native messages without ROS topics.
        path = out / (name + ".log")
        if not path.exists():
            return False
        with path.open("rb") as f:
            if f.seek(0, 2) > 1048576:
                f.seek(-1048576, 2)
            else:
                f.seek(0)
            return phrase.encode() in f.read()

    since = time.monotonic()
    reason = "supervisor_error"
    observer = None
    cmu = "source /workspace/official_cmu/devel/setup.bash;"
    hphs = cmu + " export ROS_PACKAGE_PATH=/upstream/HPHS:$ROS_PACKAGE_PATH;"
    tare = cmu + " source /workspace/tare/devel/setup.bash --extend;"
    fael = "source /workspace/official_fael/devel/setup.bash;"
    ready = None
    started = False
    return_sim_s = None
    return_path_m = None
    terminal_seen = None
    last_update = -math.inf
    try:
        start("display", "Xvfb :{} -screen 0 1024x768x24 -nolisten tcp".format(args.display))
        time.sleep(0.5)
        start("master", "roscore -p {}".format(args.ros_port))
        with (out / "trajectory.csv").open("w", buffering=1) as file:
            writer = csv.writer(file)
            writer.writerow(["sim_s", "x", "y", "z", "sampled_xy_path_m"])
            rospy.init_node("native_demo_observer", disable_signals=True)
            observer = Observer(method, model, scan, odom, writer)
            if method == "HPHS":
                start("sim", "roslaunch HPHS exploration.launch", hphs)
            elif method == "TARE":
                start("sim", "roslaunch vehicle_simulator system_garage.launch", cmu)
            else:
                start("sim", "roslaunch exploration_manager sim_env.launch", fael)
            while time.monotonic() - since < args.wall_limit:
                s = observer.snapshot()
                elapsed = time.monotonic() - since
                samples = s["cloud_samples"]
                if method == "FAEL" and "motion" not in processes and s["pose"] and samples.get(scan, {}).get("finite_points"):
                    start("motion", "roslaunch exploration_manager robot_move.launch", fael)
                if s["pose"] and s["odometry_received"] and samples.get(scan, {}).get("finite_points"):
                    ready = ready if ready is not None else elapsed
                if not started and ready is not None:
                    if method == "HPHS" and observer.known_cells > 0 and "/sensor_scan" in samples:
                        start("explore", "python3 -u ./scripts/explorer.py", hphs, "/upstream/HPHS")
                    elif method == "TARE" and all(samples.get(t, {}).get("finite_points") for t in ("/terrain_map", "/terrain_map_ext")):
                        start("explore", "roslaunch --screen tare_planner explore_garage.launch", tare)
                    elif method == "FAEL" and samples.get("/registered_point_cloud", {}).get("finite_points"):
                        start("explore", "roslaunch exploration_manager explorer.launch", fael)
                    if "explore" in processes:
                        started = True
                        if method != "FAEL":
                            observer.init = s["sim_s"]
                if method == "HPHS" and log_has("explore", "no more frontiers, end exploration!"):
                    if observer.finish is None:
                        observer.finish = s["sim_s"]
                        observer.finish_meters = s["xy_path_m"]
                if method == "TARE":
                    if observer.finish is None and log_has("explore", "Exploration completed, returning home"):
                        observer.finish = s["sim_s"]
                        observer.finish_meters = s["xy_path_m"]
                    if return_sim_s is None and log_has("explore", "Return home completed"):
                        return_sim_s = s["sim_s"]
                        return_path_m = s["xy_path_m"]
                if method == "FAEL" and log_has("explore", "the exploration process has finished") and observer.finish is None:
                    observer.finish = s["sim_s"]
                    observer.finish_meters = s["xy_path_m"]
                terminal_native = return_sim_s if method == "TARE" else observer.finish
                if terminal_native is not None and terminal_seen is None:
                    terminal_seen = elapsed
                if elapsed - last_update >= 5:
                    (out / "progress.json").write_text(json.dumps(observer.snapshot(), indent=2) + "\n")
                    last_update = elapsed
                if terminal_seen is not None and elapsed - terminal_seen >= 5:
                    reason = "native_finish"
                    break
                if any(processes[p].poll() is not None for p in ("display", "master", "sim")):
                    reason = "runtime_process_exit"
                    break
                if started and processes["explore"].poll() is not None and terminal_seen is None:
                    reason = ("exploration_process_exit_before_native_return" if observer.finish is not None
                              else "exploration_process_exit_without_native_finish")
                    break
                if not started and elapsed >= 150:
                    reason = "native_inputs_not_ready"
                    break
                if s["sim_s"] is not None and observer.init is not None and s["sim_s"] - observer.init >= args.sim_limit:
                    reason = "simulation_time_limit"
                    break
                time.sleep(0.2)
            else:
                reason = "wall_time_limit"
            rospy.signal_shutdown(reason)
    except KeyboardInterrupt:
        reason = "interrupted"
    finally:
        summary = observer.snapshot() if observer else {}
        summary.update(method=method, world=world, reason=reason, commands=commands,
                       native_return_reported=return_sim_s is not None,
                       native_return_observed_s=return_sim_s,
                       xy_path_at_return_observed_m=return_path_m, formal_eligible=False,
                       sim_limit_s=args.sim_limit, wall_limit_s=args.wall_limit,
                       wall_elapsed_s=round(time.monotonic() - since, 2),
                       source_group="official_native_demo")
        (out / "result.json").write_text(json.dumps(summary, indent=2) + "\n")
        print(json.dumps(summary, ensure_ascii=False), flush=True)
        stop_all()


if __name__ == "__main__":
    main()

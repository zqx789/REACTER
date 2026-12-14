#!/usr/bin/env python3
"""Headless REACTER tracking demo (OSRR replication).

Starts docker/demo/reacter_headless.launch (the authors' reacter.launch without
RViz/rqt_plot), feeds the target drone the bundled waypoints
(waypoint_recorder/config/target_waypts.yaml, i.e. README "Method 1" with the
Ctrl+F step done programmatically), lets the REACTER tracker chase the target
through the mockamap forest until the target trajectory ends, then scores the
run from the logged odometry and the obstacle cloud:

  * tracking distance (tracker <-> target), mean / max
  * line-of-sight visibility: fraction of samples where the segment
    tracker -> target does not cross an occupied 0.15 m voxel
  * field of view: fraction of samples with the target inside the simulated
    depth camera's FOV (fx=387, 640x480 -> about 79 x 63 deg)
  * minimum clearance between the tracker and any obstacle point

and prints "[demo] RESULT: PASS|FAIL".
"""
import csv
import json
import math
import os
import signal
import subprocess
import sys
import tempfile
import time

import numpy as np
import rospy
import yaml
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from quadrotor_msgs.msg import PolyTraj
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Float64

HERE = os.path.dirname(os.path.abspath(__file__))
WS_SRC = os.path.join(os.path.dirname(os.path.dirname(HERE)), "src")
DEFAULT_WAYPTS = os.path.join(WS_SRC, "waypoint_recorder", "config", "target_waypts.yaml")

VOXEL = 0.15          # mockamap / sdf resolution
LOST_DIST = 8.0       # tracking considered lost beyond this distance [m]
MIN_CLEARANCE = 0.1   # collision if the tracker gets closer than this to an obstacle point [m]
HFOV = math.radians(2 * math.degrees(math.atan(320.0 / 387.229)))
VFOV = math.radians(2 * math.degrees(math.atan(240.0 / 387.229)))


class Recorder:
    def __init__(self):
        self.odom = None
        self.target = None
        self.cloud = None
        self.target_traj = None
        self.track_dist = []
        self.n_tracker_traj = 0
        rospy.Subscriber("/odom", Odometry, self._odom, queue_size=10)
        rospy.Subscriber("/target/odom", Odometry, self._target, queue_size=10)
        rospy.Subscriber("/manual_global_cloud", PointCloud2, self._cloud, queue_size=1)
        rospy.Subscriber("/target/trajectory", PolyTraj, self._ttraj, queue_size=1)
        rospy.Subscriber("/poly_trajectory", PolyTraj, self._traj, queue_size=10)
        rospy.Subscriber("/tracking_dist", Float64, self._dist, queue_size=100)

    def _odom(self, msg):
        self.odom = msg

    def _target(self, msg):
        self.target = msg

    def _cloud(self, msg):
        if self.cloud is None:
            self.cloud = cloud_to_numpy(msg)

    def _ttraj(self, msg):
        self.target_traj = msg

    def _traj(self, _msg):
        self.n_tracker_traj += 1

    def _dist(self, msg):
        self.track_dist.append(msg.data)


def cloud_to_numpy(msg):
    offs = {f.name: f.offset for f in msg.fields}
    raw = np.frombuffer(msg.data, dtype=np.uint8).reshape(-1, msg.point_step)
    cols = [raw[:, offs[k]:offs[k] + 4].copy().view(np.float32).ravel() for k in "xyz"]
    pts = np.stack(cols, axis=1).astype(np.float64)
    return pts[np.isfinite(pts).all(axis=1)]


def load_waypoints(path):
    with open(path) as fh:
        goals = yaml.safe_load(fh)["goals"]
    msg = Path()
    msg.header.frame_id = "world"
    for g in goals:
        p = PoseStamped()
        p.header.frame_id = "world"
        p.pose.position.x, p.pose.position.y, p.pose.position.z = map(float, g)
        p.pose.orientation.w = 1.0
        msg.poses.append(p)
    return msg


def pos(odom):
    p = odom.pose.pose.position
    return [p.x, p.y, p.z]


def quat(odom):
    q = odom.pose.pose.orientation
    return [q.w, q.x, q.y, q.z]


def rotmat(w, x, y, z):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def score(samples, cloud):
    arr = np.array(samples)  # t, tracker xyz, q wxyz, target xyz
    trk, q, tgt = arr[:, 1:4], arr[:, 4:8], arr[:, 8:11]
    dist = np.linalg.norm(trk - tgt, axis=1)

    # occupancy grid of the obstacle cloud
    lo = cloud.min(axis=0) - 1.0
    idx = np.floor((cloud - lo) / VOXEL).astype(int)
    shape = idx.max(axis=0) + 2
    occ = np.zeros(shape, dtype=bool)
    occ[idx[:, 0], idx[:, 1], idx[:, 2]] = True

    def occupied(p):
        i = np.floor((p - lo) / VOXEL).astype(int)
        inside = np.all((i >= 0) & (i < shape), axis=-1)
        out = np.zeros(i.shape[:-1], dtype=bool)
        ii = i[inside]
        out[inside] = occ[ii[..., 0], ii[..., 1], ii[..., 2]]
        return out

    visible = np.zeros(len(arr), dtype=bool)
    in_fov = np.zeros(len(arr), dtype=bool)
    for k in range(len(arr)):
        n = max(2, int(dist[k] / (VOXEL / 2)))
        s = np.linspace(0.05, 0.95, n)[:, None]
        seg = trk[k] + s * (tgt[k] - trk[k])
        visible[k] = not occupied(seg).any()
        rel = rotmat(*q[k]).T @ (tgt[k] - trk[k])  # body frame, x forward
        yaw = math.atan2(rel[1], rel[0])
        pitch = math.atan2(rel[2], math.hypot(rel[0], rel[1]))
        in_fov[k] = abs(yaw) <= HFOV / 2 and abs(pitch) <= VFOV / 2

    clearance = np.empty(len(arr))
    for k0 in range(0, len(arr), 32):
        d = np.linalg.norm(trk[k0:k0 + 32, None, :] - cloud[None, :, :], axis=2)
        clearance[k0:k0 + 32] = d.min(axis=1)

    path_len = float(np.linalg.norm(np.diff(trk, axis=0), axis=1).sum())
    tpath_len = float(np.linalg.norm(np.diff(tgt, axis=0), axis=1).sum())
    return {
        "samples": int(len(arr)),
        "duration_s": float(arr[-1, 0] - arr[0, 0]),
        "tracker_path_m": path_len,
        "target_path_m": tpath_len,
        "dist_mean_m": float(dist.mean()),
        "dist_max_m": float(dist.max()),
        "dist_min_m": float(dist.min()),
        "lost_samples": int((dist > LOST_DIST).sum()),
        "los_visible_ratio": float(visible.mean()),
        "in_fov_ratio": float(in_fov.mean()),
        "visible_and_in_fov_ratio": float((visible & in_fov).mean()),
        "min_clearance_m": float(clearance.min()),
        "collision_samples": int((clearance < MIN_CLEARANCE).sum()),
        "obstacle_points": int(len(cloud)),
    }


def main():
    out_dir = os.environ.get("DEMO_OUT") or tempfile.mkdtemp(prefix="reacter_demo_")
    os.makedirs(out_dir, exist_ok=True)
    max_dur = float(os.environ.get("DEMO_DURATION", "150"))
    waypts = os.environ.get("DEMO_WAYPOINTS", DEFAULT_WAYPTS)
    launch_log = open(os.path.join(out_dir, "roslaunch.log"), "w")
    print(f"[demo] output dir: {out_dir}", flush=True)

    launch = subprocess.Popen(
        ["roslaunch", "--screen",
         os.path.join(HERE, "reacter_headless.launch")],
        stdout=launch_log, stderr=subprocess.STDOUT, start_new_session=True)
    ok = False
    metrics = {}
    try:
        for _ in range(60):
            if subprocess.call(["rosnode", "list"], stdout=subprocess.DEVNULL,
                               stderr=subprocess.DEVNULL) == 0:
                break
            time.sleep(1)
        rospy.init_node("osrr_reacter_demo", disable_signals=True)
        rec = Recorder()
        t0 = time.time()
        while not rospy.is_shutdown() and time.time() - t0 < 60:
            if rec.odom and rec.target and rec.cloud is not None:
                break
            time.sleep(0.2)
        print(f"[demo] simulator up after {time.time() - t0:.1f} s: odom={rec.odom is not None} "
              f"target_odom={rec.target is not None} obstacle_points="
              f"{0 if rec.cloud is None else len(rec.cloud)}", flush=True)
        if rec.cloud is None or rec.odom is None or rec.target is None:
            raise RuntimeError("simulator topics missing")

        pub = rospy.Publisher("/target/manual_input_waypoints", Path, queue_size=1, latch=True)
        wp = load_waypoints(waypts)
        t0 = time.time()
        while rec.target_traj is None and time.time() - t0 < 20:
            wp.header.stamp = rospy.Time.now()
            pub.publish(wp)
            time.sleep(1.0)
        if rec.target_traj is None:
            raise RuntimeError("target_planner did not publish a trajectory")
        t_target = float(sum(rec.target_traj.duration))
        print(f"[demo] {len(wp.poses)} waypoints -> target trajectory of "
              f"{len(rec.target_traj.duration)} pieces, {t_target:.1f} s", flush=True)

        samples = []
        t_start = time.time()
        end = t_start + min(max_dur, t_target + 5.0)
        last_print = t_start
        while time.time() < end and launch.poll() is None:
            samples.append([time.time() - t_start] + pos(rec.odom) + quat(rec.odom) + pos(rec.target))
            if time.time() - last_print > 10:
                last_print = time.time()
                d = np.linalg.norm(np.array(samples[-1][1:4]) - np.array(samples[-1][8:11]))
                print(f"[demo] t={samples[-1][0]:5.1f}s tracker=({samples[-1][1]:6.2f},"
                      f"{samples[-1][2]:6.2f},{samples[-1][3]:5.2f}) dist={d:.2f} m "
                      f"tracker_trajs={rec.n_tracker_traj}", flush=True)
            time.sleep(0.1)
        if launch.poll() is not None:
            print(f"[demo] roslaunch exited early (code {launch.returncode})", flush=True)

        with open(os.path.join(out_dir, "traj.csv"), "w", newline="") as fh:
            w = csv.writer(fh)
            w.writerow(["t", "x", "y", "z", "qw", "qx", "qy", "qz", "tx", "ty", "tz"])
            w.writerows(samples)
        metrics = score(samples, rec.cloud)
        metrics["target_traj_duration_s"] = t_target
        metrics["tracker_trajectories_published"] = rec.n_tracker_traj
        metrics["tracking_dist_msgs"] = len(rec.track_dist)
        ok = (launch.poll() is None
              and metrics["duration_s"] >= min(max_dur, t_target) - 1.0
              and rec.n_tracker_traj > 0
              and metrics["tracker_path_m"] > 10.0
              and metrics["lost_samples"] == 0
              and metrics["collision_samples"] == 0)
    except Exception as exc:  # report and fall through to cleanup
        print(f"[demo] ERROR: {exc}", flush=True)
    finally:
        try:
            os.killpg(launch.pid, signal.SIGINT)
            launch.wait(timeout=30)
        except (subprocess.TimeoutExpired, ProcessLookupError):
            os.killpg(launch.pid, signal.SIGKILL)
        launch_log.close()

    with open(os.path.join(out_dir, "roslaunch.log")) as fh:
        log = fh.read()
    metrics["log_replan_success"] = log.count("Replan Success")
    metrics["log_replan_failed"] = log.count("Replan failed")
    metrics["log_traj_invalid"] = log.count("Traj invalid")
    with open(os.path.join(out_dir, "metrics.json"), "w") as fh:
        json.dump(metrics, fh, indent=2)
    for k, v in metrics.items():
        print(f"[demo] {k}: {v:.3f}" if isinstance(v, float) else f"[demo] {k}: {v}")
    print(f"[demo] RESULT: {'PASS' if ok else 'FAIL'}", flush=True)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())

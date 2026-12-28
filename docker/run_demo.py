"""Headless SF-Tracker trials: drive the target along Fig. 5(c), record the topics, compute the metrics of Table II."""
import csv
import json
import math
import os
import re
import signal
import subprocess
import sys
import tempfile
import threading
import time

import numpy as np
import rosbag
import rosgraph
import rospkg
import rospy
from gazebo_msgs.srv import GetPhysicsProperties, SetPhysicsProperties
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry, Path
from rosgraph_msgs.msg import Clock

import arena

HERE = os.path.dirname(os.path.abspath(__file__))
PAPER = {"dangerous_pct": 2.88, "distance_mean": 0.57, "distance_std": 0.15, "yaw_error_pi": 0.04}
START_TIMEOUT = 180  # s of wall time
TRIAL_TIMEOUT = 420  # s of wall time


def yaw_of(orientation):
    return 2 * math.atan2(orientation.z, orientation.w)


class Trial:
    """Records the topics of one trial and moves the target."""

    def __init__(self, path, bag_file):
        self.path = path
        self.bag = rosbag.Bag(bag_file, "w", compression="bz2")
        self.odom, self.target, self.plans, self.clock = [], [], [], []
        self.recording, self.lock = False, threading.Lock()
        self.goal = rospy.Publisher("/initialpose", PoseWithCovarianceStamped, queue_size=1)
        self.fake_target = rospy.Publisher("/target", PoseStamped, queue_size=1)
        self.subscribers = [
            rospy.Subscriber("/odom", Odometry, self.on_odom, queue_size=200),
            rospy.Subscriber("/target", PoseStamped, self.on_target, queue_size=50),
            rospy.Subscriber("/trajectory", Path, self.on_plan, queue_size=50),
            rospy.Subscriber("/cmd_vel", Twist, self.on_command, queue_size=200),
            rospy.Subscriber("/clock", Clock, self.on_clock, queue_size=5),
        ]

    def write(self, topic, message):
        with self.lock:
            if self.recording:
                self.bag.write(topic, message, rospy.Time.now())

    def on_odom(self, message):
        pose = message.pose.pose
        self.odom.append((message.header.stamp.to_sec(), pose.position.x, pose.position.y, yaw_of(pose.orientation)))
        self.write("/odom", message)

    def on_target(self, message):
        self.target.append((rospy.get_time(), message.pose.position.x, message.pose.position.y))
        self.write("/target", message)

    def on_plan(self, message):
        self.plans.append((message.header.stamp.to_sec(), len(message.poses)))
        self.write("/trajectory", message)

    def on_command(self, message):
        self.write("/cmd_vel", message)

    def on_clock(self, message):
        self.clock.append((message.clock.to_sec(), time.time()))

    def wait(self, condition, seconds, what):
        limit = time.time() + seconds
        while not condition():
            if time.time() > limit:
                raise RuntimeError("timeout: " + what)
            self.check_clock()
            time.sleep(0.02)

    def check_clock(self):
        if self.clock and time.time() - self.clock[-1][1] > 20:
            raise RuntimeError("the simulation stopped (gzserver died?)")
        if self.recording and self.plans and rospy.get_time() - self.plans[-1][0] > 5:
            raise RuntimeError("no /trajectory for 5 s (planner died?)")

    def face_target(self):
        """The initial state of the upstream launch: target close to the robot in +y, so the robot only turns."""
        self.wait(lambda: self.odom, START_TIMEOUT, "no /odom")
        rospy.wait_for_message("/costmap", rospy.AnyMsg, timeout=START_TIMEOUT)
        message = PoseStamped()
        message.header.frame_id = "odom"
        message.pose.orientation.w = 1.0
        limit = time.time() + START_TIMEOUT
        while abs(self.odom[-1][3] - math.pi / 2) > 0.05:
            if time.time() > limit:
                raise RuntimeError("timeout: the robot did not turn towards the target")
            message.pose.position.x = self.odom[-1][1]
            message.pose.position.y = self.odom[-1][2] + 0.1
            self.fake_target.publish(message)
            time.sleep(0.05)
        self.fake_target.unregister()

    def drive(self, lead):
        """Send the points of the path as '2D Pose Estimate' to the upstream target node (1.5 m/s).

        The target pauses while the robot is more than `lead` metres away.
        """
        self.target = []
        self.recording = True
        node = subprocess.Popen(
            ["rosrun", "simulator", "target", "__name:=tracker", "_velocity:=1.5",
             "_initial_x:=%.3f" % self.path[0][0], "_initial_y:=%.3f" % self.path[0][1]])
        try:
            self.wait(lambda: self.target and self.goal.get_num_connections(), 30, "no /target")
            index, limit = 0, time.time() + TRIAL_TIMEOUT
            message = PoseWithCovarianceStamped()
            message.header.frame_id = "odom"
            while time.time() < limit:
                # the point 0.25 m ahead of the target: more than the 0.15 m the node moves per step
                x, y = self.target[-1][1:]
                robot_near = math.dist((x, y), self.odom[-1][1:3]) < lead
                while robot_near and index < len(self.path) - 1 and math.dist((x, y), self.path[index]) < 0.25:
                    index += 1
                message.pose.pose.position.x, message.pose.pose.position.y = self.path[index]
                self.goal.publish(message)
                if math.dist((x, y), self.path[-1]) < 1e-3:
                    break
                self.check_clock()
                time.sleep(0.01)
            else:
                raise RuntimeError("timeout: the target did not reach the end of the path")
            end = rospy.get_time()
            self.wait(lambda: rospy.get_time() > end + 5, TRIAL_TIMEOUT, "simulation stopped")
        finally:
            with self.lock:
                self.recording = False
                self.bag.close()
            node.send_signal(signal.SIGINT)
            node.wait(timeout=20)
            for subscriber in self.subscribers:
                subscriber.unregister()


def evaluate(odom, target, clock, plans, boxes):
    """Table II for one trial, from the first motion of the target until it stops."""
    odom, target, clock = np.array(odom), np.array(target), np.array(clock)
    moving = np.nonzero(np.hypot(*np.diff(target[:, 1:], axis=0).T) > 1e-6)[0]
    begin, end = target[moving[0], 0], target[moving[-1] + 1, 0]

    def at(times):
        return np.column_stack([np.interp(times, target[:, 0], target[:, k]) for k in (1, 2)])

    run = odom[(odom[:, 0] >= begin) & (odom[:, 0] <= end)]
    after = odom[(odom[:, 0] > end) & (odom[:, 0] <= end + 5)]
    goal = at(run[:, 0])
    distance = arena.clearance(run[:, 1:3], boxes)
    error = arena.yaw_error(run[:, 1:4], goal)
    step = np.hypot(*np.diff(run[:, 1:3], axis=0).T)
    gap = np.hypot(*(run[:, 1:3] - goal).T)
    gap_after = np.hypot(*(after[:, 1:3] - at(after[:, 0])).T)
    wall = np.interp([begin, end], clock[:, 0], clock[:, 1])
    plan_count = sum(1 for stamp, size in plans if begin <= stamp <= end and size > 0)
    return {
        "samples": len(run),
        "target_moving_pct": float(100 * len(moving) / (moving[-1] + 1 - moving[0])),
        "duration_s": end - begin,
        "target_speed": float(np.hypot(*np.diff(target[:, 1:], axis=0).T).sum() / (end - begin)),
        "robot_path_m": float(step.sum()),
        "dangerous_pct": float(100 * np.mean(distance < arena.SAFE_DISTANCE)),
        "dangerous_pct_by_path": float(100 * np.sum(step[distance[1:] < arena.SAFE_DISTANCE]) / step.sum()),
        "distance_mean": float(distance.mean()),
        "distance_std": float(distance.std()),
        "distance_min": float(distance.min()),
        "body_clearance_min": float(arena.footprint_clearance(run[:, 1:4], boxes).min()),
        "yaw_error_pi": float(error.mean() / math.pi),
        "yaw_error_max_pi": float(error.max() / math.pi),
        "line_of_sight_pct": float(100 * arena.line_of_sight(run[:, 1:3], goal, boxes).mean()),
        "gap_mean": float(gap.mean()),
        "gap_max": float(gap.max()),
        "gap_min_after_stop": float(gap_after.min()),
        "gap_final": float(gap_after[-1]),
        "plans_per_s": plan_count / (end - begin),
        "real_time_factor": float((end - begin) / (wall[1] - wall[0])),
    }


def save_csv(name, header, rows):
    with open(name, "w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(header)
        writer.writerows([["%.6f" % value for value in row] for row in rows])


def slow_down(speed):
    """Limit the simulation to `speed` x real time (map.world: 1000 steps of 1 ms per second)."""
    if speed == 1:
        return
    rospy.wait_for_service("/gazebo/set_physics_properties", START_TIMEOUT)
    current = rospy.ServiceProxy("/gazebo/get_physics_properties", GetPhysicsProperties)()
    answer = rospy.ServiceProxy("/gazebo/set_physics_properties", SetPhysicsProperties)(
        current.time_step, 1000.0 * speed, current.gravity, current.ode_config)
    if not answer.success:
        raise RuntimeError(answer.status_message)


def run_trial(number, out, path, boxes, lambda_safety):
    """Start the simulation, run one trial in this process (roslaunch is a child), stop everything."""
    prefix = os.path.join(out, "trial_%d" % number)
    with open(prefix + "_launch.log", "w") as log:
        launch = subprocess.Popen(
            ["roslaunch", os.path.join(HERE, "demo.launch"), "lambda_safety:=" + lambda_safety],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            limit = time.time() + 60
            while not rosgraph.is_master_online():
                if time.time() > limit:
                    raise RuntimeError("no ROS master")
                time.sleep(0.5)
            limit = time.time() + 60
            while not rospy.has_param("/use_sim_time"):
                if time.time() > limit:
                    raise RuntimeError("no /use_sim_time")
                time.sleep(0.5)
            rospy.init_node("demo", disable_signals=True)
            slow_down(float(os.environ.get("SPEED", "1")))
            trial = Trial(path, prefix + ".bag")
            try:
                trial.face_target()
                trial.drive(float(os.environ.get("LEAD", "inf")))
            finally:
                save_csv(prefix + "_odom.csv", ["t", "x", "y", "yaw"], trial.odom)
                save_csv(prefix + "_target.csv", ["t", "x", "y"], trial.target)
        finally:
            launch.send_signal(signal.SIGINT)
            try:
                launch.wait(timeout=60)
            except subprocess.TimeoutExpired:
                os.killpg(launch.pid, signal.SIGKILL)
                launch.wait()
    result = evaluate(trial.odom, trial.target, trial.clock, trial.plans, boxes)
    with open(prefix + ".json", "w") as handle:
        json.dump(result, handle, indent=1)


def show_timing(out, trials):
    """Table III, from the log lines of docker/timing.patch."""
    paper = {"search": "1.33 +- 0.36", "esdf": "0.82 +- 0.15", "trajectory": "2.49 +- 1.39",
             "orientation": "1.23 +- 0.74"}
    values = {}
    for number in range(1, trials + 1):
        with open(os.path.join(out, "trial_%d_launch.log" % number)) as handle:
            for line in handle:
                if "[timing]" in line:
                    for name, value in re.findall(r"(\w+) (\d+\.\d+)", line.split("[timing]")[1]):
                        values.setdefault(name, []).append(float(value))
    for name, series in values.items():
        print("[demo] time %-12s %7.2f +- %.2f ms, median %.2f (paper %s ms), %d calls"
              % (name, np.mean(series), np.std(series), np.median(series), paper[name], len(series)))


def report(results, trials, crashed):
    """Means next to Table II, then the limits that were chosen before the first run of the replication."""
    mean = {key: float(np.mean([row[key] for row in results])) for key in results[0]}
    print("[demo] mean of %d trials          here     paper (Table II)" % len(results))
    for name, key, unit in (("dangerous share (< 0.4 m)", "dangerous_pct", "%"), ("distance", "distance_mean", "m"),
                            ("distance, std", "distance_std", "m"), ("yaw error", "yaw_error_pi", "pi")):
        print("[demo] %-26s %7.3f     %.2f %s" % (name, mean[key], PAPER[key], unit))
    print("[demo] robot path %.1f m (Fig. 5(c): 16.1 m), mean distance to the target %.2f m"
          % (mean["robot_path_m"], mean["gap_mean"]))
    checks = {
        "all trials finished": len(results) == trials,
        "C1 no collision (centre > 0.25 m)": min(row["distance_min"] for row in results) > arena.COLLISION_DISTANCE,
        "C2 dangerous <= 5.76 %": mean["dangerous_pct"] <= 5.76,
        "C3 distance 0.57 +- 0.06 m, std 0.15 +- 0.05 m":
            abs(mean["distance_mean"] - 0.57) <= 0.06 and abs(mean["distance_std"] - 0.15) <= 0.05,
        "C4 yaw error <= 0.06 pi": mean["yaw_error_pi"] <= 0.06,
        "C5 target reached (<= 1.0 m)": max(row["gap_min_after_stop"] for row in results) <= 1.0,
    }
    print("[demo] limits of the replication (our choice, not the paper's):")
    for name, passed in checks.items():
        print("[demo]   %-48s %s" % (name, "met" if passed else "not met"))
    print("[demo] DONE: %d of %d trials evaluated, planner crashed in %d" % (len(results), trials, crashed))
    return all(checks.values())


def main():
    out = os.environ.get("SF_OUT") or tempfile.mkdtemp(prefix="sf_tracker_")
    trials = int(os.environ.get("TRIALS", "5"))
    lambda_safety = os.environ.get("LAMBDA_SAFETY", "1e2")
    slowest = 0.8 * float(os.environ.get("SPEED", "1"))
    world = os.path.join(rospkg.RosPack().get_path("simulator"), "world", "map.world")
    boxes = arena.load_boxes(world)
    path = np.loadtxt(os.path.join(HERE, "fig5c_target.csv"), delimiter=",", skiprows=1).tolist()

    if len(sys.argv) > 1:  # one trial, in its own process because rospy can be initialised only once
        try:
            run_trial(int(sys.argv[1]), out, path, boxes, lambda_safety)
        except RuntimeError as error:
            print("[demo] trial %s stopped: %s" % (sys.argv[1], error))
            return 1
        return 0

    print("[demo] SF-Tracker, %d trials, lambda_safety %s, results in %s" % (trials, lambda_safety, out))
    results, crashed = [], 0
    for number in range(1, trials + 1):
        environment = dict(os.environ, SF_OUT=out)
        done = subprocess.run([sys.executable, os.path.abspath(__file__), str(number)], env=environment, check=False)
        with open(os.path.join(out, "trial_%d_launch.log" % number), errors="replace") as handle:
            found = re.findall(r"\[([\w/]+)-\d+\] process has died \[pid \d+, exit code (-?\d+)", handle.read())
        died = sorted(set(found))
        planner_died = any(name == "planner" for name, _ in died)
        crashed += planner_died
        if done.returncode or planner_died:
            print("[demo] trial %d did not finish and is not evaluated; processes that died (exit code): %s"
                  % (number, died))
            continue
        with open(os.path.join(out, "trial_%d.json" % number)) as handle:
            row = json.load(handle)
        print("[demo] trial %d: dangerous %.2f %%, distance %.3f +- %.3f m (min %.3f, body %.3f), yaw error %.3f pi, "
              "line of sight %.1f %%, gap %.2f m (end %.2f), path %.1f m, %.1f plans/s, real-time factor %.2f"
              % (number, row["dangerous_pct"], row["distance_mean"], row["distance_std"], row["distance_min"],
                 row["body_clearance_min"], row["yaw_error_pi"], row["line_of_sight_pct"], row["gap_mean"],
                 row["gap_min_after_stop"], row["robot_path_m"], row["plans_per_s"], row["real_time_factor"]))
        if row["real_time_factor"] < slowest:
            print("[demo] trial %d is not evaluated: the computer was too slow (real-time factor < %.2f)"
                  % (number, slowest))
            continue
        results.append(row)
    if os.environ.get("TIMING") == "1":
        show_timing(out, trials)
    if not results:
        print("[demo] DONE: no trial could be evaluated, planner crashed in %d of %d" % (crashed, trials))
        return 1
    limits_met = report(results, trials, crashed)
    return 1 if os.environ.get("STRICT") == "1" and not limits_met else 0


if __name__ == "__main__":
    sys.exit(main())

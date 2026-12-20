#!/usr/bin/env python
"""Headless rotor-failure flight demo for uzh-rpg/fault_tolerant_control.

Drives the RotorS hummingbird through the sequence of the paper's closed-loop
test (Sun et al., RA-L 2021, Sec. VI-C/D): take off on four rotors, switch
one rotor off, hover on three rotors, then fly nine setpoints forming a square
in steps of 5 s. The state estimate is RotorS ground-truth odometry (the
repository's rotors_interface), not the VIO.

Prints per-phase metrics and one line "[demo] RESULT: PASS|FAIL".
"""
from __future__ import print_function

import csv
import math
import os
import sys
import tempfile

import rospy
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Joy
from std_msgs.msg import Empty

NS = os.environ.get("MAV_NAME", "hummingbird")
HOVER_Z = 1.0
STEP_S = 5.0  # paper: setpoints given "in steps of 5 seconds"
SQUARE = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (2.0, 1.0), (2.0, 2.0),
          (1.0, 2.0), (0.0, 2.0), (0.0, 1.0), (0.0, 0.0)]
# Pass criterion, fixed before the first run (see the replication log).
MAX_HOVER_RMSE = 0.50   # m, Table I best real-flight value (frames, 500 lux)
MIN_Z_AIRBORNE = 0.30   # m, below this after the failure counts as a crash
MIN_YAW_RATE = 5.0      # rad/s, the failure mode must make the drone spin


class Recorder(object):
    def __init__(self):
        self.samples = []  # (t, x, y, z, r, phase, ref_x, ref_y, ref_z)
        self.phase = "init"
        self.ref = (0.0, 0.0, 0.0)
        rospy.Subscriber(NS + "/ground_truth/odometry", Odometry, self.cb,
                         queue_size=50)

    def cb(self, msg):
        p = msg.pose.pose.position
        r = msg.twist.twist.angular.z  # body yaw rate
        self.samples.append((msg.header.stamp.to_sec(), p.x, p.y, p.z, r,
                             self.phase) + tuple(self.ref))

    def window(self, phase, t0=None, t1=None):
        out = [s for s in self.samples if s[5] == phase]
        if t0 is not None:
            out = [s for s in out if s[0] >= t0]
        if t1 is not None:
            out = [s for s in out if s[0] <= t1]
        return out


def rmse(samples, dims=3):
    if not samples:
        return float("nan")
    acc = 0.0
    for s in samples:
        err = [s[1] - s[6], s[2] - s[7], s[3] - s[8]][:dims]
        acc += sum(e * e for e in err)
    return math.sqrt(acc / len(samples))


def wait_sim(seconds):
    end = rospy.Time.now() + rospy.Duration(seconds)
    while not rospy.is_shutdown() and rospy.Time.now() < end:
        rospy.sleep(0.05)


def main():
    rospy.init_node("ftc_demo")
    rec = Recorder()
    pub_start = rospy.Publisher(NS + "/start_rotors", Empty, queue_size=1, latch=True)
    pub_stop = rospy.Publisher(NS + "/stop_rotors", Empty, queue_size=1, latch=True)
    pub_ref = rospy.Publisher(NS + "/reference_pos", Point, queue_size=1, latch=True)
    pub_joy = rospy.Publisher(NS + "/joy", Joy, queue_size=1, latch=True)

    rospy.loginfo("[demo] waiting for ground-truth odometry and ftc_ctrl")
    rospy.wait_for_message(NS + "/ground_truth/odometry", Odometry, timeout=300)
    while not rospy.is_shutdown() and pub_start.get_num_connections() == 0:
        rospy.sleep(0.2)
    wait_sim(2.0)

    def set_ref(x, y, z):
        rec.ref = (x, y, z)
        pub_ref.publish(Point(x, y, z))

    # One joystick message with button 3 (the pilot's position-control switch
    # in ftc_ctrl.cpp joyCallback); all axes zero, no manual/kill/failure
    # button. Not required: the NDICtrl constructor already sets use_vio_.
    joy = Joy()
    joy.header.stamp = rospy.Time.now()
    joy.axes = [0.0] * 8
    joy.buttons = [0] * 12
    joy.buttons[3] = 1
    pub_joy.publish(joy)
    wait_sim(0.5)

    rec.phase = "takeoff"
    pub_start.publish(Empty())
    set_ref(0.0, 0.0, HOVER_Z)
    wait_sim(10.0)

    rec.phase = "hover4"
    wait_sim(5.0)

    rec.phase = "failure_transient"
    t_fail = rospy.Time.now().to_sec()
    pub_stop.publish(Empty())
    rospy.loginfo("[demo] rotor switched off at t=%.2f s", t_fail)
    wait_sim(10.0)

    rec.phase = "hover3"
    wait_sim(15.0)

    rec.phase = "square"
    t_sq = rospy.Time.now().to_sec()
    for (x, y) in SQUARE:
        set_ref(x, y, HOVER_Z)
        wait_sim(STEP_S)
    rec.phase = "final_hover"
    wait_sim(5.0)
    rec.phase = "done"

    # ---- metrics ----
    after = [s for s in rec.samples if s[0] >= t_fail]
    hover4 = rec.window("hover4")
    hover3 = rec.window("hover3")
    square = rec.window("square")
    settled = []
    for i in range(len(SQUARE)):
        t0 = t_sq + i * STEP_S + STEP_S - 2.0
        settled += [s for s in square if t0 <= s[0] < t0 + 2.0]
    min_z = min(s[3] for s in after) if after else float("nan")
    max_z = max(s[3] for s in after) if after else float("nan")
    yaw = [abs(s[4]) for s in hover3]
    mean_yaw = sum(yaw) / len(yaw) if yaw else float("nan")
    final = rec.window("final_hover")
    print("[demo] samples: %d odometry messages, %.1f s sim time"
          % (len(rec.samples), rec.samples[-1][0] - rec.samples[0][0]))
    print("[demo] hover, 4 rotors:  position RMSE %.3f m (xy %.3f m) over %d samples"
          % (rmse(hover4), rmse(hover4, 2), len(hover4)))
    print("[demo] hover, 3 rotors:  position RMSE %.3f m (xy %.3f m) over %d samples, "
          "mean |yaw rate| %.1f rad/s" % (rmse(hover3), rmse(hover3, 2), len(hover3), mean_yaw))
    print("[demo] 9-setpoint square: RMSE to active setpoint %.3f m (all), "
          "%.3f m (last 2 s of each step)" % (rmse(square), rmse(settled)))
    if final:
        f = final[-1]
        print("[demo] final position (%.2f, %.2f, %.2f) m, setpoint (0, 0, %.1f)"
              % (f[1], f[2], f[3], HOVER_Z))
    print("[demo] after failure: min z %.2f m, max z %.2f m" % (min_z, max_z))

    out_dir = os.environ.get("FTC_OUTPUT_DIR") or tempfile.mkdtemp(prefix="ftc_demo_")
    if not os.path.isdir(out_dir):
        os.makedirs(out_dir)
    path = os.path.join(out_dir, "ftc_flight.csv")
    with open(path, "w") as fh:
        w = csv.writer(fh)
        w.writerow(["t", "x", "y", "z", "yaw_rate", "phase", "ref_x", "ref_y", "ref_z"])
        w.writerows(rec.samples)
    print("[demo] trajectory written to %s" % path)

    ok_air = min_z > MIN_Z_AIRBORNE
    ok_rmse = rmse(hover3) <= MAX_HOVER_RMSE
    ok_spin = mean_yaw >= MIN_YAW_RATE
    print("[demo] criteria: airborne after failure (min z > %.2f m): %s; "
          "3-rotor hover RMSE <= %.2f m: %s; mean |yaw rate| >= %.1f rad/s: %s"
          % (MIN_Z_AIRBORNE, ok_air, MAX_HOVER_RMSE, ok_rmse, MIN_YAW_RATE, ok_spin))
    passed = ok_air and ok_rmse and ok_spin
    print("[demo] RESULT: %s" % ("PASS" if passed else "FAIL"))
    sys.stdout.flush()
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())

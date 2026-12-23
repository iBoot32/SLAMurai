#!/usr/bin/env python3
# Run once with the robot at rest: python3 global_localize.py [timeout_s]
# Reads /map and /scan, finds the pose with localizer.py, publishes /initialpose only for a clear, well-fitting result.
# Otherwise prints why (poor fit / ambiguous) and tries again with fresh scans until the timeout. Move the robot a little if it says ambiguous.
import time; T0 = time.time()   # clock starts before the slow imports
import sys, numpy as np, rclpy
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseWithCovarianceStamped
import localizer as L

def log(m): print("[global_localize +%.1fs] %s" % (time.time() - T0, m), flush=True)   # seconds since start, flushed so it shows in the launch log

SCANS = 10                # scans per attempt: per-beam median removes people walking past (10 scans = 1.4 s at 7.3 Hz)
SIGMA_XY, SIGMA_YAW = 0.05, np.radians(2.0)   # reported spread: 2-3x the median / 95th percentile errors in test_localizer.py (0.02 m, 0.3 deg median)

def main():
    timeout = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0
    rclpy.init(); n = rclpy.create_node("global_localize"); st = {"map": None, "scans": [], "info": None}
    def on_map(g):
        log("map received %dx%d, res %.3f" % (g.info.width, g.info.height, g.info.resolution))
        st["map"] = L.Map(np.array(g.data, dtype=np.int8).reshape(g.info.height, g.info.width), g.info.resolution, (g.info.origin.position.x, g.info.origin.position.y))
    def on_scan(s):
        if st["info"] is None: log("first scan received")
        st["scans"].append(np.array(s.ranges, dtype=float)); st["info"] = (s.angle_min, s.angle_increment, s.range_min, s.range_max)
    n.create_subscription(OccupancyGrid, "/map", on_map, QoSProfile(depth=1, durability=QoSDurabilityPolicy.RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL, reliability=QoSReliabilityPolicy.RMW_QOS_POLICY_RELIABILITY_RELIABLE))
    n.create_subscription(LaserScan, "/scan", on_scan, qos_profile_sensor_data)
    pub = n.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
    amcl = []
    n.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", amcl.append, qos_profile_sensor_data)   # best-effort matches any publisher
    t0 = time.time(); prev = None; tries = 0; log("imports and node setup done")
    log("started, timeout %.0f s, waiting for /map and /scan" % timeout)
    while time.time() - t0 < timeout:
        rclpy.spin_once(n, timeout_sec=0.1)
        if st["map"] is None or len(st["scans"]) < SCANS: continue
        scans, st["scans"] = np.array(st["scans"]), []
        r = np.nanmedian(np.where(np.isfinite(scans), scans, np.nan), axis=0)      # per-beam median over finite readings; all-inf beams stay nan
        a0, inc, rmin, rmax = st["info"]
        tries += 1; log("try %d: %d scans ready, searching" % (tries, SCANS))
        t1 = time.time(); res = L.localize(st["map"], r, a0, inc, rmin, rmax)
        if not res["ok"]:
            log("try %d: search %.1f s, rejected: %s | inlier %.2f, blocked %.2f, margin %.2f, valid beams %d. Trying again with new scans." % (tries, time.time() - t1, res["reason"], res.get("inlier", -1), res.get("blocked", -1), res.get("margin", -1), int(np.isfinite(r).sum()))); continue   # keep the earlier candidate: two ok batches that agree are enough, they need not be back to back
        x, y, yaw = res["pose"]
        log("try %d: search %.1f s, ok: x %.3f y %.3f yaw %.3f | inlier %.2f, blocked %.2f, margin %.2f" % (tries, time.time() - t1, x, y, yaw, res["inlier"], res["blocked"], res["margin"]))
        # two separate batches of scans must give the same pose (within 0.1 m and 3 deg, about 5x the test error) before anything is published
        if prev is None or np.hypot(x - prev[0], y - prev[1]) > 0.10 or abs(L.wrap(yaw - prev[2])) > np.radians(3.0):
            prev = (x, y, yaw); log("candidate stored: waiting for a second matching batch"); continue
        m = PoseWithCovarianceStamped(); m.header.frame_id = "map"; m.header.stamp = n.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = float(x), float(y)
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = float(np.sin(yaw / 2)), float(np.cos(yaw / 2))
        c = [0.0] * 36; c[0] = c[7] = SIGMA_XY ** 2; c[35] = SIGMA_YAW ** 2; m.pose.covariance = c
        for k in range(5):      # AMCL may still be starting (lifecycle): resend every 3 s until the AMCL pose agrees
            del amcl[:]
            t_ns = n.get_clock().now().nanoseconds - 100000000     # stamp 0.1 s in the past: TF has data for it (now is a few ms ahead of the latest TF)
            m.header.stamp.sec = int(t_ns // 10**9); m.header.stamp.nanosec = int(t_ns % 10**9); pub.publish(m); log("published /initialpose %d of 5" % (k + 1))
            t2 = time.time(); ok_amcl = False
            while time.time() - t2 < 3.0 and not ok_amcl:
                rclpy.spin_once(n, timeout_sec=0.1)
                if amcl and np.hypot(amcl[-1].pose.pose.position.x - x, amcl[-1].pose.pose.position.y - y) < 0.3: ok_amcl = True
            if ok_amcl: log("AMCL pose agrees %.1f s after publish" % (time.time() - t2)); break
        else: log("WARNING: AMCL pose did not confirm after 5 publishes")
        log("converged after %d tries, total %.1f s | x %.3f y %.3f yaw %.3f rad" % (tries, time.time() - T0, x, y, yaw))
        return 0
    log("no confident pose before the timeout (%d tries)" % tries); return 1

if __name__ == "__main__":
    sys.exit(main())

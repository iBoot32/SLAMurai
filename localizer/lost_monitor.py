#!/usr/bin/env python3
# Watches how well the live scan fits the map at the current pose. If the fit stays bad, runs the global search once the robot is at rest and
# publishes /initialpose only for a confident pose that clearly beats the current one. It never moves or stops the robot.
# Topics out: /localization_lost (std_msgs/Bool, latched view of the sustained-bad state), /initialpose (only on a confident relocalization).
# Usage: python3 lost_monitor.py [--log-only]
import sys, time, collections, numpy as np, rclpy
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from std_msgs.msg import Bool
from geometry_msgs.msg import PoseWithCovarianceStamped
import localizer as L

# Thresholds: fit_vs_offset.py on the real snapshot. At the true pose inlier 0.93 to 0.94, blocked 0.08 to 0.09 (60 scans). With a pose error of 0.2 m the
# median is inlier 0.58, blocked 0.21; 0.5 m: 0.37, 0.40; 15 deg: 0.38, 0.41. So "bad" = inlier < 0.6 or blocked > 0.25: flags 75 % of 0.2 m errors and all errors >= 0.5 m or >= 15 deg.
BAD_INLIER, BAD_BLOCKED = 0.6, 0.25
BAD_SECONDS = 5.0       # the fit must stay bad this long (a person walking past a scan lasts about 1 to 2 s)
CHECK_PERIOD = 0.5      # s between fit checks (2 Hz: a check is 10 ms on the PC, about 0.1 s on the Jetson)
REST_LIN, REST_ANG = 0.02, np.radians(1.0)   # at rest = odom moved less than this over the 10 scan batch (about 1.4 s)
SCANS = 10              # scans per search, per-beam median
COOLDOWN_FAIL, COOLDOWN_OK = 60.0, 30.0   # s between searches: a failed search costs CPU, a published pose resets AMCL's particles
MAX_SEARCHES_PER_HOUR = 20
SIGMA_XY, SIGMA_YAW = 0.05, np.radians(2.0)   # reported spread, same as global_localize.py

def yaw_of(q): return np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
def compose(a, b):   # pose b given in frame a (both x, y, yaw)
    c, s = np.cos(a[2]), np.sin(a[2]); return np.array([a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], L.wrap(a[2] + b[2])])

def main():
    log_only = "--log-only" in sys.argv
    rclpy.init(); n = rclpy.create_node("lost_monitor"); st = {"map": None, "map_odom": None, "odom": None, "info": None, "scan": None}
    hist = collections.deque(maxlen=400)   # (stamp seconds, odom->base_footprint pose), 10 s at 40 Hz
    def on_map(g):
        st["map"] = L.Map(np.array(g.data, dtype=np.int8).reshape(g.info.height, g.info.width), g.info.resolution, (g.info.origin.position.x, g.info.origin.position.y))
    def on_tf(msg):
        for t in msg.transforms:
            p = np.array([t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)])
            if (t.header.frame_id, t.child_frame_id) == ("map", "odom"): st["map_odom"] = p
            elif (t.header.frame_id, t.child_frame_id) == ("odom", "base_footprint"):
                st["odom"] = p; hist.append((t.header.stamp.sec + 1e-9 * t.header.stamp.nanosec, p))
    def on_scan(s):
        st["scan"] = (s.header.stamp.sec + 1e-9 * s.header.stamp.nanosec, np.array(s.ranges, dtype=float)); st["info"] = (s.angle_min, s.angle_increment, s.range_min, s.range_max)
    n.create_subscription(OccupancyGrid, "/map", on_map, QoSProfile(depth=1, durability=QoSDurabilityPolicy.RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL, reliability=QoSReliabilityPolicy.RMW_QOS_POLICY_RELIABILITY_RELIABLE))
    n.create_subscription(TFMessage, "/tf", on_tf, 100)
    n.create_subscription(LaserScan, "/scan", on_scan, qos_profile_sensor_data)
    pub_init = n.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10); pub_lost = n.create_publisher(Bool, "/localization_lost", 10)
    def odom_at(t):   # odom->base_footprint nearest in time to a scan stamp
        if not hist: return None
        best = min(hist, key=lambda h: abs(h[0] - t)); return best[1] if abs(best[0] - t) < 0.2 else None
    bad_since = None; last_check = 0.0; last_search = -1e9; cooldown = 0.0; searches = []; lost = False; last_log = 0.0
    print("lost_monitor running%s" % (" (log only)" if log_only else ""), flush=True)
    while rclpy.ok():
        rclpy.spin_once(n, timeout_sec=0.1); now = time.time()
        if st["map"] is None or st["scan"] is None or st["map_odom"] is None or now - last_check < CHECK_PERIOD: continue
        last_check = now; stamp, rng = st["scan"]; o = odom_at(stamp)
        if o is None: continue
        pose = compose(st["map_odom"], o); a0, inc, rmin, rmax = st["info"]
        a, r = L.prepare_scan(rng, a0, inc, rmin, rmax)
        if len(r) < 60: continue
        inl, blk, _ = L.evaluate(st["map"], a, r, *pose)
        bad = inl < BAD_INLIER or blk > BAD_BLOCKED
        bad_since = (bad_since or now) if bad else None
        was = lost; lost = bad_since is not None and now - bad_since >= BAD_SECONDS
        pub_lost.publish(Bool(data=lost))
        if lost != was: print("%s: localization %s (inlier %.2f, blocked %.2f)" % (time.strftime("%H:%M:%S"), "LOST suspected" if lost else "fit recovered", inl, blk), flush=True)
        if now - last_log > 30: last_log = now; print("%s fit inlier %.2f blocked %.2f pose %.2f %.2f %.2f" % (time.strftime("%H:%M:%S"), inl, blk, *pose), flush=True)
        if not lost or log_only or now - last_search < cooldown: continue
        searches = [t for t in searches if now - t < 3600]
        if len(searches) >= MAX_SEARCHES_PER_HOUR: continue
        # search only at rest: collect SCANS fresh scans and check the robot did not move meanwhile
        batch = []; stamp0 = None; start_odom = None; moved = False; t0 = time.time(); last_stamp = None
        while len(batch) < SCANS and time.time() - t0 < 10.0:
            rclpy.spin_once(n, timeout_sec=0.1)
            if st["scan"] is not None and st["scan"][0] != last_stamp:
                last_stamp = st["scan"][0]; batch.append(st["scan"][1])
                oo = odom_at(last_stamp)
                if oo is not None:
                    start_odom = oo if start_odom is None else start_odom
                    if np.hypot(*(oo[:2] - start_odom[:2])) > REST_LIN or abs(L.wrap(oo[2] - start_odom[2])) > REST_ANG: moved = True
        if len(batch) < SCANS or moved: continue          # robot moving: stay bad, try again at the next check
        last_search = time.time(); searches.append(last_search)
        r = np.nanmedian(np.where(np.isfinite(np.array(batch)), np.array(batch), np.nan), axis=0)
        cur = compose(st["map_odom"], st["odom"]); t1 = time.time()
        res = L.localize(st["map"], r, a0, inc, rmin, rmax, extra=[tuple(cur)]); dt = time.time() - t1
        cooldown = COOLDOWN_FAIL
        if not res["ok"]: print("%s search %.1f s: no change (%s)" % (time.strftime("%H:%M:%S"), dt, res["reason"]), flush=True); continue
        x, y, yaw = res["pose"]
        if np.hypot(x - cur[0], y - cur[1]) < L.DISTINCT_XY and abs(L.wrap(yaw - cur[2])) < L.DISTINCT_TH:
            print("%s search %.1f s: the current pose is the best fit, nothing to change (obstacle or unmapped area?)" % (time.strftime("%H:%M:%S"), dt), flush=True); continue
        m = PoseWithCovarianceStamped(); m.header.frame_id = "map"; m.header.stamp = n.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = float(x), float(y)
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = float(np.sin(yaw / 2)), float(np.cos(yaw / 2))
        c = [0.0] * 36; c[0] = c[7] = SIGMA_XY ** 2; c[35] = SIGMA_YAW ** 2; m.pose.covariance = c
        pub_init.publish(m); cooldown = COOLDOWN_OK; bad_since = None
        print("%s RELOCALIZED in %.1f s: from (%.2f, %.2f, %.2f) to (%.3f, %.3f, %.3f), inlier %.2f, blocked %.2f, margin %.2f" % (time.strftime("%H:%M:%S"), dt, *cur, x, y, yaw, res["inlier"], res["blocked"], res["margin"]), flush=True)

if __name__ == "__main__":
    main()

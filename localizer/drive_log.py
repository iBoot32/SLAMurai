# Read-only drive logger. Writes one JSON line per 0.1 s plus a line for every new global plan. Stop with Ctrl-C or kill.
# Fields per row: t, cmd (vx, vy, w), filt (vx, vy, w), rf2o, wheel, pose (map x, y, yaw), rmin (nearest scan range),
# rdir (nearest range within +-30 deg of the measured velocity direction, body frame), goal-less on purpose: cross-track comes from the plan lines offline.
import sys, time, json, numpy as np, rclpy
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from tf2_msgs.msg import TFMessage

def yaw_of(q): return np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

def main():
    out = open(sys.argv[1], "w")
    rclpy.init(); n = rclpy.create_node("drive_log")
    st = {"cmd": [0, 0, 0], "filt": None, "rf2o": None, "wheel": None, "map_odom": None, "odom": None, "scan": None}
    def tw(o): v = o.twist.twist; return [v.linear.x, v.linear.y, v.angular.z]
    n.create_subscription(Twist, "/cmd_vel", lambda m: st.update(cmd=[m.linear.x, m.linear.y, m.angular.z]), 10)
    n.create_subscription(Odometry, "/odometry/filtered", lambda m: st.update(filt=tw(m)), 10)
    n.create_subscription(Odometry, "/odom_rf2o", lambda m: st.update(rf2o=tw(m)), 10)
    n.create_subscription(Odometry, "/odometry/raw", lambda m: st.update(wheel=tw(m)), 10)
    n.create_subscription(LaserScan, "/scan", lambda m: st.update(scan=m), qos_profile_sensor_data)
    def on_tf(msg):
        for t in msg.transforms:
            p = [t.transform.translation.x, t.transform.translation.y, float(yaw_of(t.transform.rotation))]
            if (t.header.frame_id, t.child_frame_id) == ("map", "odom"): st["map_odom"] = p
            elif (t.header.frame_id, t.child_frame_id) == ("odom", "base_footprint"): st["odom"] = p
    n.create_subscription(TFMessage, "/tf", on_tf, 100)
    def on_plan(m):
        pts = [[p.pose.position.x, p.pose.position.y] for p in m.poses]
        out.write(json.dumps({"plan": pts, "t": time.time()}) + "\n")
    n.create_subscription(Path, "/plan", on_plan, 10)

    def tick():
        s, f = st["scan"], st["filt"]
        if s is None or f is None or st["map_odom"] is None or st["odom"] is None: return
        r = np.array(s.ranges, dtype=float); ang = s.angle_min + s.angle_increment * np.arange(len(r))
        ok = np.isfinite(r) & (r > s.range_min) & (r < s.range_max)
        rmin = float(r[ok].min()) if ok.any() else None
        rdir = None
        if np.hypot(f[0], f[1]) > 0.03 and ok.any():      # direction of the measured motion in the robot frame
            d = np.arctan2(f[1], f[0]); dd = np.abs(np.arctan2(np.sin(ang - d), np.cos(ang - d)))
            sel = ok & (dd < np.radians(30))
            rdir = float(r[sel].min()) if sel.any() else None
        a, b = st["map_odom"], st["odom"]; c, sn = np.cos(a[2]), np.sin(a[2])
        pose = [a[0] + c * b[0] - sn * b[1], a[1] + sn * b[0] + c * b[1], a[2] + b[2]]
        out.write(json.dumps({"t": time.time(), "cmd": st["cmd"], "filt": f, "rf2o": st["rf2o"], "wheel": st["wheel"], "pose": pose, "rmin": rmin, "rdir": rdir}) + "\n")
        out.flush()
    n.create_timer(0.1, tick)
    print("drive_log running ->", sys.argv[1]); rclpy.spin(n)

if __name__ == "__main__": main()

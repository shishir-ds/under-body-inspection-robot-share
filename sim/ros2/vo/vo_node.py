"""Planar visual odometry from the upward camera (ROS 2 node, runs in a ROS 2 container next to the sim).
The camera looks up at the underbody, which is nearly a plane at height Z. Between two frames:
  ORB features -> matches -> 2-D similarity (shift + rotation) by RANSAC -> metres = pixels * Z / f,
  with Z from the depth image (stand-in for a real range source: up-pointing ToF, or stereo).
The camera is offset from the base origin, so the base motion is the camera motion minus the lever-arm term.
Publishes /vo/odom: a twist (vx, vy, vyaw) with covariance for the EKF, and the integrated pose (for plots).
Sign convention (see ROPT in scene_ros2.py): image +u = body +y, image +v = body -x, camera looks up (+z)."""
import math, sys, numpy as np, cv2, rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo, Imu
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
CAM_XY = np.array([0.25, 0.13])           # camera position in the base frame (crawler_v5 URDF, up_camera_front)
YAW_SIGN = float(sys.argv[1]) if len(sys.argv) > 1 else -1.0
TURN_GATE = 0.10        # rad/s: above this yaw rate (IMU gyro) the camera sweeps too fast for reliable matching, so VO is not published and the EKF holds position on wheel + IMU
TURN_HOLD = 0.4         # s: stay gated this long after the rate drops
class VO(Node):
    def __init__(s):
        super().__init__("vo_node"); s.prev = None; s.depth = None; s.dimg = None; s.f = None; s.pose = np.zeros(3); s.turn_until = -1.0; s.sim_t = 0.0
        s.orb = cv2.ORB_create(1200, fastThreshold=7); s.bf = cv2.BFMatcher(cv2.NORM_HAMMING); s.clahe = cv2.createCLAHE(3.0, (8, 8))
        s.cmd_vx = 0.0; s.t_cmd = -1e9; s.create_subscription(Twist, "/cmd_vel", s.on_cmd, 10)
        s.create_subscription(Imu, "/imu/data", s.on_imu, 50)
        s.create_subscription(CameraInfo, "/up_camera_front/camera_info", lambda m: setattr(s, "f", m.k[0]), 5)
        s.create_subscription(Image, "/up_camera_front/depth", s.on_depth, 5)
        s.create_subscription(Image, "/up_camera_front/image_raw", s.on_img, 5)
        s.pub = s.create_publisher(Odometry, "/vo/odom", 10); s.n_ok = s.n_bad = 0; s.why = {'kp': 0, 'match': 0, 'inl': 0, 'turn': 0}; s.last_counts = (0, 0)
    def on_cmd(s, m): s.cmd_vx = m.linear.x; s.t_cmd = s.sim_t
    def on_imu(s, m):
        s.sim_t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if abs(m.angular_velocity.z) > TURN_GATE: s.turn_until = s.sim_t + TURN_HOLD
    def on_depth(s, m):
        d = np.frombuffer(m.data, np.float32).reshape(m.height, m.width).copy(); s.dimg = d; dv = d[d > 0.02]; s.depth = float(np.median(dv)) if dv.size > 100 else None
    def on_img(s, m):
        if s.f is None or s.depth is None: return
        g = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3).mean(-1).astype(np.uint8); g = s.clahe.apply(g)
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9; kp, ds = s.orb.detectAndCompute(g, None)
        cur = (t, kp, ds, s.depth, s.dimg)
        if s.prev is not None and ds is not None and s.prev[2] is not None and len(kp) > 15 and len(s.prev[1]) > 15:
            t0, kp0, ds0, z0, dimg0 = s.prev; dt = t - t0
            mt = [a for a, b in s.bf.knnMatch(ds0, ds, k=2) if a.distance < 0.8 * b.distance] if len(ds) > 2 else []
            if dt > 0 and len(mt) >= 12:
                q0 = np.float32([kp0[a_.queryIdx].pt for a_ in mt]); q1 = np.float32([kp[a_.trainIdx].pt for a_ in mt])
                zz0 = np.array([dimg0[int(min(max(p[1], 0), m.height - 1)), int(min(max(p[0], 0), m.width - 1))] for p in q0]); zz1 = np.array([s.dimg[int(min(max(p[1], 0), m.height - 1)), int(min(max(p[0], 0), m.width - 1))] for p in q1])
                okz = (zz0 > 0.02) & (zz1 > 0.02) & (np.abs(zz0 - zz1) < 0.05)           # same surface in both frames
                c = (m.width / 2, m.height / 2); mt_ok = int(okz.sum())
                if mt_ok < 12: s.n_bad += 1; s.why['match'] += 1; s.prev = cur; return
                # metric coordinates in the camera / base axes (x forward = -image v, y left = image u), per feature depth
                P0 = np.stack([-(q0[okz, 1] - c[1]) * zz0[okz] / s.f, (q0[okz, 0] - c[0]) * zz0[okz] / s.f], 1).astype(np.float32)
                P1 = np.stack([-(q1[okz, 1] - c[1]) * zz1[okz] / s.f, (q1[okz, 0] - c[0]) * zz1[okz] / s.f], 1).astype(np.float32)
                A, inl = cv2.estimateAffinePartial2D(P0, P1, method=cv2.RANSAC, ransacReprojThreshold=0.004)
                n = int(inl.sum()) if inl is not None else 0
                if A is not None and n >= 12:
                    theta = math.atan2(A[1, 0], A[0, 0]); dpsi = -theta                 # points rotate the opposite way to the camera
                    Rr = np.array([[math.cos(dpsi), -math.sin(dpsi)], [math.sin(dpsi), math.cos(dpsi)]])
                    d_cam = -Rr @ np.array([A[0, 2], A[1, 2]])
                    d_base = d_cam - (Rr @ CAM_XY - CAM_XY)
                    o = Odometry(); o.header = m.header; o.header.frame_id = "odom"; o.child_frame_id = "base_link"
                    o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.angular.z = float(d_base[0] / dt), float(d_base[1] / dt), float(dpsi / dt)
                    var = 0.0015 + 0.04 / n
                    o.twist.covariance = [0.0] * 36
                    for k, v in ((0, var), (7, var), (14, 1e3), (21, 1e3), (28, 1e3), (35, 4 * var)): o.twist.covariance[k] = v
                    ps = s.pose; ps[2] += dpsi; ps[0] += math.cos(ps[2]) * d_base[0] - math.sin(ps[2]) * d_base[1]; ps[1] += math.sin(ps[2]) * d_base[0] + math.cos(ps[2]) * d_base[1]
                    o.pose.pose.position.x, o.pose.pose.position.y = float(ps[0]), float(ps[1]); o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(ps[2] / 2), math.cos(ps[2] / 2)
                    o.pose.covariance = [0.0] * 36
                    vcmd = abs(s.cmd_vx) if s.sim_t - s.t_cmd < 0.6 else 0.0
                    if abs(d_base[0] / dt) > vcmd + 0.08 or abs(d_base[1] / dt) > 0.08: s.why['spike'] = s.why.get('spike', 0) + 1      # faster than commanded (+ margin) or sideways on a skid-steer base: a wrong match, not motion
                    elif t < s.turn_until: s.why['turn'] += 1      # turning in place: pose integrated above is not published, EKF gets no VO velocity
                    else: s.pub.publish(o); s.n_ok += 1
                else: s.n_bad += 1; s.why['inl'] += 1
            else: s.n_bad += 1; s.why['match'] += 1
            if (s.n_ok + s.n_bad) % 20 == 0: s.get_logger().info(f"vo ok {s.n_ok} lost {s.n_bad} (few matches {s.why['match']}, few inliers {s.why['inl']}, gated while turning {s.why['turn']}) feats {len(kp)} last matches {len(mt)} depth {s.depth:.3f}")
        s.prev = cur
rclpy.init(); n = VO()
try: rclpy.spin(n)
except KeyboardInterrupt: pass

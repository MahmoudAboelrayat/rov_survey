#!/usr/bin/env python3
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import Odometry, Path, OccupancyGrid
from nav_msgs.srv import GetPlan
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from scipy.spatial.transform import Rotation
from scipy.ndimage import binary_dilation


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def motion_profile(distance, t, v_max, a_max):
    d = abs(distance)
    t_acc = v_max / a_max
    d_acc = 0.5 * a_max * t_acc**2
    if d < 2 * d_acc:                       # too short to reach v_max: triangle
        v_pk = (a_max * d) ** 0.5
        t_acc = v_pk / a_max
        t_cru = 0.0
    else:                                   # trapezoid
        v_pk = v_max
        t_cru = (d - 2 * d_acc) / v_max

    t_total = 2 * t_acc + t_cru
    a = a_max

    t = min(max(t, 0.0), t_total)
    if t < t_acc:
        v = a * t                           # accelerating
        s = 0.5 * a * t**2
    elif t < t_acc + t_cru:
        v = v_pk                            # cruising
        s = 0.5 * a * t_acc**2 + v * (t - t_acc)
    else:
        tr = t_total - t
        v = a * tr                          # decelerating
        s = d - 0.5 * a * tr**2
    return s, v, t_total


class Planer(Node):

    def __init__(self):
        super().__init__('planer')
        self.declare_parameter('length', 8.0)
        self.declare_parameter('spacing', 2.0)
        self.declare_parameter('n_lines', 5)
        self.declare_parameter('v_max', 1.0)       # translation limits
        self.declare_parameter('a_max', 1.0)
        self.declare_parameter('w_max', 0.5)       # yaw-rate limit [rad/s]
        self.declare_parameter('alpha_max', 0.5)   # yaw acceleration limit [rad/s^2]
        self.declare_parameter('odom_topic', '/imu_dvl_ekf/odometry')
        self.declare_parameter('setpoint_topic', '/mission/setpoint')
        self.declare_parameter('path_topic', '/mission/path')
        self.declare_parameter('frame_id', 'odom')
        self.declare_parameter('rate', 20.0)
        self.declare_parameter('path_dt', 0.5)   # sampling step of the published Path [s]
        self.declare_parameter('depth_status_topic', '/controller/depth_status')
        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('plan_service', '/plan')
        self.declare_parameter('clearance', 0.5)       # obstacle inflation radius [m]
        self.declare_parameter('occupied_th', 50)      # cell value counted as occupied
        self.declare_parameter('goal_tolerance', 0.5)  # GetPlan tolerance [m]
        self.declare_parameter('retry_period', 2.0)    
        self.declare_parameter('detour_v_max', 0.5)    # speed along detour
        self.declare_parameter('path_ds', 0.05)        # 
        self.declare_parameter('corner_cut', 0.5)      # max distance rounded off before/after a corner 
        self.declare_parameter('detour_margin', 1.0)   # leave/rejoin the line this far from the object [m]

        self.v_max = self.get_parameter('v_max').value
        self.a_max = self.get_parameter('a_max').value
        self.w_max = self.get_parameter('w_max').value
        self.alpha_max = self.get_parameter('alpha_max').value
        self.length = self.get_parameter('length').value
        self.spacing = self.get_parameter('spacing').value
        self.n_lines = self.get_parameter('n_lines').value
        self.frame_id = self.get_parameter('frame_id').value
        self.path_dt = self.get_parameter('path_dt').value
        self.clearance = self.get_parameter('clearance').value
        self.occupied_th = self.get_parameter('occupied_th').value
        self.goal_tolerance = self.get_parameter('goal_tolerance').value
        self.retry_period = self.get_parameter('retry_period').value
        self.detour_v_max = self.get_parameter('detour_v_max').value
        self.path_ds = self.get_parameter('path_ds').value
        self.corner_cut = self.get_parameter('corner_cut').value
        self.detour_margin = self.get_parameter('detour_margin').value

        self.wps = []            # mission waypoints, relative to the start point
        self.lawnmower()
        self.get_logger().info(
            f'Lawnmower: length {self.length}, spacing {self.spacing}, '
            f'n_lines {self.n_lines} -> {len(self.wps)} waypoints')

        self.origin = None
        self.segments = []       # list of dicts, type 'turn' or 'line'
        self.k = 0
        self.t_start = None
        self.done = False
        self.depth_stable = False

        self.pose = None         # current robot (x, y, yaw)
        self.grid = None         # inflated occupancy (bool array [row=y, col=x])
        self.grid_info = None
        self.hold = None         # (x, y, yaw) held while waiting for a plan
        self.waiting_for_plan = False
        self.last_plan_request = None

        self.sp_pub = self.create_publisher(
            Odometry, self.get_parameter('setpoint_topic').value, 10)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.path_pub = self.create_publisher(
            Path, self.get_parameter('path_topic').value, latched)

        self.odom_sub = self.create_subscription(
            Odometry, self.get_parameter('odom_topic').value, self.odom_cb, 10)
        self.depth_sub = self.create_subscription(
            String, self.get_parameter('depth_status_topic').value, self.depth_status_cb, 10)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(
            OccupancyGrid, self.get_parameter('map_topic').value, self.map_cb, map_qos)

        self.plan_client = self.create_client(GetPlan, self.get_parameter('plan_service').value)

        self.create_timer(1.0 / self.get_parameter('rate').value, self.update)
        self.get_logger().info('Waiting for odometry to anchor the mission...')

    def lawnmower(self):
        for i in range(int(self.n_lines)):
            y = i * self.spacing
            if i % 2 == 0:
                self.wps.append((0.0, y))
                self.wps.append((self.length, y))
            else:
                self.wps.append((self.length, y))
                self.wps.append((0.0, y))

    def turn_seg(self, P, yaw0, yaw1):
        dyaw = wrap(yaw1 - yaw0)
        if abs(dyaw) <= 1e-3:
            return None
        _, _, T = motion_profile(dyaw, 0.0, self.w_max, self.alpha_max)
        return {'type': 'turn', 'P': P, 'yaw0': yaw0, 'dyaw': dyaw, 'T': T}

    def segments_from_points(self, pts, yaw, planned=False):
        segs = []
        for A, B in zip(pts[:-1], pts[1:]):
            dx, dy = B[0] - A[0], B[1] - A[1]
            d = math.hypot(dx, dy)
            if d < 1e-6:
                continue
            target_yaw = math.atan2(dy, dx)             
            turn = self.turn_seg(A, yaw, target_yaw)
            if turn:
                segs.append(turn)
            _, _, T = motion_profile(d, 0.0, self.v_max, self.a_max)
            segs.append({'type': 'line', 'A': A, 'u': (dx / d, dy / d), 'd': d,
                         'yaw': target_yaw, 'T': T, 'planned': planned})
            yaw = target_yaw
        return segs, yaw

    def line_pts(self, A, B):
        d = math.dist(A, B)
        n = max(1, int(math.ceil(d / self.path_ds)))
        return [(A[0] + (B[0] - A[0]) * i / n, A[1] + (B[1] - A[1]) * i / n) for i in range(n)]

    def corner_pts(self, P, u_in, u_out, c):
        A = (P[0] - c * u_in[0], P[1] - c * u_in[1])
        B = (P[0] + c * u_out[0], P[1] + c * u_out[1])
        n = max(2, int(math.ceil(2 * c / self.path_ds)))
        out = []
        for i in range(n):
            s = i / n
            out.append(((1 - s)**2 * A[0] + 2 * s * (1 - s) * P[0] + s**2 * B[0],
                        (1 - s)**2 * A[1] + 2 * s * (1 - s) * P[1] + s**2 * B[1]))
        return out

    def spline_seg(self, corners, yaw0):
        # drop (nearly) coincident corners
        P = [corners[0]]
        for p in corners[1:]:
            if math.hypot(p[0] - P[-1][0], p[1] - P[-1][1]) > 1e-3:
                P.append(p)
        if len(P) < 2:
            return None, yaw0

        L = [math.dist(a, b) for a, b in zip(P[:-1], P[1:])]
        U = [((b[0] - a[0]) / d, (b[1] - a[1]) / d) for a, b, d in zip(P[:-1], P[1:], L)]

        # cut length at each inner corner: as large as allowed, shrunk if the curve hits the map
        cuts = [0.0] * len(P)
        for i in range(1, len(P) - 1):
            c = min(self.corner_cut, L[i - 1] / 2, L[i] / 2)
            while c > self.path_ds:
                curve = self.corner_pts(P[i], U[i - 1], U[i], c)
                if self.grid is None or not any(self.occupied(x, y) for x, y in curve):
                    break
                c *= 0.5
            cuts[i] = c if c > self.path_ds else 0.0

        # straight part of each leg, then the rounded corner at its end
        XY = []
        for i in range(len(L)):
            a = (P[i][0] + cuts[i] * U[i][0], P[i][1] + cuts[i] * U[i][1])
            b = (P[i + 1][0] - cuts[i + 1] * U[i][0], P[i + 1][1] - cuts[i + 1] * U[i][1])
            XY += self.line_pts(a, b)
            if cuts[i + 1] > 0.0:
                XY += self.corner_pts(P[i + 1], U[i], U[i + 1], cuts[i + 1])
        XY.append(P[-1])
        X = np.array([p[0] for p in XY])
        Y = np.array([p[1] for p in XY])
        n_corners = len(P) - 2

        # arc length, tangent heading and its derivative along the path
        S = np.concatenate(([0.0], np.cumsum(np.hypot(np.diff(X), np.diff(Y)))))
        keep = np.concatenate(([True], np.diff(S) > 1e-9))
        X, Y, S = X[keep], Y[keep], S[keep]
        H = np.unwrap(np.arctan2(np.gradient(Y), np.gradient(X)))
        dH = np.gradient(H, S) if len(S) > 2 else np.zeros_like(S)

        # blend from the robot's current heading into the tangent while moving
        off = wrap(yaw0 - H[0])
        blend = max(1e-3, min(S[-1] / 2, abs(off) * self.detour_v_max / self.w_max))

        _, _, T = motion_profile(S[-1], 0.0, self.detour_v_max, self.a_max)
        seg = {'type': 'spline', 'X': X, 'Y': Y, 'S': S, 'H': H, 'dH': dH, 'd': float(S[-1]),
               'off': off, 'blend': blend, 'corners': n_corners, 'T': T, 'planned': True}
        return seg, wrap(H[-1])

    def build_trajectory(self, origin, yaw0):
        self.origin = origin
        ox, oy, _ = origin
        pts = [(ox + x, oy + y) for x, y in self.wps]
        self.segments, _ = self.segments_from_points(pts, yaw0)
        total = sum(seg['T'] for seg in self.segments)
        n_turns = sum(seg['type'] == 'turn' for seg in self.segments)
        self.get_logger().info(
            f'Trajectory: {len(self.segments) - n_turns} lines + {n_turns} turns, '
            f'{total:.1f} s total')

    def sample(self, k, t):
        seg = self.segments[k]
        if seg['type'] == 'turn':
            s, w, _ = motion_profile(seg['dyaw'], t, self.w_max, self.alpha_max)
            sgn = math.copysign(1.0, seg['dyaw'])
            x, y = seg['P']
            return x, y, wrap(seg['yaw0'] + sgn * s), 0.0, 0.0, sgn * w
        if seg['type'] == 'spline':
            s, v, _ = motion_profile(seg['d'], t, self.detour_v_max, self.a_max)
            S = seg['S']
            x, y = np.interp(s, S, seg['X']), np.interp(s, S, seg['Y'])
            h = float(np.interp(s, S, seg['H']))             # path tangent
            wz = v * float(np.interp(s, S, seg['dH']))       # yaw-rate feed-forward = v * curvature
            f = min(s / seg['blend'], 1.0)
            yaw = h + (1.0 - f) * seg['off']                  # start heading -> tangent
            if f < 1.0:
                wz -= v * seg['off'] / seg['blend']
            return float(x), float(y), wrap(yaw), v * math.cos(h), v * math.sin(h), wz
        A, u = seg['A'], seg['u']
        s, v, _ = motion_profile(seg['d'], t, self.v_max, self.a_max)
        return A[0] + s * u[0], A[1] + s * u[1], seg['yaw'], v * u[0], v * u[1], 0.0

    @staticmethod
    def seg_end(seg):
        if seg['type'] == 'spline':
            return (float(seg['X'][-1]), float(seg['Y'][-1]))
        A, u, d = seg['A'], seg['u'], seg['d']
        return (A[0] + d * u[0], A[1] + d * u[1])

    def map_cb(self, msg: OccupancyGrid):
        info = msg.info
        occ = np.array(msg.data, dtype=np.int16).reshape(info.height, info.width)
        occ = occ >= self.occupied_th                    # unknown (-1) counts as free
        r = int(math.ceil(self.clearance / info.resolution))
        yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
        disk = xx**2 + yy**2 <= r**2
        self.grid = binary_dilation(occ, structure=disk) if r > 0 else occ
        self.grid_info = info

    def occupied(self, x, y):
        info = self.grid_info
        i = int((x - info.origin.position.x) / info.resolution)
        j = int((y - info.origin.position.y) / info.resolution)
        if 0 <= i < info.width and 0 <= j < info.height:
            return bool(self.grid[j, i])
        return False                                    

    def line_blocked(self, A, B):
        if self.grid is None:
            return False
        d = math.hypot(B[0] - A[0], B[1] - A[1])
        n = max(1, int(d / (0.5 * self.grid_info.resolution)))
        return any(self.occupied(A[0] + (B[0] - A[0]) * i / n, A[1] + (B[1] - A[1]) * i / n)
                   for i in range(n + 1))

    def prune_idx(self, pts):
        out = [0]
        i = 0
        while i < len(pts) - 1:
            j = len(pts) - 1
            while j > i + 1 and self.line_blocked(pts[i], pts[j]):
                j -= 1
            out.append(j)
            i = j
        return out

    # ------------------------------------------------------------ replanning
    def check_ahead(self, t):
        """Is the rest of the current (or next) line blocked? Returns (k_from, k_to) to replace."""
        seg = self.segments[self.k]
        if seg['type'] == 'spline':
            return None
        if seg['type'] == 'line':
            if seg.get('planned'):
                return None
            x, y, *_ = self.sample(self.k, t)
            if self.line_blocked((x, y), self.seg_end(seg)):
                return self.k, self.k + 1
        elif self.k + 1 < len(self.segments):              # turn: look at the line after it
            nxt = self.segments[self.k + 1]
            if nxt['type'] == 'line' and not nxt.get('planned') and \
                    self.line_blocked(nxt['A'], self.seg_end(nxt)):
                return self.k, self.k + 2
        return None

    def request_plan(self, k_from, k_to):
        now = self.now_s()
        if self.last_plan_request is not None and now - self.last_plan_request < self.retry_period:
            return
        if not self.plan_client.service_is_ready():
            self.get_logger().warn('Path blocked but planner service is not available',
                                   throttle_duration_sec=5.0)
            self.last_plan_request = now
            return
        # detour only around the blocked part of the line: leave it a margin before the
        # first blocked point, rejoin it a margin after the last one
        line = self.segments[k_to - 1]
        A, u, d = line['A'], line['u'], line['d']
        x, y, _ = self.pose
        s_robot = min(max((x - A[0]) * u[0] + (y - A[1]) * u[1], 0.0), d)
        s_in, s_out = self.blocked_interval(line, s_robot)
        if s_in is None:
            return
        s_entry = max(s_robot, s_in - self.detour_margin)
        s_exit = min(d, s_out + self.detour_margin)
        entry = (A[0] + s_entry * u[0], A[1] + s_entry * u[1])
        exit_ = (A[0] + s_exit * u[0], A[1] + s_exit * u[1])

        req = GetPlan.Request()
        req.start.header.frame_id = req.goal.header.frame_id = self.frame_id
        req.start.pose.position.x, req.start.pose.position.y = float(entry[0]), float(entry[1])
        req.goal.pose.position.x, req.goal.pose.position.y = float(exit_[0]), float(exit_[1])
        req.tolerance = float(self.goal_tolerance)
        self.waiting_for_plan = True
        self.last_plan_request = now
        self.get_logger().info(
            f'Line blocked, requesting detour ({entry[0]:.2f}, {entry[1]:.2f}) -> '
            f'({exit_[0]:.2f}, {exit_[1]:.2f})')
        future = self.plan_client.call_async(req)
        future.add_done_callback(
            lambda f: self.on_plan(f, k_from, k_to, entry, self.seg_end(line)))

    def blocked_interval(self, line, s0):
        """First and last blocked arc length on the line after s0, or (None, None)."""
        A, u, d = line['A'], line['u'], line['d']
        step = 0.5 * self.grid_info.resolution
        blocked = [s for s in np.arange(s0, d + step, step)
                   if self.occupied(A[0] + min(s, d) * u[0], A[1] + min(s, d) * u[1])]
        if not blocked:
            return None, None
        return blocked[0], min(blocked[-1], d)

    def on_plan(self, future, k_from, k_to, entry, line_end):
        self.waiting_for_plan = False
        res = future.result()
        if res is None or not res.plan.poses:
            self.get_logger().error(
                f'No path found, holding and retrying in {self.retry_period:.1f} s')
            return
        x, y, yaw = self.pose
        # straight along the line to the entry, A* corners around the object, straight to the end
        astar = [entry] + [(p.pose.position.x, p.pose.position.y) for p in res.plan.poses]
        around = [astar[i] for i in self.prune_idx(astar)]
        detour, end_yaw = self.spline_seg([(x, y)] + around + [line_end], yaw)
        new_segs = [detour] if detour else []
        end = self.seg_end(detour) if detour else (x, y)

        # the segment after the detour must start from the detour's final heading
        rest = self.segments[k_to:]
        if rest and rest[0]['type'] == 'turn':
            target = wrap(rest[0]['yaw0'] + rest[0]['dyaw'])
            rest = rest[1:]
        elif rest:
            target = rest[0]['yaw']
        if rest:
            turn = self.turn_seg(end, end_yaw, target)
            if turn:
                rest = [turn] + rest

        self.segments = self.segments[:k_from] + new_segs + rest
        self.k = k_from
        self.t_start = self.now_s()
        self.hold = None
        self.publish_path()
        if detour:
            self.get_logger().info(
                f'Detour spliced in: {detour["d"]:.2f} m, {detour["corners"]} rounded corner(s)')

    # ------------------------------------------------------------ ROS callbacks
    def odom_cb(self, msg: Odometry):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw, _, _ = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_euler('ZYX')
        self.pose = (p.x, p.y, yaw)
        if self.origin is None:
            self.build_trajectory((p.x, p.y, p.z), yaw)
            self.publish_path()
            self.get_logger().info(
                f'Mission anchored at ({p.x:.2f}, {p.y:.2f}, {p.z:.2f}), '
                f'yaw {math.degrees(yaw):.1f} deg, starting')

    def depth_status_cb(self, msg: String):
        if msg.data == 'stable' and not self.depth_stable:
            self.depth_stable = True
            self.destroy_subscription(self.depth_sub)
            self.get_logger().info('Depth is stable, starting the trajectory')

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def update(self):
        if not self.segments:
            return
        if not self.depth_stable:
            self.publish_setpoint(*self.sample(0, 0.0))   # hold the start pose while diving
            return
        now = self.now_s()
        if self.t_start is None:
            self.t_start = now

        # waiting for (or retrying) a plan: hold where the robot is
        if self.hold is not None:
            self.publish_setpoint(*self.hold, 0.0, 0.0, 0.0)
            if not self.waiting_for_plan:
                blocked = self.check_ahead(0.0)
                if blocked:
                    self.request_plan(*blocked)
                else:
                    self.hold = None                       # map cleared, carry on
                    self.t_start = now
            return

        # advance to the next segment when the current one is finished
        t = now - self.t_start
        while t >= self.segments[self.k]['T'] and self.k < len(self.segments) - 1:
            self.t_start += self.segments[self.k]['T']
            self.k += 1
            t = now - self.t_start
            self.get_logger().info(
                f'Segment {self.k + 1}/{len(self.segments)} ({self.segments[self.k]["type"]})')

        if not self.done and self.k == len(self.segments) - 1 and t >= self.segments[self.k]['T']:
            self.done = True
            self.get_logger().info('Mission complete, holding last waypoint')

        blocked = None if self.done else self.check_ahead(t)
        if blocked and self.pose is not None:
            self.hold = self.pose
            self.publish_setpoint(*self.hold, 0.0, 0.0, 0.0)
            self.request_plan(*blocked)
            return

        self.publish_setpoint(*self.sample(self.k, t))   # t is clamped inside motion_profile

    @staticmethod
    def yaw_to_quat(yaw, q):
        q.x, q.y = 0.0, 0.0
        q.z, q.w = math.sin(yaw / 2), math.cos(yaw / 2)

    def publish_setpoint(self, x, y, yaw, vx, vy, wz):
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.child_frame_id = 'base_link'
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.position.z = float(self.origin[2])
        self.yaw_to_quat(yaw, msg.pose.pose.orientation)   # desired heading
        msg.twist.twist.linear.x = float(vx)    # world frame, feed-forward
        msg.twist.twist.linear.y = float(vy)
        msg.twist.twist.angular.z = float(wz)   # yaw-rate feed-forward
        self.sp_pub.publish(msg)

    def publish_path(self):
        path = Path()
        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = self.frame_id
        for k, seg in enumerate(self.segments):
            n = max(1, int(math.ceil(seg['T'] / self.path_dt)))
            for i in range(n + 1):
                x, y, yaw, _, _, _ = self.sample(k, seg['T'] * i / n)
                ps = PoseStamped()
                ps.header.frame_id = self.frame_id
                ps.pose.position.x = float(x)
                ps.pose.position.y = float(y)
                ps.pose.position.z = float(self.origin[2])
                self.yaw_to_quat(yaw, ps.pose.orientation)
                path.poses.append(ps)
        self.path_pub.publish(path)


def main(args=None):
    rclpy.init(args=args)
    node = Planer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

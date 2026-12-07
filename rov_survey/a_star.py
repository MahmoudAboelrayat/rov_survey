#!/usr/bin/env python3
import heapq
import math
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid, Path
from nav_msgs.srv import GetPlan
from geometry_msgs.msg import PoseStamped
import numpy as np
from scipy.ndimage import binary_dilation


# 8-connected neighbours: (di, dj, step length in cells)
NEIGHBOURS = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
              (1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)),
              (-1, 1, math.sqrt(2)), (-1, -1, math.sqrt(2))]


class aStar(Node):
    def __init__(self):
        super().__init__('a_star')

        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('plan_service', '/plan')
        self.declare_parameter('path_topic', '/astar/path')
        self.declare_parameter('frame_id', 'odom')
        self.declare_parameter('robot_radius', 0.35)     # [m]
        self.declare_parameter('clearance', 0.15)        # extra padding in the inflation [m]
        self.declare_parameter('occupied_th', 50)        # cell value counted as an obstacle
        self.declare_parameter('unknown_is_free', True)

        map_topic = self.get_parameter('map_topic').value
        self.frame_id = self.get_parameter('frame_id').value
        self.robot_radius = self.get_parameter('robot_radius').value
        self.clearance = self.get_parameter('clearance').value
        self.occupied_th = self.get_parameter('occupied_th').value
        self.unknown_is_free = self.get_parameter('unknown_is_free').value

        self.map = None          # raw grid [row=y, col=x]
        self.info = None         # MapMetaData of the last map
        self.blocked = None      # bool grid, True = not traversable

        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, map_topic, self.map_cb, map_qos)
        self.path_pub = self.create_publisher(Path, self.get_parameter('path_topic').value, map_qos)
        self.create_service(GetPlan, self.get_parameter('plan_service').value, self.plan_cb)

        self.get_logger().info(
            f'A* planner ready on {self.get_parameter("plan_service").value}, '
            f'inflation {self.robot_radius + self.clearance:.2f} m')

    # ------------------------------------------------------------------ map
    def map_cb(self, msg: OccupancyGrid):
        self.info = msg.info
        self.map = np.array(msg.data, dtype=np.int8).reshape((msg.info.height, msg.info.width))
        self.inflate_map()

    def inflate_map(self):
        if self.map is None:
            return
        res = self.info.resolution
        occ = self.map >= self.occupied_th
        if not self.unknown_is_free:
            occ |= self.map < 0

        r = int(math.ceil((self.robot_radius + self.clearance) / res))
        y, x = np.ogrid[-r:r + 1, -r:r + 1]
        self.blocked = binary_dilation(occ, structure=(x**2 + y**2 <= r**2))

    def to_cell(self, x, y):
        i = int(math.floor((x - self.info.origin.position.x) / self.info.resolution))
        j = int(math.floor((y - self.info.origin.position.y) / self.info.resolution))
        if 0 <= i < self.info.width and 0 <= j < self.info.height:
            return i, j
        return None

    def to_world(self, i, j):
        res = self.info.resolution
        return (self.info.origin.position.x + (i + 0.5) * res,
                self.info.origin.position.y + (j + 0.5) * res)

    def free(self, i, j):
        return 0 <= i < self.info.width and 0 <= j < self.info.height and not self.blocked[j, i]

    def nearest_free(self, cell, max_dist_cells):
        """Closest free cell to `cell` within max_dist_cells (ring search), or None."""
        if self.free(*cell):
            return cell
        ci, cj = cell
        for rad in range(1, max_dist_cells + 1):
            best, best_d = None, float('inf')
            for di in range(-rad, rad + 1):
                for dj in range(-rad, rad + 1):
                    if max(abs(di), abs(dj)) != rad:
                        continue
                    d = math.hypot(di, dj)
                    if d < best_d and self.free(ci + di, cj + dj):
                        best, best_d = (ci + di, cj + dj), d
            if best is not None:
                return best
        return None

    # ------------------------------------------------------------------ A*
    def astar(self, start, goal):
        def h(c):
            dx, dy = abs(c[0] - goal[0]), abs(c[1] - goal[1])
            return (dx + dy) + (math.sqrt(2) - 2.0) * min(dx, dy)

        open_heap = [(h(start), 0.0, start)]
        g = {start: 0.0}
        parent = {start: None}
        closed = set()

        while open_heap:
            _, g_cur, cur = heapq.heappop(open_heap)
            if cur in closed:
                continue
            if cur == goal:
                path = []
                while cur is not None:
                    path.append(cur)
                    cur = parent[cur]
                return path[::-1]
            closed.add(cur)

            ci, cj = cur
            for di, dj, step in NEIGHBOURS:
                ni, nj = ci + di, cj + dj
                if not self.free(ni, nj) or (ni, nj) in closed:
                    continue
                # no diagonal moves squeezing between two blocked cells
                if di != 0 and dj != 0 and (not self.free(ci + di, cj) or not self.free(ci, cj + dj)):
                    continue
                g_new = g_cur + step
                if g_new < g.get((ni, nj), float('inf')):
                    g[(ni, nj)] = g_new
                    parent[(ni, nj)] = cur
                    heapq.heappush(open_heap, (g_new + h((ni, nj)), g_new, (ni, nj)))
        return None

    # ------------------------------------------------------------------ service
    def plan_cb(self, request: GetPlan.Request, response: GetPlan.Response):
        response.plan.header.frame_id = self.frame_id
        response.plan.header.stamp = self.get_clock().now().to_msg()

        if self.blocked is None:
            self.get_logger().warn('No map received yet, cannot plan')
            return response

        sx, sy = request.start.pose.position.x, request.start.pose.position.y
        gx, gy = request.goal.pose.position.x, request.goal.pose.position.y
        start = self.to_cell(sx, sy)
        goal = self.to_cell(gx, gy)
        if start is None or goal is None:
            self.get_logger().error(
                f'Start ({sx:.2f}, {sy:.2f}) or goal ({gx:.2f}, {gy:.2f}) is outside the map')
            return response

        # the robot may already be inside the inflated zone: start from the closest free cell
        inflation_cells = int(math.ceil((self.robot_radius + self.clearance) / self.info.resolution))
        start_free = self.nearest_free(start, 2 * inflation_cells)
        # the goal may be blocked: accept a free cell within the requested tolerance
        tol_cells = int(math.ceil(max(request.tolerance, 0.0) / self.info.resolution))
        goal_free = self.nearest_free(goal, tol_cells)
        if start_free is None or goal_free is None:
            self.get_logger().error(
                f'No free {"start" if start_free is None else "goal"} cell near the request')
            return response

        t0 = self.get_clock().now()
        cells = self.astar(start_free, goal_free)
        dt = (self.get_clock().now() - t0).nanoseconds * 1e-9
        if cells is None:
            self.get_logger().error(
                f'A* found no path ({sx:.2f}, {sy:.2f}) -> ({gx:.2f}, {gy:.2f})')
            return response

        pts = [self.to_world(i, j) for i, j in cells]
        if goal_free == goal:
            pts[-1] = (gx, gy)               # end exactly on the requested goal
        for x, y in pts:
            ps = PoseStamped()
            ps.header = response.plan.header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.w = 1.0
            response.plan.poses.append(ps)

        self.path_pub.publish(response.plan)
        self.get_logger().info(
            f'A* path ({sx:.2f}, {sy:.2f}) -> ({gx:.2f}, {gy:.2f}): {len(pts)} cells in {dt * 1000:.0f} ms')
        return response


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = aStar()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

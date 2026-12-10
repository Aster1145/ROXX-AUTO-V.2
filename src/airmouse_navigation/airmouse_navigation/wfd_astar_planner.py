#!/usr/bin/env python3
"""Wavefront Frontier Detection (WFD) + A* exploration planner for AirMouse.

Consumes the 2D SLAM map (``nav_msgs/OccupancyGrid`` on ``/map``) and the VIO
pose, and produces collision-free exploration paths for the 15 m x 15 m
indoor wooden-partition maze:

1. **Obstacle inflation** — occupied cells are dilated with a circular kernel
   (``cv2.dilate``) of ``robot_radius_buffer`` (default 0.45 m) so paths keep
   the airframe clear of wooden partitions and the arena walls.
2. **Wavefront Frontier Detection** — frontier cells (known-free adjacent to
   unknown) are found via a wavefront flood-fill from the robot through
   reachable free space (Yamauchi-style WFD), then clustered into frontier
   regions. Regions smaller than ``min_frontier_size`` are ignored.
3. **A\\*** — 8-connected A* with octile heuristic on the inflated grid from
   the robot cell to the selected frontier centroid (``goal_policy``: nearest
   region, or best information gain ``size / (1 + distance)``).
4. **Path smoothing** — greedy line-of-sight shortcutting through free space,
   followed by resampling to ``waypoint_spacing`` waypoints for the
   pure-pursuit follower.

Outputs: ``/planned_path`` (``nav_msgs/Path``), ``/goal`` (``PoseStamped``),
``/frontiers`` (``MarkerArray``), ``/planner/exploration_complete`` and
``/planner/goal_reached`` (``std_msgs/Bool``).

When ``/planner/goal`` is set (mission FSM ``ASTAR_RTL`` state), the planner
switches to goal mode and A*-plans straight to that point instead of a
frontier — used for A*-return-to-launch through the maze.
"""

import heapq
import math
import time
from dataclasses import dataclass, field

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from std_msgs.msg import Bool, Header
from visualization_msgs.msg import Marker, MarkerArray

# OccupancyGrid cell semantics
CELL_UNKNOWN = -1
CELL_FREE = 0
CELL_OCCUPIED = 100


# ======================================================================
# Pure grid / planning helpers (unit-testable without ROS)
# ======================================================================

def grid_to_numpy(grid: OccupancyGrid) -> np.ndarray:
    """OccupancyGrid.data (row-major, y*width+x) -> int16 array [height, width]."""
    arr = np.frombuffer(bytes(grid.data), dtype=np.int8).astype(np.int16)
    return arr.reshape(grid.info.height, grid.info.width)


def world_to_cell(x: float, y: float, info) -> tuple:
    """World (map frame, m) -> (ix, iy) grid indices."""
    ox = info.origin.position.x
    oy = info.origin.position.y
    yaw = _yaw_from_quat(info.origin.orientation)
    if abs(yaw) > 1e-6:  # map origin yaw (rare) — rotate into grid frame
        dx, dy = x - ox, y - oy
        c, s = math.cos(-yaw), math.sin(-yaw)
        x, y = ox + dx * c - dy * s, oy + dx * s + dy * c
    ix = int(math.floor((x - ox) / info.resolution))
    iy = int(math.floor((y - oy) / info.resolution))
    return ix, iy


def cell_to_world(ix: int, iy: int, info) -> tuple:
    """Grid indices -> world coordinates of the cell center (map frame, m)."""
    x = info.origin.position.x + (ix + 0.5) * info.resolution
    y = info.origin.position.y + (iy + 0.5) * info.resolution
    yaw = _yaw_from_quat(info.origin.orientation)
    if abs(yaw) > 1e-6:
        dx, dy = x - info.origin.position.x, y - info.origin.position.y
        c, s = math.cos(yaw), math.sin(yaw)
        x = info.origin.position.x + dx * c - dy * s
        y = info.origin.position.y + dx * s + dy * c
    return x, y


def _yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def inflate_obstacles(grid: np.ndarray, resolution: float,
                      radius_m: float) -> np.ndarray:
    """Circular morphological dilation of occupied cells.

    Returns a boolean ``blocked`` mask (True = unsafe): original occupied cells
    plus everything within ``radius_m`` of them. Unknown cells are *not*
    inflated (frontiers must remain reachable); ``astar`` blocks them
    separately.
    """
    occupied = (grid >= 50).astype(np.uint8)
    if radius_m <= 0:
        return occupied.astype(bool)
    r_cells = max(1, int(math.ceil(radius_m / resolution)))
    # circular kernel (ball of radius r_cells)
    yy, xx = np.ogrid[-r_cells:r_cells + 1, -r_cells:r_cells + 1]
    kernel = (xx * xx + yy * yy <= r_cells * r_cells).astype(np.uint8)
    dilated = cv2.dilate(occupied, kernel, iterations=1)
    return dilated.astype(bool)


def wavefront_frontiers(grid: np.ndarray, robot_cell: tuple,
                        min_size: int) -> list:
    """Wavefront Frontier Detection (Yamauchi): reachable frontier clusters.

    BFS over known-free cells starting at ``robot_cell``; a reached free cell
    with >=1 unknown 8-neighbour is a frontier cell. Frontier cells are then
    clustered into 8-connected regions and filtered by ``min_size``.

    Returns a list of ``(centroid_cell, size)`` tuples.
    """
    h, w = grid.shape
    free = (grid == CELL_FREE)
    unknown = (grid == CELL_UNKNOWN)

    # frontier mask: free cell with an unknown neighbour
    unk_dil = cv2.dilate(unknown.astype(np.uint8), np.ones((3, 3), np.uint8))
    frontier_mask = free & (unk_dil.astype(bool))

    # wavefront BFS through free space from the robot (reachability)
    rx, ry = robot_cell
    if not (0 <= rx < w and 0 <= ry < h):
        return []
    visited = np.zeros_like(free, dtype=bool)
    if not free[ry, rx]:
        # robot cell may sit in unknown/inflated space right after takeoff;
        # seed the wavefront from any free cell in a 3-cell neighbourhood
        seeds = []
        for dy in range(-3, 4):
            for dx in range(-3, 4):
                nx, ny = rx + dx, ry + dy
                if 0 <= nx < w and 0 <= ny < h and free[ny, nx]:
                    seeds.append((nx, ny))
        if not seeds:
            return []
    else:
        seeds = [(rx, ry)]

    queue = list(seeds)
    for sx, sy in seeds:
        visited[sy, sx] = True
    head = 0
    while head < len(queue):
        cx, cy = queue[head]
        head += 1
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                nx, ny = cx + dx, cy + dy
                if 0 <= nx < w and 0 <= ny < h and free[ny, nx] \
                        and not visited[ny, nx]:
                    visited[ny, nx] = True
                    queue.append((nx, ny))

    frontier_reached = frontier_mask & visited
    if not frontier_reached.any():
        return []

    # cluster frontier cells (8-connected regions via connected components)
    num, labels = cv2.connectedComponents(
        frontier_reached.astype(np.uint8), connectivity=8)
    clusters = []
    for lbl in range(1, num):
        ys, xs = np.nonzero(labels == lbl)
        size = len(xs)
        if size < min_size:
            continue
        clusters.append(((int(round(float(xs.mean()))),
                          int(round(float(ys.mean())))), size))
    return clusters


def astar(blocked: np.ndarray, start: tuple, goal: tuple,
          allow_start_blocked: bool = True) -> list:
    """8-connected A* with octile heuristic on a boolean blocked mask.

    ``blocked[y, x]`` True means impassable. Unknown space must already be
    OR-ed into ``blocked`` by the caller. Returns [(ix, iy), ...] including
    start and goal, or None when no path exists.
    """
    h, w = blocked.shape
    sx, sy = start
    gx, gy = goal
    if not (0 <= gx < w and 0 <= gy < h):
        return None

    def passable(x, y):
        if not (0 <= x < w and 0 <= y < h):
            return False
        if (x, y) == (sx, sy) and allow_start_blocked:
            return True
        return not blocked[y, x]

    if not passable(gx, gy):
        # pull the goal to the nearest passable cell in a small window
        best, best_d = None, None
        for dy in range(-4, 5):
            for dx in range(-4, 5):
                nx, ny = gx + dx, gy + dy
                if passable(nx, ny):
                    d = dx * dx + dy * dy
                    if best_d is None or d < best_d:
                        best, best_d = (nx, ny), d
        if best is None:
            return None
        gx, gy = best

    def heuristic(x, y):
        dx, dy = abs(x - gx), abs(y - gy)
        return (dx + dy) + (math.sqrt(2) - 2) * min(dx, dy)

    open_heap = [(heuristic(sx, sy), 0.0, (sx, sy))]
    g_cost = { (sx, sy): 0.0 }
    came = {}
    closed = set()
    steps = 0
    max_steps = w * h * 4

    while open_heap and steps < max_steps:
        steps += 1
        _, gc, cur = heapq.heappop(open_heap)
        if cur in closed:
            continue
        closed.add(cur)
        if cur == (gx, gy):
            path = [cur]
            while cur in came:
                cur = came[cur]
                path.append(cur)
            path.reverse()
            return path
        cx, cy = cur
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                if dx == 0 and dy == 0:
                    continue
                nx, ny = cx + dx, cy + dy
                if not passable(nx, ny) or (nx, ny) in closed:
                    continue
                step = math.sqrt(2) if dx and dy else 1.0
                # keep a small clearance from blocked cells when diagonal-cutting
                if dx and dy and (blocked[cy, cx + dx] or blocked[cy + dy, cx]):
                    continue
                ng = gc + step
                if ng < g_cost.get((nx, ny), float('inf')):
                    g_cost[(nx, ny)] = ng
                    came[(nx, ny)] = cur
                    heapq.heappush(open_heap,
                                   (ng + heuristic(nx, ny), ng, (nx, ny)))
    return None


def _segment_clear(blocked: np.ndarray, a: tuple, b: tuple) -> bool:
    """True when the grid line a->b never touches a blocked cell."""
    x0, y0 = a
    x1, y1 = b
    n = int(max(abs(x1 - x0), abs(y1 - y0)) * 2) + 1
    for i in range(n + 1):
        t = i / n
        x = int(round(x0 + (x1 - x0) * t))
        y = int(round(y0 + (y1 - y0) * t))
        if blocked[y, x]:
            return False
    return True


def smooth_path(cells: list, blocked: np.ndarray, spacing_cells: int) -> list:
    """Greedy line-of-sight shortcutting + uniform resampling of an A* path."""
    if len(cells) < 2:
        return list(cells)
    # shortcut
    out = [cells[0]]
    anchor = 0
    while anchor < len(cells) - 1:
        nxt = anchor + 1
        for j in range(len(cells) - 1, anchor, -1):
            if _segment_clear(blocked, cells[anchor], cells[j]):
                nxt = j
                break
        out.append(cells[nxt])
        anchor = nxt
    # resample to ~spacing_cells resolution (keeps pure pursuit well behaved)
    resampled = [out[0]]
    for i in range(len(out) - 1):
        (x0, y0), (x1, y1) = out[i], out[i + 1]
        dist = math.hypot(x1 - x0, y1 - y0)
        steps = max(1, int(dist // max(1, spacing_cells)))
        for s in range(1, steps + 1):
            t = s / steps
            resampled.append((int(round(x0 + (x1 - x0) * t)),
                              int(round(y0 + (y1 - y0) * t))))
    return resampled


@dataclass
class PlannerState:
    frontier_blacklist: dict = field(default_factory=dict)   # cell -> expire t


# ======================================================================
# ROS 2 node
# ======================================================================

class WfdAstarPlanner(Node):

    def __init__(self):
        super().__init__('wfd_astar_planner')

        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('pose_topic', '/vio/odom')
        self.declare_parameter('replan_period', 1.0)
        self.declare_parameter('robot_radius_buffer', 0.45)
        self.declare_parameter('min_frontier_size', 6)
        self.declare_parameter('goal_policy', 'gain')
        self.declare_parameter('waypoint_spacing', 0.4)
        self.declare_parameter('goal_reached_radius', 0.5)
        self.declare_parameter('frontier_blacklist_time', 30.0)
        self.declare_parameter('map_frame', 'map')

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self._buffer = float(g('robot_radius_buffer'))
        self._min_frontier = int(g('min_frontier_size'))
        self._policy = str(g('goal_policy')).lower()
        self._spacing = float(g('waypoint_spacing'))
        self._goal_radius = float(g('goal_reached_radius'))
        self._blacklist_t = float(g('frontier_blacklist_time'))
        self._map_frame = str(g('map_frame'))

        self._map = None
        self._map_np = None
        self._blocked = None
        self._pose = None            # (x, y, yaw)
        self._goal = None            # (x, y) explicit goal (ASTAR_RTL)
        self._state = PlannerState()

        self.create_subscription(OccupancyGrid, str(g('map_topic')),
                                 self._on_map, 10)
        from nav_msgs.msg import Odometry
        self.create_subscription(Odometry, str(g('pose_topic')),
                                 self._on_pose, 10)
        self.create_subscription(PoseStamped, '/planner/goal',
                                 self._on_goal, 10)

        self._path_pub = self.create_publisher(Path, '/planned_path', 10)
        self._goal_pub = self.create_publisher(PoseStamped, '/goal', 10)
        self._frontier_pub = self.create_publisher(MarkerArray, '/frontiers', 10)
        self._done_pub = self.create_publisher(Bool, '/planner/exploration_complete', 10)
        self._reached_pub = self.create_publisher(Bool, '/planner/goal_reached', 10)

        self.create_timer(float(g('replan_period')), self._replan)
        self.get_logger().info(
            f'WFD+A* planner up (buffer={self._buffer} m, policy={self._policy})')

    # -------------------------------------------------------------- inputs
    def _on_map(self, msg: OccupancyGrid):
        self._map = msg
        self._map_np = grid_to_numpy(msg)
        self._blocked = inflate_obstacles(self._map_np, msg.info.resolution,
                                          self._buffer)
        self._blocked |= (self._map_np == CELL_UNKNOWN)

    def _on_pose(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self._pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)

    def _on_goal(self, msg: PoseStamped):
        if msg.header.frame_id and msg.header.frame_id != self._map_frame:
            self.get_logger().warning(
                f'planner goal frame {msg.header.frame_id} != {self._map_frame}'
                f' — assuming identical')
        self._goal = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        self.get_logger().info(f'explicit goal set: {self._goal}')

    # -------------------------------------------------------------- output
    def _publish_path(self, waypoints, goal_xy):
        path = Path()
        path.header = Header(stamp=self.get_clock().now().to_msg(),
                             frame_id=self._map_frame)
        for i, (x, y) in enumerate(waypoints):
            ps = PoseStamped()
            ps.header.frame_id = self._map_frame
            ps.header.stamp = path.header.stamp
            ps.pose.position.x = x
            ps.pose.position.y = y
            # orient each pose along the path segment
            if i + 1 < len(waypoints):
                nx, ny = waypoints[i + 1]
                yaw = math.atan2(ny - y, nx - x)
            elif i > 0:
                px, py = waypoints[i - 1]
                yaw = math.atan2(y - py, x - px)
            else:
                yaw = 0.0
            ps.pose.orientation.z = math.sin(yaw / 2.0)
            ps.pose.orientation.w = math.cos(yaw / 2.0)
            path.poses.append(ps)
        self._path_pub.publish(path)

        gp = PoseStamped()
        gp.header = path.header
        gp.pose.position.x = goal_xy[0]
        gp.pose.position.y = goal_xy[1]
        gp.pose.orientation.w = 1.0
        self._goal_pub.publish(gp)

    def _publish_frontiers(self, clusters, chosen):
        ma = MarkerArray()
        now = self.get_clock().now().to_msg()
        # clear previous markers
        clear = Marker()
        clear.action = Marker.DELETEALL
        ma.markers.append(clear)
        for k, (cell, size) in enumerate(clusters):
            x, y = cell_to_world(cell[0], cell[1], self._map.info)
            m = Marker()
            m.header.frame_id = self._map_frame
            m.header.stamp = now
            m.ns = 'frontiers'
            m.id = k
            m.type = Marker.CYLINDER
            m.action = Marker.ADD
            m.pose.position.x = x
            m.pose.position.y = y
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = 0.18 + 0.01 * min(size, 40)
            m.scale.z = 0.05
            if chosen is not None and cell == chosen[0]:
                m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.55, 0.0, 0.95
            else:
                m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 0.7, 1.0, 0.6
            ma.markers.append(m)
        self._frontier_pub.publish(ma)

    # -------------------------------------------------------------- replan
    def _replan(self):
        done = Bool()
        if self._map_np is None or self._pose is None:
            done.data = False
            self._done_pub.publish(done)
            return

        info = self._map.info
        rx, ry = world_to_cell(self._pose[0], self._pose[1], info)
        h, w = self._map_np.shape
        rx, ry = min(max(rx, 0), w - 1), min(max(ry, 0), h - 1)

        # ---- explicit goal mode (ASTAR_RTL) -------------------------------
        if self._goal is not None:
            gx, gy = world_to_cell(self._goal[0], self._goal[1], info)
            dist = math.hypot(self._goal[0] - self._pose[0],
                              self._goal[1] - self._pose[1])
            if dist < self._goal_radius:
                reached = Bool(data=True)
                self._reached_pub.publish(reached)
                self._goal = None
                self.get_logger().info('explicit goal reached')
                return
            self._reached_pub.publish(Bool(data=False))
            cells = astar(self._blocked, (rx, ry), (gx, gy))
            if cells is None:
                self.get_logger().warning('A* failed to the explicit goal',
                                          throttle_duration_sec=5.0)
                return
            spacing_cells = max(1, int(round(self._spacing / info.resolution)))
            smooth = smooth_path(cells, self._blocked, spacing_cells)
            wps = [cell_to_world(c[0], c[1], info) for c in smooth]
            self._publish_path(wps, self._goal)
            done.data = False
            self._done_pub.publish(done)
            return

        # ---- frontier exploration mode -----------------------------------
        now = time.monotonic()
        self._state.frontier_blacklist = {
            c: t for c, t in self._state.frontier_blacklist.items() if t > now}

        clusters = wavefront_frontiers(self._map_np, (rx, ry),
                                       self._min_frontier)
        clusters = [c for c in clusters
                    if c[0] not in self._state.frontier_blacklist]

        if not clusters:
            done.data = True
            self._done_pub.publish(done)
            self._publish_frontiers([], None)
            self.get_logger().info('no reachable frontiers — exploration complete',
                                   throttle_duration_sec=10.0)
            return
        done.data = False
        self._done_pub.publish(done)

        def score(item):
            (cell, size) = item
            x, y = cell_to_world(cell[0], cell[1], info)
            dist = math.hypot(x - self._pose[0], y - self._pose[1])
            if self._policy == 'nearest':
                return dist
            return -(size / (1.0 + dist))    # descending gain => min() picks best

        chosen = min(clusters, key=score)
        self._publish_frontiers(clusters, chosen)

        gx, gy = chosen[0][0]
        cells = astar(self._blocked, (rx, ry), (gx, gy))
        if cells is None:
            self.get_logger().warning('A* failed to frontier centroid; '
                                      'blacklisting region',
                                      throttle_duration_sec=5.0)
            self._state.frontier_blacklist[chosen[0]] = now + self._blacklist_t
            return
        spacing_cells = max(1, int(round(self._spacing / info.resolution)))
        smooth = smooth_path(cells, self._blocked, spacing_cells)
        wps = [cell_to_world(c[0], c[1], info) for c in smooth]
        self._publish_path(wps, cell_to_world(gx, gy, info))


def main(args=None):
    rclpy.init(args=args)
    node = WfdAstarPlanner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

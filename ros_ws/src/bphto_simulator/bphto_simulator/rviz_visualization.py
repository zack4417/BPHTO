"""Publish BPHTO's highway, trajectory batch and ego frame for RViz2."""

import math

from geometry_msgs.msg import Point
from geometry_msgs.msg import Quaternion
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker
from visualization_msgs.msg import MarkerArray

_MAP = "map"
_VEHICLE_SIZE = (4.0, 1.4, 1.2)
_EGO = (1.0, 0.26, 0.10, 1.0)
_TRACKED = (1.0, 0.69, 0.18, 1.0)
_TRAFFIC = (0.10, 0.75, 0.82, 1.0)
_TEXT = (0.97, 0.99, 1.0, 1.0)
_SELECTED = (1.0, 0.32, 0.10, 1.0)
_ALTERNATIVE = (0.52, 0.76, 1.0, 1.0)
_VELOCITY = (0.13, 0.95, 1.0, 1.0)


def _orientation(yaw):
    """Convert a planar heading in radians to a unit quaternion."""
    return Quaternion(z=math.sin(yaw / 2), w=math.cos(yaw / 2))


def _marker(namespace, index, kind, size, color):
    marker = Marker(ns=namespace, id=index, type=kind, action=Marker.ADD)
    marker.header.frame_id = _MAP
    marker.pose.orientation.w = 1.0
    marker.scale.x, marker.scale.y, marker.scale.z = size
    marker.color.r, marker.color.g, marker.color.b, marker.color.a = color
    return marker


def _road_markers(lanes, start):
    """Build a road segment with solid edges and 3 m dashes every 9 m."""
    end = start + 360
    bottom, top = lanes[0], lanes[-1]
    surface = _marker("road", 0, Marker.CUBE,
                      (float(end - start), top - bottom, 0.1),
                      (0.27, 0.36, 0.48, 1.0))
    surface.pose.position = Point(x=(start + end) / 2,
                                  y=(bottom + top) / 2,
                                  z=-0.05)
    edges = _marker("boundaries", 0, Marker.LINE_LIST, (0.18, 0.0, 0.0), _TEXT)
    for y in (bottom, top):
        edges.points.extend(
            [Point(x=float(x), y=y, z=0.02) for x in (start, end)])

    dashes = _marker("lane_markings", 0, Marker.LINE_LIST, (0.12, 0.0, 0.0),
                     (0.72, 0.80, 0.88, 1.0))
    for y in lanes[1:-1]:
        for x in range(start, end, 9):
            dashes.points.extend([
                Point(x=float(x), y=y, z=0.02),
                Point(x=float(x + 3), y=y, z=0.02)
            ])
    return surface, edges, dashes


def _vehicle_markers(state, heading, color, index, namespace):
    """Draw the body and its measured speed at the current simulated pose."""
    x, y, vx, vy = state[:4]
    body = _marker(namespace, index, Marker.CUBE, _VEHICLE_SIZE, color)
    body.pose.position = Point(x=float(x), y=float(y), z=_VEHICLE_SIZE[2] / 2)
    body.pose.orientation = _orientation(heading)
    label = _marker(namespace + "_speed", index, Marker.TEXT_VIEW_FACING,
                    (0.0, 0.0, 0.85), _TEXT)
    label.pose.position = Point(x=float(x), y=float(y), z=2.25)
    label.text = f"{math.hypot(vx, vy):.1f} m/s"
    return body, label


def _trajectory_markers(ego, command):
    """Draw the complete goal-major batch from the planner's control message."""
    poses = command.batch.poses
    horizon = len(poses) // command.goals
    for index in range(command.goals):
        selected = index == command.index
        width = 0.34 if selected else 0.16
        color = _SELECTED if selected else _ALTERNATIVE
        line = _marker("trajectories", index, Marker.LINE_STRIP,
                       (width, 0.0, 0.0), color)
        # Lift the chosen line above coincident candidates to avoid z-fighting.
        z = 0.20 if selected else 0.10
        start = index * horizon
        line.points = [
            Point(x=pose.position.x, y=pose.position.y, z=z)
            for pose in poses[start:start + horizon]
        ]
        yield line
        if selected:
            goal = _marker("selected_goal", 0, Marker.SPHERE, (0.8, 0.8, 0.8),
                           _SELECTED)
            goal.pose.position = line.points[-1]
            yield goal

    x, y, vx, vy = ego
    arrow = _marker("velocity", 0, Marker.ARROW, (0.18, 0.62, 1.62), _VELOCITY)
    arrow.points = [
        Point(x=float(x), y=float(y), z=1.32),
        Point(x=float(x + vx), y=float(y + vy), z=1.32)
    ]
    yield arrow


class HighwayVisualization:
    """Maintain the original scene and ego marker streams and camera target."""

    def __init__(self, node):
        self._clock = node.get_clock()
        self._tf = TransformBroadcaster(node)
        self._scene = node.create_publisher(MarkerArray,
                                            "visualization_marker_array", 1)
        self._ego = node.create_publisher(MarkerArray,
                                          "visualization_marker_ev_array", 1)
        self._tracked = node.obstacle_count
        if node.scenario_name.endswith("_NGSIM"):
            # Nominal 4 m guides, as in the archived I-80 visualization.
            self._lanes = [float(y) for y in range(-12, 13, 4)]
        else:
            # IDM starts with one or more vehicles at each lane center.
            centers = sorted(set(map(float, node.other_vehicles[:, 1])))
            self._lanes = [y - 1.875 for y in centers] + [centers[-1] + 1.875]
        self._road_start = None
        self._previous_ids = set()

    def ready(self):
        """Return whether both RViz marker displays have subscribed."""
        return (self._scene.get_subscription_count() > 0 and
                self._ego.get_subscription_count() > 0)

    def publish(self, ego, heading, traffic, command, buffer_overlap=False):
        """Publish a matched observation and command with one shared timestamp."""
        stamp = self._clock.now().to_msg()
        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = _MAP
        transform.child_frame_id = "base_link"
        transform.transform.translation.x = float(ego[0])
        transform.transform.translation.y = float(ego[1])
        transform.transform.rotation = _orientation(heading)
        self._tf.sendTransform(transform)

        # Cache a short, world-aligned segment instead of sending a 50 km road.
        # Moving by a whole number of dash periods keeps the markings fixed.
        start = 90 * (math.floor(ego[0] / 90) - 1)
        if start != self._road_start:
            self._road_start = start
            self._road = _road_markers(self._lanes, start)
        scene = list(self._road)
        scene.extend(_trajectory_markers(ego, command))
        for rank, vehicle in enumerate(traffic):
            color = _TRACKED if rank < self._tracked else _TRAFFIC
            body, speed_label = _vehicle_markers(vehicle, vehicle[5], color,
                                                 rank, "traffic")
            scene.append(body)
            # Avoid stacking unreadable speed labels at the vanishing point.
            if abs(vehicle[0] - ego[0]) <= 80:
                scene.append(speed_label)

        if buffer_overlap:
            warning = _marker("buffer_overlap", 0, Marker.TEXT_VIEW_FACING,
                              (0.0, 0.0, 1.1), (1.0, 0.35, 0.22, 1.0))
            warning.pose.position = Point(x=float(ego[0]),
                                          y=float(ego[1]),
                                          z=4.0)
            warning.text = "Buffer overlap"
            scene.append(warning)

        # A replay can lose vehicles between two I-80 frames. Retire only the
        # vanished markers so existing objects stay visible during each update.
        ids = {(marker.ns, marker.id) for marker in scene}
        for namespace, index in self._previous_ids - ids:
            removed = Marker(ns=namespace, id=index, action=Marker.DELETE)
            removed.header.frame_id = _MAP
            scene.append(removed)
        self._previous_ids = ids

        body, label = _vehicle_markers(ego, heading, _EGO, 0, "ego")
        # These dimensions are the original visual envelope, independent of
        # the planner's barrier geometry and the simulator's overlap test.
        envelope = _marker("envelope", 0, Marker.CYLINDER, (5.6, 2.9, 1.0),
                           (1.0, 0.4, 0.4, 0.35))
        envelope.pose.position = Point(x=float(ego[0]), y=float(ego[1]), z=0.52)
        envelope.pose.orientation = body.pose.orientation
        for publisher, markers in ((self._scene, scene),
                                   (self._ego, [body, label, envelope])):
            for marker in markers:
                marker.header.stamp = stamp
            publisher.publish(MarkerArray(markers=markers))
